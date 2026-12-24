// Byte ranges and congestion control for the rate-fluid WAN workload.
#pragma once
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iterator>
#include <limits>
#include <utility>
#include <map>
#include <tuple>
#include <vector>

namespace wan {
using Bytes = std::uint64_t;
struct Range {
    int flow;
    Bytes serial, offset, size;
    bool operator<(const Range& b) const {
        return std::tie(flow, serial, offset) < std::tie(b.flow, b.serial, b.offset);
    }
    Range take(Bytes n) {
        assert(n <= size);
        Range part{flow, serial, offset, n};
        offset += n;
        size -= n;
        return part;
    }
};
using Batch = std::vector<Range>;
struct Receiver {
    std::map<Bytes, Bytes> intervals;
    Bytes unique = 0;
    double finish = -1;
    void deliver(Range r) {
        Bytes lo = r.offset, hi = lo + r.size;
        auto it = intervals.lower_bound(lo);
        if (it != intervals.begin() && std::prev(it)->second >= lo)
            --it;
        while (it != intervals.end() && it->first <= hi) {
            lo = std::min(lo, it->first);
            hi = std::max(hi, it->second);
            unique -= it->second - it->first;
            it = intervals.erase(it);
        }
        intervals[lo] = hi;
        unique += hi - lo;
    }
};

// Split an integral budget using residual weights. The final participant
// receives the rounding remainder, so service and admission conserve bytes.
inline Bytes share(Bytes budget, Bytes weight, Bytes total) {
    if (!weight)
        return 0;
    if (weight == total)
        return budget;
    return static_cast<Bytes>(static_cast<long double>(budget) * weight / total);
}
struct Group {
    Batch parts;
    Bytes size = 0;
    void append(Range r) {
        size += r.size;
        parts.push_back(r);
    }
    // Mix flows within a time slice, keeping transmission order within a flow.
    Batch extract(Bytes n) {
        assert(n <= size);
        Batch result;
        Bytes left = size;
        size -= n;
        for (size_t i = 0; i < parts.size();) {
            size_t j = i;
            Bytes weight = 0;
            while (j < parts.size() && parts[j].flow == parts[i].flow)
                weight += parts[j++].size;
            Bytes amount = share(n, weight, left);
            n -= amount;
            left -= weight;
            while (i < j) {
                auto& r = parts[i++];
                Bytes count = std::min(amount, r.size);
                if (count)
                    result.push_back(r.take(count));
                amount -= count;
            }
        }
        parts.erase(std::remove_if(parts.begin(), parts.end(), [](Range r) { return !r.size; }),
                    parts.end());
        return result;
    }
};
struct Port {
    std::deque<Group> fifo;
    Group arriving;
    Bytes budget = 0;
};
struct Switch {
    std::map<int, Port> ports;
    Bytes queued = 0, dropped = 0;

    template <class Forward> void update(Bytes capacity, Forward forward) {
        Bytes waiting = 0;
        for (auto& entry : ports) {
            auto& p = entry.second;
            auto serve = [&](Group& g) {
                Bytes count = std::min(g.size, p.budget);
                if (count) {
                    for (auto r : g.extract(count))
                        forward(entry.first, r);
                    p.budget -= count;
                }
                return count;
            };
            while (p.budget && !p.fifo.empty()) {
                queued -= serve(p.fifo.front());
                if (!p.fifo.front().size)
                    p.fifo.pop_front();
            }
            std::sort(p.arriving.parts.begin(), p.arriving.parts.end());
            serve(p.arriving);
            waiting += p.arriving.size;
        }
        // All departures free shared space before any overflow is assigned.
        assert(queued <= capacity);
        Bytes free = std::min(waiting, capacity - queued);
        for (auto& entry : ports) {
            auto& p = entry.second;
            auto& g = p.arriving;
            Bytes admit = share(free, g.size, waiting);
            waiting -= g.size;
            free -= admit;
            dropped += g.size - admit;
            queued += admit;
            if (admit == g.size && admit)
                p.fifo.push_back(std::move(g));
            else if (admit)
                p.fifo.push_back({g.extract(admit), admit});
            g = Group{};
        }
    }
};

struct Pending {
    Range range;
    double sent;
    bool retry;
};
struct Sender {
    std::deque<Pending> pending;
    std::deque<Range> retries;
    Bytes next = 0, serial = 0, flight = 0, acked = 0, recovery_end = 0, retransmitted = 0;
    double window = 10, threshold = std::numeric_limits<double>::infinity();
    double peak = 0, epoch = 0, origin = 0, rtt = 0, variation = 0, timeout = 0;
    double credit = 0;
    static constexpr double beta = 0.7, cubic = 0.4;
    void start(double base) {
        rtt = base;
        variation = base / 2;
        timeout = std::max(1., 3 * base);
    }
    void reduce(double now, bool expired) {
        peak = window;
        threshold = std::max(2., window * beta);
        window = expired ? 1. : threshold;
        recovery_end = serial;
        epoch = now;
        origin = std::cbrt((peak - threshold) / cubic);
        credit = 0;
    }
    void lose(Bytes count) {
        auto& r = pending.front().range;
        retries.push_back(r.take(count));
        flight -= count;
        if (!r.size)
            pending.pop_front();
    }
    // ACK ranges arrive in transmission order on a fixed FIFO path.
    // A later delivered range proves a preceding gap. Old attempts that
    // arrive after a timeout are harmless because serials never repeat.
    void acknowledge(Range a, double now, Bytes mss) {
        if (pending.empty() || a.serial < pending.front().range.serial)
            return;
        while (!pending.empty() && pending.front().range.serial < a.serial) {
            if (pending.front().range.serial > recovery_end)
                reduce(now, false);
            lose(pending.front().range.size);
        }
        if (pending.empty())
            return;
        auto& p = pending.front();
        auto& r = p.range;
        assert(a.serial == r.serial && a.offset < r.offset + r.size);
        if (a.offset > r.offset) {
            if (r.serial > recovery_end)
                reduce(now, false);
            lose(a.offset - r.offset);
        }
        Bytes end = a.offset + a.size;
        assert(end <= r.offset + r.size);
        if (end <= r.offset)
            return;
        Bytes n = end - r.offset;
        if (!p.retry) {
            double sample = now - p.sent;
            variation = 0.75 * variation + 0.25 * std::abs(sample - rtt);
            rtt += 0.125 * (sample - rtt);
            timeout = std::max(0.2, rtt + 4 * variation);
        }
        if (r.serial > recovery_end) {
            double segments = double(n) / mss;
            if (window < threshold) {
                window = std::min(threshold, window + segments);
                if (window == threshold)
                    epoch = now;
            } else {
                double t = now - epoch + rtt - origin;
                double target = peak + cubic * t * t * t;
                double increase =
                    std::clamp(target - window, 3 * (1 - beta) / (1 + beta), window / 2);
                window += increase * segments / window;
            }
        }
        acked += n;
        flight -= n;
        r.take(n);
        if (!r.size)
            pending.pop_front();
    }
    void expire(double now) {
        if (pending.empty() || now - pending.front().sent < timeout)
            return;
        reduce(now, true);
        double previous = timeout;
        timeout = std::max(timeout, std::min(60., 2 * timeout));
        while (!pending.empty() && now - pending.front().sent >= previous)
            lose(pending.front().range.size);
    }
    Bytes demand(Bytes total, Bytes mss, double dt) {
        assert(acked + flight <= total);
        const double limit = window * mss;
        credit += limit * dt / rtt;
        Bytes rate = static_cast<Bytes>(credit);
        credit -= rate;
        Bytes available = static_cast<Bytes>(std::max(0., limit - flight));
        return std::min({rate, available, total - acked - flight});
    }
    template <class Emit> void send(int id, Bytes budget, double now, Emit emit) {
        while (budget) {
            bool retry = !retries.empty();
            Range r;
            if (retry) {
                r = retries.front().take(std::min(budget, retries.front().size));
                if (!retries.front().size)
                    retries.pop_front();
                retransmitted += r.size;
            } else {
                r = {id, 0, next, budget};
                next += budget;
            }
            r.serial = ++serial;
            pending.push_back({r, now, retry});
            flight += r.size;
            budget -= r.size;
            emit(r);
        }
    }
};
} // namespace wan
