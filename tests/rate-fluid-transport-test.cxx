#include "../src/network-workloads/rate-fluid-transport.hpp"
#include <iostream>
#include <stdexcept>

using namespace wan;
#define CHECK(expr)                                                                                \
    do {                                                                                           \
        if (!(expr))                                                                               \
            throw std::runtime_error(#expr);                                                       \
    } while (false)

static void overflow() {
    Switch sw;
    Port& p = sw.ports[1];
    Batch sent;
    auto emit = [&](int, Range r) { sent.push_back(r); };
    p.arriving.append({0, 1, 0, 140});
    p.budget = 40;
    sw.update(100, emit);
    CHECK(sw.queued == 100 && !sw.dropped && sent.front().size == 40);
    // The old head gets the entire 40-byte departure. The resulting
    // 40 bytes of free space go to incoming flows in the ratio 3:1.
    p.budget = 40;
    p.arriving.append({2, 1, 0, 20});
    p.arriving.append({1, 1, 0, 60});
    sw.update(100, emit);
    CHECK(sent.size() == 2 && sent.back().flow == 0 && sent.back().offset == 40);
    CHECK(sw.queued == 100 && sw.dropped == 40);
    p.budget = 100;
    sw.update(100, emit);
    CHECK(sw.queued == 0 && sw.dropped == 40 && sent.size() == 5);
    CHECK(sent[2].flow == 0 && sent[2].size == 60);
    CHECK(sent[3].flow == 1 && sent[3].size == 30);
    CHECK(sent[4].flow == 2 && sent[4].size == 10);
}

static void shared() {
    Switch sw;
    Bytes sent = 0;
    auto emit = [&](int, Range r) { sent += r.size; };
    for (int i = 0; i < 2; ++i) {
        sw.ports[i].budget = 50;
        sw.ports[i].arriving.append({i, 1, 0, 150});
    }
    sw.update(100, emit);
    CHECK(sent == 100 && sw.queued == 100 && sw.dropped == 100);
    for (auto& entry : sw.ports)
        entry.second.budget = 50;
    sw.ports[0].arriving.append({0, 2, 150, 100});
    sw.update(100, emit);
    CHECK(sent == 200 && sw.queued == 100 && sw.dropped == 100);
    CHECK(sw.ports[1].fifo.empty());
}

static void recovery() {
    Sender s;
    s.start(.1);
    Batch tx;
    auto emit = [&](Range r) { tx.push_back(r); };
    for (int i = 0; i < 4; ++i)
        s.send(0, 100, 0, emit);
    s.acknowledge(tx[1], .1, 100);
    s.acknowledge(tx[3], .1, 100);
    CHECK(s.flight == 0 && s.acked == 200 && s.window == 7 && s.retries.size() == 2);
    CHECK(s.demand(400, 100, .1) == 200);
    s.send(0, 200, .1, emit);
    CHECK(tx[4].offset == 0 && tx[5].offset == 200 && s.next == 400);
    s.acknowledge(tx[4], .2, 100);
    s.acknowledge(tx[5], .2, 100);
    CHECK(s.acked == 400 && s.flight == 0 && s.retransmitted == 200 && s.window > 7);
}

static void tail_loss() {
    Sender s;
    s.start(.01);
    Range tx{};
    auto emit = [&](Range r) { tx = r; };
    s.send(0, 100, 0, emit);
    s.acknowledge(tx.take(60), .01, 100);
    CHECK(s.acked == 60 && s.flight == 40 && s.window > 10);
    s.expire(.05);
    CHECK(s.retries.empty());
    s.expire(.3);
    CHECK(s.window == 1 && s.retries.size() == 1 && s.flight == 0);
    Range late = tx;
    s.send(0, 40, .3, emit);
    CHECK(tx.offset == 60 && tx.serial > late.serial);
    s.acknowledge(late, .31, 100);
    CHECK(s.acked == 60 && s.flight == 40);
    s.acknowledge(tx, .32, 100);
    CHECK(s.acked == 100 && !s.flight);
    Receiver receiver;
    receiver.deliver(tx);
    receiver.deliver(late);
    receiver.deliver({0, 1, 0, 80});
    CHECK(receiver.unique == 100 && receiver.intervals.size() == 1);
}

static void conservation() {
    // Exercise repeated splits of the same transmission across two queues.
    Switch a, b;
    Sender source;
    Receiver sink;
    source.start(.03);
    Batch feedback;
    Bytes sent = 0;
    constexpr Bytes total = 100003;
    for (int tick = 0; tick < 20000 && source.acked < total; ++tick) {
        double now = tick * .01;
        for (auto r : feedback)
            source.acknowledge(r, now, 1000);
        feedback.clear();
        source.expire(now);
        Bytes n = source.demand(total, 1000, .01);
        sent += n;
        source.send(0, n, now, [&](Range r) { a.ports[0].arriving.append(r); });
        a.ports[0].budget = 853;
        b.ports[0].budget = 601;
        a.update(1234, [&](int, Range r) { b.ports[0].arriving.append(r); });
        b.update(823, [&](int, Range r) {
            sink.deliver(r);
            feedback.push_back(r);
        });
        CHECK(a.queued <= 1234 && b.queued <= 823);
        CHECK(source.next <= total && sink.unique <= total);
    }
    CHECK(source.acked == total && sink.unique == total && !a.queued && !b.queued);
    CHECK(a.dropped && b.dropped && sent == total + a.dropped + b.dropped);
}

int main() {
    overflow();
    shared();
    recovery();
    tail_loss();
    conservation();
    std::cout << "rate-fluid transport checks passed\n";
}
