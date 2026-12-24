// Finite-buffer fluid WAN with ACK-clocked sources.
#include "rate-fluid-transport.hpp"
#include <ross.h>

#include "codes/codes.h"
#include "codes/codes_mapping.h"
#include "codes/configuration.h"
#include "codes/lp-type-lookup.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

static const char* GROUP_NAME = "RATE_FLUID_WAN_GRP";
static const char* TERMINAL_LP_NAME = "rate-fluid-wan-terminal-lp";
static const char* SWITCH_LP_NAME = "rate-fluid-wan-switch-lp";

static constexpr int MAX_PORTS_PER_SWITCH = 128;
static constexpr int MAX_INGRESS_LINKS = 128;
static constexpr double EPS = 1e-9;

enum rate_unit_kind { RATE_UNIT_MBPS = 0, RATE_UNIT_GBPS = 1 };
enum data_unit_kind { DATA_UNIT_MB = 0, DATA_UNIT_GB = 1 };
enum time_unit_kind { TIME_UNIT_MS = 0, TIME_UNIT_S = 1 };

struct unit_observation {
    bool saw_mbps = false;
    bool saw_gbps = false;
    bool saw_mb = false;
    bool saw_gb = false;
    bool saw_ms = false;
    bool saw_s = false;
};

static unit_observation units_seen;
static rate_unit_kind simulation_rate_unit = RATE_UNIT_MBPS;
static data_unit_kind simulation_data_unit = DATA_UNIT_MB;
static time_unit_kind output_time_unit = TIME_UNIT_MS;

struct raw_link_info {
    int dst_switch = -1;
    double bandwidth = 0.0;
};

struct raw_switch_info {
    std::string name;
    int terminal_count = 0;
    int terminal_start = 0;
    double terminal_bandwidth = 100000.0;
    double switch_buffer = 8000.0;
    std::vector<raw_link_info> links;
};

struct terminal_info {
    int switch_id = -1;
    std::string name;
};

struct flow_spec {
    unsigned long long flow_id = 0;
    int source_terminal = -1;
    int destination_terminal = -1;
    double start_seconds = 0.0;
    double size_data = 0.0;
};

struct sim_config {
    char topology_file[1024] = "";
    char flow_file[1024] = "";
    char flow_summary_file[1024] = "rate-fluid-flow-summary.csv";
    double link_latency_seconds = 0.001;
    int steps_per_link = 4;
    int mss = 1460;
    int debug = 0;
};

static sim_config cfg;
static std::vector<raw_switch_info> switches;
static std::vector<terminal_info> terminals;
static std::vector<flow_spec> flow_specs;
static std::map<std::string, int> switch_name_to_id;
static std::vector<std::vector<int>> next_switch_table;
static int total_switch_lps = 0;
static int total_terminal_lps = 0;
static int mpi_rank_global = 0;
static int mpi_size_global = 1;

static double trim_rate_from_mbps(double mbps) {
    return simulation_rate_unit == RATE_UNIT_GBPS ? mbps / 1000.0 : mbps;
}

static double trim_data_from_mb(double mb) {
    return simulation_data_unit == DATA_UNIT_GB ? mb / 1000.0 : mb;
}

static double rate_to_data_per_second(double rate) {
    if (simulation_rate_unit == RATE_UNIT_GBPS && simulation_data_unit == DATA_UNIT_GB)
        return rate / 8.0;
    if (simulation_rate_unit == RATE_UNIT_GBPS && simulation_data_unit == DATA_UNIT_MB)
        return rate * 125.0;
    if (simulation_rate_unit == RATE_UNIT_MBPS && simulation_data_unit == DATA_UNIT_GB)
        return rate / 8000.0;
    return rate / 8.0;
}

static const char* rate_unit_name() {
    return simulation_rate_unit == RATE_UNIT_GBPS ? "Gbps" : "Mbps";
}

static const char* data_unit_name() {
    return simulation_data_unit == DATA_UNIT_GB ? "GB" : "MB";
}

static const char* time_unit_name() {
    return output_time_unit == TIME_UNIT_S ? "s" : "ms";
}

static double seconds_to_output_time(double seconds) {
    return output_time_unit == TIME_UNIT_S ? seconds : seconds * 1000.0;
}

static double seconds_to_ns(double seconds) {
    return seconds * 1.0e9;
}
static double ns_to_seconds(tw_stime ns) {
    return ((double)ns) / 1.0e9;
}

static std::string trim(const std::string& s) {
    size_t b = 0;
    while (b < s.size() && std::isspace((unsigned char)s[b]))
        ++b;
    size_t e = s.size();
    while (e > b && std::isspace((unsigned char)s[e - 1]))
        --e;
    return s.substr(b, e - b);
}

static std::string strip_quotes(std::string s) {
    s = trim(s);
    if (s.size() >= 2 &&
        ((s.front() == '"' && s.back() == '"') || (s.front() == '\'' && s.back() == '\'')))
        return s.substr(1, s.size() - 2);
    return s;
}

static std::string remove_inline_comment(const std::string& s) {
    bool in_quote = false;
    char quote = 0;
    for (size_t i = 0; i < s.size(); ++i) {
        if ((s[i] == '"' || s[i] == '\'') && (i == 0 || s[i - 1] != '\\')) {
            if (!in_quote) {
                in_quote = true;
                quote = s[i];
            } else if (quote == s[i]) {
                in_quote = false;
                quote = 0;
            }
        }
        if (!in_quote && s[i] == '#')
            return s.substr(0, i);
    }
    return s;
}

static int leading_spaces(const std::string& s) {
    int n = 0;
    while (n < (int)s.size() && s[n] == ' ')
        ++n;
    return n;
}

static bool split_key_value(const std::string& line, std::string* key, std::string* value) {
    size_t p = line.find(':');
    if (p == std::string::npos)
        return false;
    *key = trim(line.substr(0, p));
    *value = trim(line.substr(p + 1));
    return !key->empty();
}

static std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    bool quote = false;
    for (char c : line) {
        if (c == '"') {
            quote = !quote;
            continue;
        }
        if (c == ',' && !quote) {
            out.push_back(trim(cur));
            cur.clear();
        } else
            cur.push_back(c);
    }
    out.push_back(trim(cur));
    return out;
}

static double parse_number_and_suffix(const std::string& raw, std::string* suffix) {
    std::string s = trim(strip_quotes(raw));
    errno = 0;
    char* end = nullptr;
    double v = std::strtod(s.c_str(), &end);
    if (errno == ERANGE || end == s.c_str() || !std::isfinite(v) || v < 0.0)
        tw_error(TW_LOC, "invalid quantity '%s'", raw.c_str());
    while (*end && std::isspace((unsigned char)*end))
        ++end;
    *suffix = trim(end);
    return v;
}

static double parse_rate_to_mbps(const std::string& raw) {
    std::string u;
    double v = parse_number_and_suffix(raw, &u);
    if (u == "Mbps") {
        units_seen.saw_mbps = true;
        return v;
    }
    if (u == "Gbps") {
        units_seen.saw_gbps = true;
        return v * 1000.0;
    }
    tw_error(TW_LOC, "rate '%s' must use Mbps or Gbps", raw.c_str());
    return 0.0;
}

static double parse_data_to_mb(const std::string& raw, bool observe_output_unit) {
    std::string u;
    double v = parse_number_and_suffix(raw, &u);
    if (u == "MB") {
        if (observe_output_unit)
            units_seen.saw_mb = true;
        return v;
    }
    if (u == "GB") {
        if (observe_output_unit)
            units_seen.saw_gb = true;
        return v * 1000.0;
    }
    /* Legacy topology-buffer spellings are accepted and converted to bytes.
     * They do not determine the flow-summary data unit. */
    if (u == "Mb")
        return v / 8.0;
    if (u == "Gb")
        return v * 125.0;
    tw_error(TW_LOC, "data quantity '%s' must use MB or GB (legacy Mb/Gb accepted for buffers)",
             raw.c_str());
    return 0.0;
}

static double parse_time_to_seconds(const std::string& raw, bool observe_output_unit) {
    std::string u;
    double v = parse_number_and_suffix(raw, &u);
    if (u == "s" || u == "sec" || u == "second" || u == "seconds") {
        if (observe_output_unit)
            units_seen.saw_s = true;
        return v;
    }
    if (u == "ms" || u == "millisecond" || u == "milliseconds") {
        if (observe_output_unit)
            units_seen.saw_ms = true;
        return v / 1000.0;
    }
    if (u == "us" || u == "microsecond" || u == "microseconds")
        return v / 1.0e6;
    if (u == "ns" || u == "nanosecond" || u == "nanoseconds")
        return v / 1.0e9;
    tw_error(TW_LOC, "time quantity '%s' must use s, ms, us, or ns", raw.c_str());
    return 0.0;
}

static int get_or_add_switch(const std::string& name) {
    auto it = switch_name_to_id.find(name);
    if (it != switch_name_to_id.end())
        return it->second;
    int id = (int)switches.size();
    raw_switch_info sw;
    sw.name = name;
    switches.push_back(sw);
    switch_name_to_id[name] = id;
    return id;
}

static void add_or_update_link(int src, int dst, double mbps) {
    for (auto& l : switches[src].links) {
        if (l.dst_switch == dst) {
            l.bandwidth = mbps;
            return;
        }
    }
    raw_link_info l;
    l.dst_switch = dst;
    l.bandwidth = mbps;
    switches[src].links.push_back(l);
}

static void load_topology_yaml(const char* path) {
    switches.clear();
    terminals.clear();
    switch_name_to_id.clear();
    std::ifstream in(path);
    if (!in)
        tw_error(TW_LOC, "could not open topology file %s", path);
    bool in_topology = false, in_switches = false, in_connections = false;
    int current_switch = -1, current_dst = -1;
    std::string raw;
    while (std::getline(in, raw)) {
        std::string nc = remove_inline_comment(raw);
        if (trim(nc).empty())
            continue;
        int indent = leading_spaces(nc);
        std::string line = trim(nc);
        if (line == "topology:") {
            in_topology = true;
            in_switches = false;
            continue;
        }
        if (in_topology && line == "switches:") {
            in_switches = true;
            current_switch = -1;
            continue;
        }
        std::string key, value;
        if (!split_key_value(line, &key, &value) || !in_switches)
            continue;
        if (indent == 4 && value.empty()) {
            current_switch = get_or_add_switch(key);
            in_connections = false;
            current_dst = -1;
            continue;
        }
        if (current_switch < 0)
            continue;
        if (indent == 6 && key == "connections") {
            in_connections = true;
            current_dst = -1;
            continue;
        }
        if (!in_connections && indent >= 6) {
            if (key == "terminals")
                switches[current_switch].terminal_count = std::atoi(strip_quotes(value).c_str());
            else if (key == "terminal_bandwidth")
                switches[current_switch].terminal_bandwidth = parse_rate_to_mbps(value);
            else if (key == "switch_buffer")
                switches[current_switch].switch_buffer = parse_data_to_mb(value, false);
            continue;
        }
        if (in_connections && indent == 8) {
            current_dst = get_or_add_switch(key);
            if (!value.empty())
                add_or_update_link(current_switch, current_dst, parse_rate_to_mbps(value));
            continue;
        }
        if (in_connections && indent >= 10 && current_dst >= 0 && key == "bandwidth")
            add_or_update_link(current_switch, current_dst, parse_rate_to_mbps(value));
    }
    int start = 0;
    for (int s = 0; s < (int)switches.size(); ++s) {
        switches[s].terminal_start = start;
        for (int j = 0; j < switches[s].terminal_count; ++j) {
            terminal_info t;
            t.switch_id = s;
            std::ostringstream os;
            os << "T" << start;
            t.name = os.str();
            terminals.push_back(t);
            ++start;
        }
    }
    if (switches.empty())
        tw_error(TW_LOC, "topology contains no switches");
    if (terminals.size() < 2)
        tw_error(TW_LOC, "topology must contain at least two terminals");
}

static void load_flow_csv(const char* path) {
    flow_specs.clear();
    std::ifstream in(path);
    if (!in)
        tw_error(TW_LOC, "could not open flow CSV %s", path);
    std::string line;
    int lineno = 0;
    bool header = false;
    std::set<unsigned long long> ids;
    while (std::getline(in, line)) {
        ++lineno;
        std::string s = trim(remove_inline_comment(line));
        if (s.empty())
            continue;
        std::vector<std::string> f = split_csv(s);
        if (!header) {
            if (f.size() != 5 || f[0] != "start_time" || f[1] != "flow_id" ||
                f[2] != "source_terminal" || f[3] != "destination_terminal" || f[4] != "size")
                tw_error(TW_LOC, "flow CSV header must be "
                                 "start_time,flow_id,source_terminal,destination_terminal,size");
            header = true;
            continue;
        }
        if (f.size() != 5)
            tw_error(TW_LOC, "flow CSV %s line %d expected 5 fields", path, lineno);
        char* end = nullptr;
        unsigned long long id = std::strtoull(f[1].c_str(), &end, 10);
        if (end == f[1].c_str() || *end != '\0' || !ids.insert(id).second)
            tw_error(TW_LOC, "invalid or duplicate flow_id '%s' at line %d", f[1].c_str(), lineno);
        long src = std::strtol(f[2].c_str(), &end, 10);
        if (end == f[2].c_str() || *end != '\0' || src < 0 || src >= (long)terminals.size())
            tw_error(TW_LOC, "invalid source_terminal '%s' at line %d", f[2].c_str(), lineno);
        long dst = std::strtol(f[3].c_str(), &end, 10);
        if (end == f[3].c_str() || *end != '\0' || dst < 0 || dst >= (long)terminals.size() ||
            dst == src)
            tw_error(TW_LOC, "invalid destination_terminal '%s' at line %d", f[3].c_str(), lineno);
        flow_spec fs;
        fs.flow_id = id;
        fs.source_terminal = (int)src;
        fs.destination_terminal = (int)dst;
        fs.start_seconds = parse_time_to_seconds(f[0], true);
        fs.size_data = parse_data_to_mb(f[4], true);
        if (fs.size_data <= 0.0)
            tw_error(TW_LOC, "flow size must be positive at line %d", lineno);
        flow_specs.push_back(fs);
    }
    if (!header || flow_specs.empty())
        tw_error(TW_LOC, "flow CSV contains no flows");
    std::sort(flow_specs.begin(), flow_specs.end(), [](const flow_spec& a, const flow_spec& b) {
        if (a.start_seconds != b.start_seconds)
            return a.start_seconds < b.start_seconds;
        return a.flow_id < b.flow_id;
    });
}

static void finalize_units() {
    simulation_rate_unit =
        (units_seen.saw_gbps && !units_seen.saw_mbps) ? RATE_UNIT_GBPS : RATE_UNIT_MBPS;
    simulation_data_unit = (units_seen.saw_gb && !units_seen.saw_mb) ? DATA_UNIT_GB : DATA_UNIT_MB;
    output_time_unit = (units_seen.saw_s && !units_seen.saw_ms) ? TIME_UNIT_S : TIME_UNIT_MS;
    for (auto& sw : switches) {
        sw.terminal_bandwidth = trim_rate_from_mbps(sw.terminal_bandwidth);
        sw.switch_buffer = trim_data_from_mb(sw.switch_buffer);
        for (auto& l : sw.links)
            l.bandwidth = trim_rate_from_mbps(l.bandwidth);
    }
    for (auto& f : flow_specs)
        f.size_data = trim_data_from_mb(f.size_data);
}

static void compute_routes() {
    int n = (int)switches.size();
    next_switch_table.assign(n, std::vector<int>(n, -1));
    for (int src = 0; src < n; ++src) {
        std::vector<int> prev(n, -1), seen(n, 0);
        std::queue<int> q;
        seen[src] = 1;
        q.push(src);
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            for (const auto& l : switches[u].links) {
                int v = l.dst_switch;
                if (!seen[v]) {
                    seen[v] = 1;
                    prev[v] = u;
                    q.push(v);
                }
            }
        }
        for (int dst = 0; dst < n; ++dst) {
            if (dst == src) {
                next_switch_table[src][dst] = src;
                continue;
            }
            if (!seen[dst])
                continue;
            int cur = dst, parent = prev[cur];
            while (parent >= 0 && parent != src) {
                cur = parent;
                parent = prev[cur];
            }
            next_switch_table[src][dst] = cur;
        }
    }
}

static void validate_topology_and_flows() {
    for (size_t switch_id = 0; switch_id < switches.size(); ++switch_id) {
        const raw_switch_info& sw = switches[switch_id];
        const size_t port_count = sw.links.size() + static_cast<size_t>(sw.terminal_count);
        if (port_count > MAX_PORTS_PER_SWITCH) {
            tw_error(TW_LOC, "switch %s requires %zu output ports; MAX_PORTS_PER_SWITCH=%d",
                     sw.name.c_str(), port_count, MAX_PORTS_PER_SWITCH);
        }

        size_t ingress_count = static_cast<size_t>(sw.terminal_count);
        for (const auto& upstream : switches) {
            for (const auto& link : upstream.links) {
                if (link.dst_switch == static_cast<int>(switch_id)) {
                    ++ingress_count;
                    break;
                }
            }
        }
        if (ingress_count > MAX_INGRESS_LINKS) {
            tw_error(TW_LOC, "switch %s requires %zu ingress links; MAX_INGRESS_LINKS=%d",
                     sw.name.c_str(), ingress_count, MAX_INGRESS_LINKS);
        }
        if (sw.terminal_bandwidth <= EPS)
            tw_error(TW_LOC, "switch %s terminal_bandwidth must be positive", sw.name.c_str());
        if (sw.switch_buffer <= EPS)
            tw_error(TW_LOC, "switch %s switch_buffer must be positive", sw.name.c_str());
        for (const auto& link : sw.links) {
            if (link.bandwidth <= EPS) {
                tw_error(TW_LOC, "switch %s has a non-positive link bandwidth", sw.name.c_str());
            }
        }
    }

    for (const flow_spec& flow : flow_specs) {
        const int src_switch = terminals[flow.source_terminal].switch_id;
        const int dst_switch = terminals[flow.destination_terminal].switch_id;
        if (src_switch != dst_switch && next_switch_table[src_switch][dst_switch] < 0) {
            tw_error(TW_LOC, "flow %llu has no route from terminal %d to terminal %d", flow.flow_id,
                     flow.source_terminal, flow.destination_terminal);
        }
    }
}

static void read_relpath(const char* section, const char* key, char* dst, size_t n) {
    char tmp[1024] = {0};
    if (configuration_get_value_relpath(&config, section, key, nullptr, tmp, sizeof(tmp)) > 0)
        std::snprintf(dst, n, "%s", tmp);
}
static void read_string(const char* section, const char* key, char* dst, size_t n) {
    char tmp[1024] = {0};
    if (configuration_get_value(&config, section, key, nullptr, tmp, sizeof(tmp)) > 0)
        std::snprintf(dst, n, "%s", tmp);
}
static void read_int(const char* section, const char* key, int* v) {
    int x = 0;
    if (configuration_get_value_int(&config, section, key, nullptr, &x) == 0)
        *v = x;
}
static void read_time(const char* section, const char* key, double* seconds) {
    char tmp[128] = {0};
    if (configuration_get_value(&config, section, key, nullptr, tmp, sizeof(tmp)) > 0)
        *seconds = parse_time_to_seconds(tmp, false);
}

static void load_config() {
    units_seen = unit_observation{};
    read_relpath("RATE_FLUID_WAN", "topology_file", cfg.topology_file, sizeof(cfg.topology_file));
    read_relpath("RATE_FLUID_WAN", "flow_file", cfg.flow_file, sizeof(cfg.flow_file));
    read_string("RATE_FLUID_WAN", "flow_summary_file", cfg.flow_summary_file,
                sizeof(cfg.flow_summary_file));
    read_time("RATE_FLUID_WAN", "link_latency", &cfg.link_latency_seconds);
    read_int("RATE_FLUID_WAN", "steps_per_link", &cfg.steps_per_link);
    read_int("RATE_FLUID_WAN", "mss_bytes", &cfg.mss);
    if (cfg.steps_per_link < 1 || cfg.mss < 1)
        tw_error(TW_LOC, "invalid resolution or MSS");
    read_int("RATE_FLUID_WAN", "debug", &cfg.debug);
    if (!cfg.topology_file[0] || !cfg.flow_file[0])
        tw_error(TW_LOC, "RATE_FLUID_WAN requires topology_file and flow_file");
    if (cfg.link_latency_seconds <= 0.0)
        tw_error(TW_LOC, "link_latency must be positive");
    load_topology_yaml(cfg.topology_file);
    load_flow_csv(cfg.flow_file);
    finalize_units();
    compute_routes();
    validate_topology_and_flows();
}

static tw_lpid get_switch_gid(int id) {
    tw_lpid gid = 0;
    codes_mapping_get_lp_id(GROUP_NAME, SWITCH_LP_NAME, nullptr, 1, 0, id, &gid);
    return gid;
}
static tw_lpid get_terminal_gid(int id) {
    tw_lpid gid = 0;
    codes_mapping_get_lp_id(GROUP_NAME, TERMINAL_LP_NAME, nullptr, 1, 0, id, &gid);
    return gid;
}

using wan::Bytes;
using wan::Range;
static double step_ns, phase_ns;
static int steps;
static std::vector<int> hops;
static std::vector<Bytes> sizes;
static double scale() {
    return simulation_data_unit == DATA_UNIT_GB ? 1e9 : 1e6;
}
static Bytes bytes(double value) {
    double n = std::round(value * scale());
    if (!std::isfinite(n) || n < 1 || n > 9e18)
        tw_error(TW_LOC, "invalid byte count %g", n);
    return static_cast<Bytes>(n);
}
static Bytes budget(double bandwidth) {
    return bytes(rate_to_data_per_second(bandwidth) * ns_to_seconds(step_ns));
}

static void prepare_transport() {
    steps = cfg.steps_per_link;
    step_ns = std::round(seconds_to_ns(cfg.link_latency_seconds) / steps);
    phase_ns = std::ceil(g_tw_lookahead) + 1;
    if (step_ns <= 2 * phase_ns)
        tw_error(TW_LOC, "resolution too fine for ROSS lookahead");
    for (auto& f : flow_specs) {
        int s = terminals[f.source_terminal].switch_id;
        int d = terminals[f.destination_terminal].switch_id;
        int count = 2;
        while (s != d) {
            s = next_switch_table[s][d];
            ++count;
        }
        hops.push_back(count);
        sizes.push_back(bytes(f.size_data));
    }
    for (auto& sw : switches) {
        bytes(sw.switch_buffer);
        budget(sw.terminal_bandwidth);
        for (auto& link : sw.links)
            budget(link.bandwidth);
    }
}

enum Event { FLOW_START, WINDOW_UPDATE, DATA_ARRIVAL, QUEUE_UPDATE, DELIVERY, ACK_FEEDBACK };
struct Terminal {
    std::map<int, wan::Sender> sources;
    std::map<int, wan::Receiver> sinks;
    wan::Batch feedback;
    bool scheduled = false;
};
template <class T> struct State {
    int id;
    T* current;
};
struct rate_msg {
    Event kind;
    Range range;
    void* before;
    Bytes queued, dropped;
    double end_s;
};
static_assert(std::is_trivially_copyable<rate_msg>::value, "ROSS message must be POD");

// Each logical interval has an arrival phase followed by a local decision.
// Subtract the phase offset on the outgoing hop so it never accumulates.
static void schedule(tw_lp* lp, tw_lpid dest, double delay, Event kind, Range r = {}) {
    tw_event* e = tw_event_new(dest, delay, lp);
    *static_cast<rate_msg*>(tw_event_data(e)) = {kind, r, nullptr, 0, 0, 0};
    tw_event_send(e);
}

// Only the receiving LP owns the undo copy. Outgoing messages always start
// with a null pointer. ROSS cancels child events on rollback.
template <class T> static T& advance(State<T>* s, rate_msg* m) {
    m->before = nullptr;
    if (g_tw_synchronization_protocol != SEQUENTIAL &&
        g_tw_synchronization_protocol != CONSERVATIVE) {
        m->before = new T(*s->current);
    }
    return *s->current;
}
template <class T> static void reverse_event(State<T>* s, tw_bf*, rate_msg* m, tw_lp*) {
    auto* saved = static_cast<T*>(m->before);
    *s->current = std::move(*saved);
    delete saved;
    m->before = nullptr;
}
template <class T> static void commit_event(State<T>* s, tw_bf*, rate_msg* m, tw_lp*) {
    delete static_cast<T*>(m->before);
    m->before = nullptr;
    if (cfg.debug && m->kind == QUEUE_UPDATE)
        std::printf("QUEUE_UPDATE switch=%d end_s=%.12g queued_bytes=%llu dropped_bytes=%llu\n",
                    s->id, m->end_s, (unsigned long long)m->queued, (unsigned long long)m->dropped);
}

static void switch_init(State<wan::Switch>* s, tw_lp* lp) {
    s->id = codes_mapping_get_lp_relative_id(lp->gid, 0, 0);
    s->current = new wan::Switch;
}
static void switch_event(State<wan::Switch>* s, tw_bf*, rate_msg* m, tw_lp* lp) {
    auto& sw = advance(s, m);
    const auto& spec = switches[s->id];
    // Negative keys are local terminal egresses. Other keys are next switches.
    if (m->kind == DATA_ARRIVAL) {
        int dest = flow_specs[m->range.flow].destination_terminal;
        int d = terminals[dest].switch_id;
        int port = d == s->id ? -1 - dest : next_switch_table[s->id][d];
        if (!sw.queued && sw.ports.empty())
            schedule(lp, lp->gid, phase_ns, QUEUE_UPDATE);
        sw.ports[port].arriving.append(m->range);
        return;
    }
    for (auto& entry : sw.ports) {
        if (entry.first < 0)
            entry.second.budget = budget(spec.terminal_bandwidth);
        else {
            const auto it =
                std::find_if(spec.links.begin(), spec.links.end(),
                             [&](const auto& link) { return link.dst_switch == entry.first; });
            if (it == spec.links.end())
                tw_error(TW_LOC, "missing next hop");
            entry.second.budget = budget(it->bandwidth);
        }
    }
    sw.update(bytes(spec.switch_buffer), [&](int port, Range r) {
        double delay = steps * step_ns - phase_ns;
        if (port < 0)
            schedule(lp, get_terminal_gid(-1 - port), delay + step_ns, DELIVERY, r);
        else
            schedule(lp, get_switch_gid(port), delay, DATA_ARRIVAL, r);
    });
    m->end_s = ns_to_seconds(tw_now(lp) - 2 * phase_ns + step_ns);
    m->queued = sw.queued;
    m->dropped = sw.dropped;
    if (sw.queued)
        schedule(lp, lp->gid, step_ns, QUEUE_UPDATE);
    else
        sw.ports.clear();
}
static void switch_finalize(State<wan::Switch>* s, tw_lp*) {
    std::printf("switch=%d queued_bytes=%llu dropped_bytes=%llu\n", s->id,
                (unsigned long long)s->current->queued, (unsigned long long)s->current->dropped);
    delete s->current;
}

static void terminal_init(State<Terminal>* s, tw_lp* lp) {
    s->id = codes_mapping_get_lp_relative_id(lp->gid, 0, 0);
    s->current = new Terminal;
    for (int i = 0; i < (int)flow_specs.size(); ++i) {
        const auto& f = flow_specs[i];
        if (f.destination_terminal == s->id)
            s->current->sinks.try_emplace(i);
        if (f.source_terminal == s->id) {
            double tick = std::ceil(std::round(seconds_to_ns(f.start_seconds)) / step_ns);
            schedule(lp, lp->gid, phase_ns + tick * step_ns, FLOW_START, {i, 0, 0, 0});
        }
    }
}
static void terminal_event(State<Terminal>* s, tw_bf*, rate_msg* m, tw_lp* lp) {
    auto& t = advance(s, m);
    int i = m->range.flow;
    double now = ns_to_seconds(tw_now(lp) - phase_ns);
    double dt = ns_to_seconds(step_ns);
    switch (m->kind) {
    case FLOW_START:
        t.sources[i].start(2.0 * hops[i] * steps * dt);
        if (!t.scheduled)
            schedule(lp, lp->gid, phase_ns, WINDOW_UPDATE);
        t.scheduled = true;
        return;
    case DELIVERY: {
        auto& sink = t.sinks.at(i);
        sink.deliver(m->range);
        if (sink.unique == sizes[i] && sink.finish < 0)
            sink.finish = now;
        schedule(lp, get_terminal_gid(flow_specs[i].source_terminal), step_ns * steps * hops[i],
                 ACK_FEEDBACK, m->range);
        return;
    }
    case ACK_FEEDBACK:
        if (t.sources.count(i))
            t.feedback.push_back(m->range);
        return;
    case WINDOW_UPDATE:
        break;
    default:
        tw_error(TW_LOC, "invalid terminal event");
    }

    now = ns_to_seconds(tw_now(lp) - 2 * phase_ns);
    std::sort(t.feedback.begin(), t.feedback.end());
    for (auto r : t.feedback)
        t.sources.at(r.flow).acknowledge(r, now, cfg.mss);
    t.feedback.clear();
    int first = terminals[s->id].switch_id;
    Bytes capacity = budget(switches[first].terminal_bandwidth);
    // Share only the local access NIC. Remote bottlenecks affect senders
    // through delayed ACKs and loss, never through a switch allocation.
    std::vector<std::pair<Bytes, int>> requests;
    for (auto it = t.sources.begin(); it != t.sources.end();) {
        auto& sender = it->second;
        int id = it->first;
        if (sender.acked == sizes[id]) {
            it = t.sources.erase(it);
            continue;
        }
        sender.expire(now);
        Bytes n = sender.demand(sizes[id], cfg.mss, dt);
        if (n)
            requests.emplace_back(n, id);
        ++it;
    }
    std::sort(requests.begin(), requests.end());
    size_t remaining = requests.size();
    for (auto [n, id] : requests) {
        Bytes grant = std::min(n, capacity / remaining--);
        capacity -= grant;
        t.sources.at(id).send(id, grant, now, [&](Range r) {
            schedule(lp, get_switch_gid(first), steps * step_ns - phase_ns, DATA_ARRIVAL, r);
        });
    }
    t.scheduled = !t.sources.empty();
    if (t.scheduled)
        schedule(lp, lp->gid, step_ns, WINDOW_UPDATE);
}

static std::string rank_summary_path(int rank) {
    return std::string(cfg.flow_summary_file) + ".rank" + std::to_string(rank);
}
static void terminal_finalize(State<Terminal>* s, tw_lp*) {
    std::ofstream out(rank_summary_path(mpi_rank_global), std::ios::app);
    out.precision(15);
    for (auto& entry : s->current->sinks) {
        auto& f = flow_specs[entry.first];
        auto& sink = entry.second;
        out << f.flow_id << ',' << f.source_terminal << ',' << f.destination_terminal << ','
            << seconds_to_output_time(f.start_seconds) << ',' << f.size_data << ','
            << (sink.finish >= 0) << ',' << sink.unique / scale() << ',';
        if (sink.finish >= 0)
            out << seconds_to_output_time(sink.finish) << ','
                << seconds_to_output_time(sink.finish - f.start_seconds);
        else
            out << "NA,NA";
        out << '\n';
    }
    delete s->current;
}
static tw_lptype terminal_lp = {(init_f)terminal_init,
                                nullptr,
                                (event_f)terminal_event,
                                (revent_f)reverse_event<Terminal>,
                                (commit_f)commit_event<Terminal>,
                                (final_f)terminal_finalize,
                                (map_f)codes_mapping,
                                sizeof(State<Terminal>)};
static tw_lptype switch_lp = {(init_f)switch_init,
                              nullptr,
                              (event_f)switch_event,
                              (revent_f)reverse_event<wan::Switch>,
                              (commit_f)commit_event<wan::Switch>,
                              (final_f)switch_finalize,
                              (map_f)codes_mapping,
                              sizeof(State<wan::Switch>)};

static void add_lp_types() {
    lp_type_register(TERMINAL_LP_NAME, &terminal_lp);
    lp_type_register(SWITCH_LP_NAME, &switch_lp);
}


static int configured_message_size() {
    int n = 0;
    if (configuration_get_value_int(&config, "PARAMS", "message_size", nullptr, &n) != 0)
        return 0;
    return n;
}

static void validate_message_size(int rank) {
    int n = configured_message_size();
    if (n <= 0 || (size_t)n < sizeof(rate_msg)) {
        if (rank == 0)
            std::fprintf(stderr,
                         "rate-fluid-wan: PARAMS.message_size=%d but sizeof(rate_msg)=%zu; "
                         "increase message_size\n",
                         n, sizeof(rate_msg));
        MPI_Abort(MPI_COMM_CODES, 1);
    }
}

static const char* find_config_arg(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--") == 0)
            continue;

        /*
         * tw_init() consumes ROSS options and may also remove the "--"
         * separator. At this point the application configuration file is
         * therefore simply the remaining non-option argument. Accept both
         * layouts so this works whether ROSS preserves the separator or not.
         */
        if (argv[i][0] != '-')
            return argv[i];
    }
    return nullptr;
}

static void prepare_rank_summary_file() {
    std::ofstream out(rank_summary_path(mpi_rank_global), std::ios::trunc);
}

static void merge_summary_files() {
    MPI_Barrier(MPI_COMM_CODES);
    if (mpi_rank_global != 0)
        return;
    std::ofstream out(cfg.flow_summary_file, std::ios::trunc);
    if (!out) {
        std::fprintf(stderr, "could not write flow summary %s\n", cfg.flow_summary_file);
        return;
    }
    out << "flow_id,source_terminal,destination_terminal,start_" << time_unit_name() << ",size_"
        << data_unit_name() << ",completed,received_" << data_unit_name() << ",finish_"
        << time_unit_name() << ",fct_" << time_unit_name() << "\n";
    for (int rank = 0; rank < mpi_size_global; ++rank) {
        std::ifstream in(rank_summary_path(rank));
        std::string line;
        while (std::getline(in, line))
            if (!line.empty())
                out << line << '\n';
        std::remove(rank_summary_path(rank).c_str());
    }
}

int main(int argc, char** argv) {
    int rank = 0;

    tw_init(&argc, &argv);
    codes_comm_update();

    const char* config_file = find_config_arg(argc, argv);
    if (!config_file) {
        std::printf("Usage: mpirun -np <n> %s --sync=1 -- <config.{conf,yaml}>\n", argv[0]);
        MPI_Finalize();
        return 1;
    }

    MPI_Comm_rank(MPI_COMM_CODES, &rank);
    MPI_Comm_size(MPI_COMM_CODES, &mpi_size_global);
    mpi_rank_global = rank;

    if (configuration_load(config_file, MPI_COMM_CODES, &config) != 0) {
        if (rank == 0)
            std::fprintf(stderr, "rate-fluid-wan: failed to load configuration %s\n", config_file);
        MPI_Finalize();
        return 1;
    }

    load_config();
    prepare_transport();
    validate_message_size(rank);
    add_lp_types();
    codes_mapping_setup();

    /* Honor --end and the current CODES simulation.end_time/PARAMS.end_time
     * handling.  Use one year only as a fallback when neither was supplied. */
    if (g_tw_ts_end == 100000.0)
        g_tw_ts_end = seconds_to_ns(60.0 * 60.0 * 24.0 * 365.0);
    total_switch_lps = codes_mapping_get_lp_count(GROUP_NAME, 0, SWITCH_LP_NAME, nullptr, 1);
    total_terminal_lps = codes_mapping_get_lp_count(GROUP_NAME, 0, TERMINAL_LP_NAME, nullptr, 1);
    if (total_switch_lps != (int)switches.size())
        tw_error(TW_LOC, "config has %d switch LPs; topology has %zu", total_switch_lps,
                 switches.size());
    if (total_terminal_lps != (int)terminals.size())
        tw_error(TW_LOC, "config has %d terminal LPs; topology has %zu", total_terminal_lps,
                 terminals.size());
    if (rank == 0) {
        std::printf("rate-fluid-wan: switches=%zu terminals=%zu flows=%zu latency=%.6f ms "
                    "rate_unit=%s data_unit=%s time_unit=%s steps_per_link=%d debug=%d\n",
                    switches.size(), terminals.size(), flow_specs.size(),
                    cfg.link_latency_seconds * 1000.0, rate_unit_name(), data_unit_name(),
                    time_unit_name(), cfg.steps_per_link, cfg.debug);
    }
    prepare_rank_summary_file();
    MPI_Barrier(MPI_COMM_CODES);
    tw_run();
    merge_summary_files();
    configuration_free(&config);
    tw_end();
    return 0;
}
