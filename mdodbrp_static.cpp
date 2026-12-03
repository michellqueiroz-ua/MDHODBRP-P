#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace {

constexpr int kHorizon = 1000000000;
constexpr size_t kMaxSaTargetVehicles = 64;  // shortcut: sample up to 64 active vehicles per SA move on huge fleets; raise if needed

struct Config {
    std::string requests_file;
    std::string travel_time_file;
    std::string output_file;
    std::string kpi_file;
    std::string passenger_file;
    int instance_type = 3;  // 1=festival, 2=commuting, 3=standard
    int number_depots = 0;
    std::vector<int> depots;
    int type_vehicles = 0;
    std::vector<int> capacities;
    std::vector<int> fleet;
    double fleet_pct[3] = {-1.0, -1.0, -1.0};
    int seed = 1;
    double init_temperature = 1.3;
    double lambda = 0.9;
    int maxnrep = 350;
    int increase_rep = 800;
    int max_static_iterations = 5000;
    int max_requests = 0;
    bool greedy_only = false;
    bool hard_latest_departure = false;
    int latest_arrival_shift = 0;
    int threads = 1;
    int max_retries = 1;
};

struct Request {
    int id = 0;
    int earliest_departure = 0;
    int latest_departure = 0;
    int latest_arrival = 0;
    int direct_travel_time = 0;
    std::vector<int> stops_origin;
    std::vector<int> stops_destination;
    std::vector<int> walk_origin;       // seconds
    std::vector<int> pickup_late;       // latest feasible departure per origin stop
    int max_pickup_late = INT_MIN;
    bool servable = false;
};

struct Stop {
    int station = 0;
    std::vector<int> pickups;
    std::vector<int> dropoffs;
    int arrival = 0;
    int departure = 0;
    int slack = kHorizon;
    int future_wait = 0;
    int free_capacity = 0;
};

struct Vehicle {
    int id = 0;
    int depot = 0;
    int capacity = 0;
    std::vector<Stop> route;
    long long ride_time = 0;
};

struct Solution {
    std::vector<Vehicle> vehicles;
    std::vector<int> vehicle_assigned;
    std::vector<int> user_ride_time;
    std::vector<int> dep_from_home;
    long long total_ride_time = 0;
    long long third_party_cost = 0;
    int served_count = 0;

    long long objective() const { return total_ride_time + third_party_cost; }
};

struct Problem {
    std::vector<std::vector<int>> travel_time;
    std::vector<Request> requests;

    int num_stations() const { return static_cast<int>(travel_time.size()); }
    int num_requests() const { return static_cast<int>(requests.size()); }
    int tt1(int a, int b) const { return std::max(1, travel_time[a][b]); }
};

struct EvalScratch {
    std::vector<int> seen_stamp;
    std::vector<int> pick_dep;
    std::vector<int> pick_station;
    int stamp = 1;

    explicit EvalScratch(int num_requests = 0)
        : seen_stamp(num_requests, 0),
          pick_dep(num_requests, 0),
          pick_station(num_requests, 0) {}

    void ensure(int num_requests) {
        if (static_cast<int>(seen_stamp.size()) < num_requests) {
            seen_stamp.assign(num_requests, 0);
            pick_dep.assign(num_requests, 0);
            pick_station.assign(num_requests, 0);
            stamp = 1;
        }
    }
};

struct InsertionCand {
    int vehicle_id = -1;
    long long delta_urt = 0;
    long long veh_urt = 0;
    int dep_home = 0;
    int depot_tt = 0;
    Vehicle vehicle;
};

std::string trim(const std::string &s) {
    size_t b = 0;
    while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n')) {
        ++b;
    }
    size_t e = s.size();
    while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n')) {
        --e;
    }
    return s.substr(b, e - b);
}

std::vector<std::string> split_csv(const std::string &line) {
    std::vector<std::string> cells;
    std::string cell;
    bool quoted = false;
    for (char c : line) {
        if (c == '"') {
            quoted = !quoted;
        } else if (c == ',' && !quoted) {
            cells.push_back(cell);
            cell.clear();
        } else if (c != '\r') {
            cell += c;
        }
    }
    cells.push_back(cell);
    return cells;
}

std::vector<double> parse_number_list(std::string s) {
    for (char &c : s) {
        if (c == '[' || c == ']' || c == ',') {
            c = ' ';
        }
    }
    std::vector<double> values;
    std::stringstream ss(s);
    double v = 0.0;
    while (ss >> v) {
        values.push_back(v);
    }
    return values;
}

bool is_flag_token(const char *s) {
    return s[0] == '-' && s[1] == '-';
}

bool parse_int_strict(const std::string &s, int &out) {
    try {
        size_t pos = 0;
        long long val = std::stoll(s, &pos);
        if (pos != s.size() || val < INT_MIN || val > INT_MAX) return false;
        out = static_cast<int>(val);
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_double_strict(const std::string &s, double &out) {
    try {
        size_t pos = 0;
        double val = std::stod(s, &pos);
        if (pos != s.size() || !std::isfinite(val)) return false;
        out = val;
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_args(int argc, char **argv, Config &cfg) {
    for (int i = 1; i < argc; ++i) {
        std::string flag = argv[i];
        auto need_val = [&](const std::string &name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "ERROR: " << name << " requires a value\n";
                std::exit(1);
            }
            return argv[++i];
        };

        if (flag == "--filename_requests") {
            std::string first = need_val(flag);
            int maybe_type = 0;
            if (i + 1 < argc && !is_flag_token(argv[i + 1]) && parse_int_strict(first, maybe_type)) {
                cfg.instance_type = maybe_type;
                cfg.requests_file = need_val(flag);
            } else {
                cfg.requests_file = first;
            }
        } else if (flag == "--filename_travel_time") {
            cfg.travel_time_file = need_val(flag);
        } else if (flag == "--output_file") {
            cfg.output_file = need_val(flag);
        } else if (flag == "--kpi_file") {
            cfg.kpi_file = need_val(flag);
        } else if (flag == "--passenger_file") {
            cfg.passenger_file = need_val(flag);
        } else if (flag == "--number_depots") {
            if (!parse_int_strict(need_val(flag), cfg.number_depots) || cfg.number_depots <= 0) {
                std::cerr << "ERROR: invalid --number_depots\n";
                return false;
            }
        } else if (flag == "--depot") {
            while (i + 1 < argc && !is_flag_token(argv[i + 1])) {
                int d = 0;
                if (!parse_int_strict(argv[++i], d)) {
                    std::cerr << "ERROR: invalid depot ID\n";
                    return false;
                }
                cfg.depots.push_back(d);
            }
        } else if (flag == "--type_vehicles") {
            if (!parse_int_strict(need_val(flag), cfg.type_vehicles) || cfg.type_vehicles <= 0) {
                std::cerr << "ERROR: invalid --type_vehicles\n";
                return false;
            }
        } else if (flag == "--capacity_vehicles") {
            while (i + 1 < argc && !is_flag_token(argv[i + 1])) {
                int c = 0;
                if (!parse_int_strict(argv[++i], c) || c <= 0) {
                    std::cerr << "ERROR: invalid vehicle capacity\n";
                    return false;
                }
                cfg.capacities.push_back(c);
            }
        } else if (flag == "--fleet") {
            while (i + 1 < argc && !is_flag_token(argv[i + 1])) {
                int n = 0;
                if (!parse_int_strict(argv[++i], n) || n < 0) {
                    std::cerr << "ERROR: invalid --fleet count\n";
                    return false;
                }
                cfg.fleet.push_back(n);
            }
        } else if (flag == "--number_vehicles1") {
            if (!parse_double_strict(need_val(flag), cfg.fleet_pct[0]) || cfg.fleet_pct[0] < 0.0) {
                std::cerr << "ERROR: invalid --number_vehicles1\n";
                return false;
            }
        } else if (flag == "--number_vehicles2") {
            if (!parse_double_strict(need_val(flag), cfg.fleet_pct[1]) || cfg.fleet_pct[1] < 0.0) {
                std::cerr << "ERROR: invalid --number_vehicles2\n";
                return false;
            }
        } else if (flag == "--number_vehicles3") {
            if (!parse_double_strict(need_val(flag), cfg.fleet_pct[2]) || cfg.fleet_pct[2] < 0.0) {
                std::cerr << "ERROR: invalid --number_vehicles3\n";
                return false;
            }
        } else if (flag == "--seed") {
            if (!parse_int_strict(need_val(flag), cfg.seed)) {
                std::cerr << "ERROR: invalid --seed\n";
                return false;
            }
        } else if (flag == "--init_temperature") {
            if (!parse_double_strict(need_val(flag), cfg.init_temperature) || cfg.init_temperature <= 0.0) {
                std::cerr << "ERROR: invalid --init_temperature\n";
                return false;
            }
        } else if (flag == "--lambda") {
            if (!parse_double_strict(need_val(flag), cfg.lambda) || cfg.lambda <= 0.0 || cfg.lambda > 1.0) {
                std::cerr << "ERROR: invalid --lambda (expected in (0, 1])\n";
                return false;
            }
        } else if (flag == "--maxnrep") {
            if (!parse_int_strict(need_val(flag), cfg.maxnrep) || cfg.maxnrep <= 0) {
                std::cerr << "ERROR: invalid --maxnrep\n";
                return false;
            }
        } else if (flag == "--increase_rep") {
            if (!parse_int_strict(need_val(flag), cfg.increase_rep) || cfg.increase_rep < 0) {
                std::cerr << "ERROR: invalid --increase_rep\n";
                return false;
            }
        } else if (flag == "--max_static_iterations") {
            if (!parse_int_strict(need_val(flag), cfg.max_static_iterations) || cfg.max_static_iterations < 0) {
                std::cerr << "ERROR: invalid --max_static_iterations\n";
                return false;
            }
        } else if (flag == "--max_requests") {
            if (!parse_int_strict(need_val(flag), cfg.max_requests) || cfg.max_requests < 0) {
                std::cerr << "ERROR: invalid --max_requests\n";
                return false;
            }
        } else if (flag == "--total_requests") {
            (void)need_val(flag);  // accepted for CLI compatibility with legacy scripts
        } else if (flag == "--greedy_only") {
            cfg.greedy_only = true;
        } else if (flag == "--hard_latest_departure") {
            cfg.hard_latest_departure = true;
        } else if (flag == "--latest_arrival_shift") {
            if (!parse_int_strict(need_val(flag), cfg.latest_arrival_shift)) {
                std::cerr << "ERROR: invalid --latest_arrival_shift\n";
                return false;
            }
        } else if (flag == "--threads") {
            if (!parse_int_strict(need_val(flag), cfg.threads) || cfg.threads <= 0) {
                std::cerr << "ERROR: invalid --threads\n";
                return false;
            }
        } else if (flag == "--max_retries") {
            if (!parse_int_strict(need_val(flag), cfg.max_retries) || cfg.max_retries < 0) {
                std::cerr << "ERROR: invalid --max_retries\n";
                return false;
            }
        } else {
            std::cerr << "ERROR: unknown argument: " << flag << "\n";
            return false;
        }
    }

    if (cfg.requests_file.empty() || cfg.travel_time_file.empty()) {
        std::cerr << "ERROR: --filename_requests and --filename_travel_time are required\n";
        return false;
    }
    if (cfg.number_depots <= 0) cfg.number_depots = static_cast<int>(cfg.depots.size());
    if (cfg.type_vehicles <= 0) cfg.type_vehicles = static_cast<int>(cfg.capacities.size());
    if (cfg.number_depots <= 0 || static_cast<int>(cfg.depots.size()) != cfg.number_depots) {
        std::cerr << "ERROR: depot count mismatch (--number_depots vs --depot)\n";
        return false;
    }
    if (cfg.type_vehicles <= 0 || static_cast<int>(cfg.capacities.size()) != cfg.type_vehicles) {
        std::cerr << "ERROR: vehicle type count mismatch (--type_vehicles vs --capacity_vehicles)\n";
        return false;
    }
    if (!cfg.fleet.empty() && static_cast<int>(cfg.fleet.size()) != cfg.type_vehicles) {
        std::cerr << "ERROR: --fleet count mismatch with --type_vehicles\n";
        return false;
    }
    bool has_pct = (cfg.fleet_pct[0] >= 0.0 || cfg.fleet_pct[1] >= 0.0 || cfg.fleet_pct[2] >= 0.0);
    if (cfg.fleet.empty() && !has_pct) {
        std::cerr << "ERROR: specify either --fleet or --number_vehicles1/2/3\n";
        return false;
    }
    if (cfg.fleet.empty() && cfg.type_vehicles > 3) {
        std::cerr << "ERROR: --number_vehicles1/2/3 supports at most 3 vehicle types; use --fleet\n";
        return false;
    }
    if (cfg.output_file.empty() && cfg.kpi_file.empty() && cfg.passenger_file.empty()) {
        cfg.output_file = "results_static.txt";
    }
    return true;
}

std::vector<std::vector<int>> read_travel_time(const std::string &path) {
    std::ifstream file(path);
    if (!file) {
        std::cerr << "ERROR: cannot open travel time file: " << path << "\n";
        std::exit(1);
    }
    std::string line;
    if (!std::getline(file, line)) {
        std::cerr << "ERROR: empty travel time file: " << path << "\n";
        std::exit(1);
    }
    std::vector<std::vector<int>> tt;
    while (std::getline(file, line)) {
        if (trim(line).empty()) continue;
        std::vector<std::string> cells = split_csv(line);
        if (cells.size() < 2) {
            std::cerr << "ERROR: malformed travel time row in " << path << "\n";
            std::exit(1);
        }
        std::vector<int> row;
        row.reserve(cells.size() - 1);
        for (size_t c = 1; c < cells.size(); ++c) {
            row.push_back(static_cast<int>(std::atof(cells[c].c_str())));
        }
        tt.push_back(std::move(row));
    }
    if (tt.empty()) {
        std::cerr << "ERROR: no matrix rows in travel time file: " << path << "\n";
        std::exit(1);
    }
    size_t n = tt.size();
    for (size_t i = 0; i < n; ++i) {
        if (tt[i].size() != n) {
            std::cerr << "ERROR: travel time matrix is not square at row " << i << "\n";
            std::exit(1);
        }
    }
    return tt;
}

void read_requests(const std::string &path, const Config &cfg, Problem &prob, std::mt19937 &rng) {
    std::ifstream file(path);
    if (!file) {
        std::cerr << "ERROR: cannot open requests file: " << path << "\n";
        std::exit(1);
    }
    std::string line;
    if (!std::getline(file, line)) {
        std::cerr << "ERROR: empty requests file: " << path << "\n";
        std::exit(1);
    }
    std::vector<std::string> header = split_csv(line);
    std::map<std::string, int> col;
    for (size_t c = 0; c < header.size(); ++c) {
        col[trim(header[c])] = static_cast<int>(c);
    }
    for (const char *req_col : {"earliest_departure", "latest_departure", "latest_arrival",
                                "direct_travel_time", "stops_orgn", "stops_dest"}) {
        if (!col.count(req_col)) {
            std::cerr << "ERROR: requests file " << path << " missing column: " << req_col << "\n";
            std::exit(1);
        }
    }

    auto has_col = [&](const char *name) { return col.count(name) > 0; };
    auto get_int = [&](const std::vector<std::string> &cells, const char *name) {
        int idx = col[name];
        return static_cast<int>(std::atof(cells[idx].c_str()));
    };

    const bool has_walk_o = has_col("stops_orgn_walking_distance");
    const bool has_walk_speed = has_col("walk_speed");
    const bool has_w2 = has_col("earliest2_departure") && has_col("latest2_departure") && has_col("latest2_arrival");
    const bool has_w3 = has_col("earliest3_departure") && has_col("latest3_departure") && has_col("latest3_arrival");
    std::uniform_real_distribution<double> u01(0.0, 1.0);

    int n_stations = prob.num_stations();
    int row = 0;
    while (std::getline(file, line)) {
        if (trim(line).empty()) continue;
        if (cfg.max_requests > 0 && static_cast<int>(prob.requests.size()) >= cfg.max_requests) break;

        std::vector<std::string> cells = split_csv(line);
        if (cells.size() < header.size()) {
            std::cerr << "ERROR: short CSV row " << row << " in " << path << "\n";
            std::exit(1);
        }
        ++row;

        Request r;
        r.id = static_cast<int>(std::atof(cells[0].c_str()));
        r.earliest_departure = get_int(cells, "earliest_departure");
        r.latest_departure = get_int(cells, "latest_departure");
        r.latest_arrival = get_int(cells, "latest_arrival");
        r.direct_travel_time = get_int(cells, "direct_travel_time");

        if (cfg.instance_type == 2 && has_w2) {
            if (u01(rng) <= 0.6) {
                r.earliest_departure = get_int(cells, "earliest2_departure");
                r.latest_departure = get_int(cells, "latest2_departure");
                r.latest_arrival = get_int(cells, "latest2_arrival");
            }
        } else if (cfg.instance_type == 1 && has_w2) {
            double y = u01(rng);
            if (y >= 0.2 && y <= 0.6) {
                r.earliest_departure = get_int(cells, "earliest2_departure");
                r.latest_departure = get_int(cells, "latest2_departure");
                r.latest_arrival = get_int(cells, "latest2_arrival");
            } else if (y > 0.6 && has_w3) {
                r.earliest_departure = get_int(cells, "earliest3_departure");
                r.latest_departure = get_int(cells, "latest3_departure");
                r.latest_arrival = get_int(cells, "latest3_arrival");
            }
        }
        r.latest_arrival += cfg.latest_arrival_shift;

        for (double v : parse_number_list(cells[col["stops_orgn"]])) {
            int s = static_cast<int>(v);
            if (s < 0 || s >= n_stations) {
                std::cerr << "ERROR: request " << r.id << " origin station " << s
                          << " out of range [0, " << (n_stations - 1) << "]\n";
                std::exit(1);
            }
            r.stops_origin.push_back(s);
        }
        for (double v : parse_number_list(cells[col["stops_dest"]])) {
            int s = static_cast<int>(v);
            if (s < 0 || s >= n_stations) {
                std::cerr << "ERROR: request " << r.id << " destination station " << s
                          << " out of range [0, " << (n_stations - 1) << "]\n";
                std::exit(1);
            }
            r.stops_destination.push_back(s);
        }
        if (r.stops_origin.empty() || r.stops_destination.empty()) {
            std::cerr << "ERROR: request " << r.id << " has empty origin or destination stops\n";
            std::exit(1);
        }

        double ws = has_walk_speed ? std::atof(cells[col["walk_speed"]].c_str()) : 0.0;
        r.walk_origin.assign(r.stops_origin.size(), 0);
        if (has_walk_o) {
            std::vector<double> raw = parse_number_list(cells[col["stops_orgn_walking_distance"]]);
            for (size_t k = 0; k < std::min(r.stops_origin.size(), raw.size()); ++k) {
                r.walk_origin[k] = (ws > 0.0) ? static_cast<int>(std::ceil(raw[k] / ws))
                                              : static_cast<int>(raw[k]);
            }
        }

        r.pickup_late.resize(r.stops_origin.size());
        for (size_t oi = 0; oi < r.stops_origin.size(); ++oi) {
            int s_o = r.stops_origin[oi];
            int late = INT_MIN;
            for (int s_d : r.stops_destination) {
                late = std::max(late, r.latest_arrival - prob.tt1(s_o, s_d));
            }
            if (cfg.hard_latest_departure) {
                late = std::min(late, r.latest_departure);
            }
            r.pickup_late[oi] = late;
            if (late > r.max_pickup_late) r.max_pickup_late = late;
            if (r.earliest_departure <= late) r.servable = true;
        }

        prob.requests.push_back(std::move(r));
    }
}

int pickup_late_at(const Problem &prob, const Request &req, int station, bool hard_ld) {
    for (size_t i = 0; i < req.stops_origin.size(); ++i) {
        if (req.stops_origin[i] == station) return req.pickup_late[i];
    }
    int late = INT_MIN;
    for (int s_d : req.stops_destination) {
        late = std::max(late, req.latest_arrival - prob.tt1(station, s_d));
    }
    if (hard_ld) late = std::min(late, req.latest_departure);
    return late;
}

// Recompute arrival, departure, free_capacity, slack, and ride_time for vehicle v.
// Returns false without guarantees on route times if any feasibility rule is violated.
bool evaluate_route(const Problem &prob, Vehicle &v, bool hard_ld, EvalScratch &scratch,
                    long long *out_urt = nullptr) {
    const int S = static_cast<int>(v.route.size());
    if (S < 2) return false;
    if (S == 2) {
        v.route[0].arrival = 0;
        v.route[0].departure = 0;
        v.route[0].slack = kHorizon;
        v.route[0].future_wait = 0;
        v.route[0].free_capacity = v.capacity;
        v.route[1].arrival = kHorizon;
        v.route[1].departure = kHorizon;
        v.route[1].slack = kHorizon;
        v.route[1].future_wait = 0;
        v.route[1].free_capacity = v.capacity;
        v.ride_time = 0;
        if (out_urt) *out_urt = 0;
        return true;
    }

    scratch.ensure(prob.num_requests());
    if (scratch.stamp >= INT_MAX - 2) {
        scratch.seen_stamp.assign(prob.num_requests(), 0);
        scratch.stamp = 1;
    }
    const int stamp = ++scratch.stamp;

    if (!v.route[0].pickups.empty() || !v.route[0].dropoffs.empty() ||
        !v.route[S - 1].pickups.empty() || !v.route[S - 1].dropoffs.empty()) {
        return false;
    }

    int first_ed = 0;
    for (int p : v.route[1].pickups) {
        first_ed = std::max(first_ed, prob.requests[p].earliest_departure);
    }
    int dep0 = std::max(0, first_ed - prob.tt1(v.route[0].station, v.route[1].station));
    v.route[0].arrival = dep0;
    v.route[0].departure = dep0;
    v.route[0].free_capacity = v.capacity;
    v.route[0].slack = kHorizon;

    int load = 0;
    long long urt = 0;
    for (int i = 1; i <= S - 2; ++i) {
        Stop &st = v.route[i];
        int arr = v.route[i - 1].departure + prob.tt1(v.route[i - 1].station, st.station);

        for (int p : st.dropoffs) {
            if (scratch.seen_stamp[p] != stamp) return false;
            if (--load < 0) return false;
            const Request &req = prob.requests[p];
            if (arr > req.latest_arrival) return false;
            int ride = arr - scratch.pick_dep[p];
            if (ride < prob.tt1(scratch.pick_station[p], st.station)) return false;
            urt += ride;
            scratch.seen_stamp[p] = -stamp;  // mark dropped
        }

        int dep = arr;
        for (int p : st.pickups) {
            dep = std::max(dep, prob.requests[p].earliest_departure);
        }
        for (int p : st.pickups) {
            if (++load > v.capacity) return false;
            if (scratch.seen_stamp[p] == stamp || scratch.seen_stamp[p] == -stamp) return false;
            const Request &req = prob.requests[p];
            int plate = pickup_late_at(prob, req, st.station, hard_ld);
            if (arr > plate || dep > plate) return false;
            scratch.seen_stamp[p] = stamp;
            scratch.pick_dep[p] = dep;
            scratch.pick_station[p] = st.station;
        }

        st.arrival = arr;
        st.departure = dep;
        st.free_capacity = v.capacity - load;
    }

    if (load != 0) return false;
    v.route[S - 1].arrival = v.route[S - 2].departure + prob.tt1(v.route[S - 2].station, v.route[S - 1].station);
    v.route[S - 1].departure = v.route[S - 1].arrival;
    v.route[S - 1].free_capacity = v.capacity;
    v.route[S - 1].slack = kHorizon;
    v.route[S - 1].future_wait = 0;

    for (int i = S - 2; i >= 1; --i) {
        int local_slack = kHorizon;
        for (int p : v.route[i].dropoffs) {
            local_slack = std::min(local_slack, prob.requests[p].latest_arrival - v.route[i].arrival);
        }
        for (int p : v.route[i].pickups) {
            int plate = pickup_late_at(prob, prob.requests[p], v.route[i].station, hard_ld);
            local_slack = std::min(local_slack, plate - v.route[i].arrival);
        }
        v.route[i].slack = std::min(local_slack, v.route[i + 1].slack);
        v.route[i].future_wait = (v.route[i].departure - v.route[i].arrival) + v.route[i + 1].future_wait;
    }

    v.ride_time = urt;
    if (out_urt) *out_urt = urt;
    return true;
}

void remove_passenger(const Problem &prob, Vehicle &v, int p, bool hard_ld, EvalScratch &scratch) {
    for (int i = 1; i + 1 < static_cast<int>(v.route.size()); ++i) {
        auto &pk = v.route[i].pickups;
        pk.erase(std::remove(pk.begin(), pk.end(), p), pk.end());
        auto &dr = v.route[i].dropoffs;
        dr.erase(std::remove(dr.begin(), dr.end(), p), dr.end());
    }
    for (int i = static_cast<int>(v.route.size()) - 2; i >= 1; --i) {
        if (v.route[i].pickups.empty() && v.route[i].dropoffs.empty()) {
            v.route.erase(v.route.begin() + i);
        }
    }
    evaluate_route(prob, v, hard_ld, scratch);
}

int compute_dep_home(const Request &req, int pick_dep, int o_idx) {
    int walk = (o_idx >= 0 && o_idx < static_cast<int>(req.walk_origin.size())) ? req.walk_origin[o_idx] : 0;
    return pick_dep - walk;
}

// Find the single lowest-delta feasible insertion for request p into vehicle v.
void find_insertions_vehicle(const Problem &prob, const Vehicle &v, int p, bool hard_ld,
                             EvalScratch &scratch, Vehicle &work,
                             std::vector<InsertionCand> &cands) {
    const Request &req = prob.requests[p];
    if (!req.servable || v.capacity < 1) return;

    const int S = static_cast<int>(v.route.size());
    const long long old_urt = v.ride_time;

    // Quick sound lower-bound check: can any leg/stop accept p before max_pickup_late?
    bool any_pos = false;
    for (int i = 0; i <= S - 2; ++i) {
        if (v.route[i].free_capacity >= 1) {
            if (i == 0) {
                for (int s_o : req.stops_origin) {
                    if (prob.tt1(v.route[0].station, s_o) <= req.max_pickup_late) {
                        any_pos = true;
                        break;
                    }
                }
            } else if (v.route[i].arrival <= req.max_pickup_late) {
                any_pos = true;
            }
        }
        if (any_pos) break;
    }
    if (!any_pos) return;

    InsertionCand best_local;
    bool found_local = false;

    auto record = [&](long long new_urt, int o_idx, int pick_stop_idx) {
        long long delta = new_urt - old_urt;
        if (!found_local || delta < best_local.delta_urt) {
            int dep_home = compute_dep_home(req, work.route[pick_stop_idx].departure, o_idx);
            int dtt_depot = prob.tt1(v.route[0].station, req.stops_origin[o_idx]);
            best_local = InsertionCand{v.id, delta, new_urt, dep_home, dtt_depot, work};
            found_local = true;
        }
    };

    // Fast idle vehicle specialization: S == 2 -> always 4 stops [depot, origin, dest, depot]
    if (S == 2) {
        for (size_t oi = 0; oi < req.stops_origin.size(); ++oi) {
            int s_o = req.stops_origin[oi];
            int plate = req.pickup_late[oi];
            if (req.earliest_departure > plate) continue;
            int min_arr_o = prob.tt1(v.route[0].station, s_o);
            if (min_arr_o > plate) continue;
            int pick_dep = std::max(min_arr_o, req.earliest_departure);

            for (int s_d : req.stops_destination) {
                int arr_d = pick_dep + prob.tt1(s_o, s_d);
                if (arr_d > req.latest_arrival) continue;

                work = v;
                work.route.resize(4);
                work.route[0] = v.route[0];
                work.route[1] = Stop{s_o, {p}, {}, 0, 0, kHorizon, 0, 0};
                work.route[2] = Stop{s_d, {}, {p}, 0, 0, kHorizon, 0, 0};
                work.route[3] = v.route[1];
                long long new_urt = 0;
                if (evaluate_route(prob, work, hard_ld, scratch, &new_urt)) {
                    record(new_urt, static_cast<int>(oi), 1);
                }
            }
        }
        if (found_local) cands.push_back(std::move(best_local));
        return;
    }

    // Active vehicle: try merging or inserting pickup, then merging or inserting dropoff strictly after
    for (size_t oi = 0; oi < req.stops_origin.size(); ++oi) {
        int s_o = req.stops_origin[oi];
        int plate = req.pickup_late[oi];
        if (req.earliest_departure > plate) continue;

        for (int pick_mode = 0; pick_mode < 2; ++pick_mode) {
            const bool pick_merged = (pick_mode == 0);
            int p_lo = 1;
            int p_hi = pick_merged ? (S - 2) : (S - 1);
            for (int pick_pos = p_lo; pick_pos <= p_hi; ++pick_pos) {
                int min_pick_dep = 0;
                if (pick_merged) {
                    if (v.route[pick_pos].station != s_o) continue;
                    if (v.route[pick_pos].free_capacity < 1) continue;
                    if (v.route[pick_pos].arrival > plate) continue;
                    min_pick_dep = std::max(v.route[pick_pos].departure, req.earliest_departure);
                    if (min_pick_dep > plate) continue;
                    if (pick_pos + 1 <= S - 2) {
                        int push = min_pick_dep - v.route[pick_pos].departure;
                        if (push > v.route[pick_pos + 1].slack + v.route[pick_pos + 1].future_wait) continue;
                    }
                } else {
                    if (v.route[pick_pos - 1].free_capacity < 1) continue;
                    int min_arr = (pick_pos == 1)
                                      ? prob.tt1(v.route[0].station, s_o)
                                      : (v.route[pick_pos - 1].departure + prob.tt1(v.route[pick_pos - 1].station, s_o));
                    if (min_arr > plate) continue;
                    min_pick_dep = std::max(min_arr, req.earliest_departure);
                }

                // 1) Merge dropoff into an existing stop j > pick_pos (or j >= pick_pos if !pick_merged)
                // Check capacity along legs from pickup onward; stop as soon as a full leg is hit.
                int first_drop_j = pick_merged ? (pick_pos + 1) : pick_pos;
                if (!pick_merged && pick_pos <= S - 2) {
                    int arr_next = min_pick_dep + prob.tt1(s_o, v.route[pick_pos].station);
                    int push = arr_next - v.route[pick_pos].arrival;
                    if (push > v.route[pick_pos].slack + v.route[pick_pos].future_wait) {
                        first_drop_j = S;  // skip merge loop; dropoff cannot precede pick_pos
                    }
                }
                for (int j = first_drop_j; j <= S - 2; ++j) {
                    if (j > first_drop_j && v.route[j - 1].free_capacity < 1) break;
                    bool match_d = false;
                    for (int s_d : req.stops_destination) {
                        if (v.route[j].station == s_d) {
                            match_d = true;
                            break;
                        }
                    }
                    if (!match_d) continue;
                    int s_d = v.route[j].station;
                    if (min_pick_dep + prob.tt1(s_o, s_d) > req.latest_arrival) continue;

                    work = v;
                    int actual_pick_idx = pick_pos;
                    if (pick_merged) {
                        work.route[pick_pos].pickups.push_back(p);
                        work.route[j].dropoffs.push_back(p);
                    } else {
                        work.route[j].dropoffs.push_back(p);  // j >= pick_pos, will shift to j + 1 after insert
                        work.route.insert(work.route.begin() + pick_pos,
                                          Stop{s_o, {p}, {}, 0, 0, kHorizon, 0, 0});
                    }
                    long long new_urt = 0;
                    if (evaluate_route(prob, work, hard_ld, scratch, &new_urt)) {
                        record(new_urt, static_cast<int>(oi), actual_pick_idx);
                    }
                }

                // 2) Insert dropoff as a new stop at pos_d (in original route coordinates)
                // pos_d == pick_pos (when !pick_merged) means right after the newly inserted pickup stop.
                int first_ins_d = pick_merged ? (pick_pos + 1) : pick_pos;
                for (int pos_d = first_ins_d; pos_d <= S - 1; ++pos_d) {
                    if (pos_d > first_ins_d && v.route[pos_d - 1].free_capacity < 1) break;
                    if (!pick_merged && pos_d > pick_pos && pick_pos <= S - 2) {
                        int arr_next = min_pick_dep + prob.tt1(s_o, v.route[pick_pos].station);
                        int push = arr_next - v.route[pick_pos].arrival;
                        if (push > v.route[pick_pos].slack + v.route[pick_pos].future_wait) break;
                    }
                    int min_prev_dep = (pos_d == first_ins_d)
                                           ? min_pick_dep
                                           : v.route[pos_d - 1].departure;
                    int prev_st = (pos_d == first_ins_d && !pick_merged) ? s_o : v.route[pos_d - 1].station;

                    for (int s_d : req.stops_destination) {
                        int min_arr_d = min_prev_dep + prob.tt1(prev_st, s_d);
                        if (min_arr_d > req.latest_arrival) continue;
                        if (min_pick_dep + prob.tt1(s_o, s_d) > req.latest_arrival) continue;
                        if (pos_d <= S - 2) {
                            int arr_after = min_arr_d + prob.tt1(s_d, v.route[pos_d].station);
                            int push = arr_after - v.route[pos_d].arrival;
                            if (push > v.route[pos_d].slack + v.route[pos_d].future_wait) continue;
                        }

                        work = v;
                        if (pick_merged) {
                            work.route.insert(work.route.begin() + pos_d,
                                              Stop{s_d, {}, {p}, 0, 0, kHorizon, 0, 0});
                        } else {
                            // Insert pickup at pick_pos, then dropoff at pos_d + 1
                            work.route.insert(work.route.begin() + pick_pos,
                                              Stop{s_o, {p}, {}, 0, 0, kHorizon, 0, 0});
                            work.route.insert(work.route.begin() + (pos_d + 1),
                                              Stop{s_d, {}, {p}, 0, 0, kHorizon, 0, 0});
                        }
                        long long new_urt = 0;
                        if (evaluate_route(prob, work, hard_ld, scratch, &new_urt)) {
                            record(new_urt, static_cast<int>(oi), pick_pos);
                        }
                    }
                }
            }
        }
    }

    if (found_local) cands.push_back(std::move(best_local));
}

void refresh_vehicle_passenger_urt(const Vehicle &v, Solution &sol, EvalScratch &scratch) {
    scratch.ensure(static_cast<int>(sol.user_ride_time.size()));
    for (int i = 1; i + 1 < static_cast<int>(v.route.size()); ++i) {
        for (int q : v.route[i].dropoffs) {
            sol.user_ride_time[q] = v.route[i].arrival - scratch.pick_dep[q];
        }
        for (int q : v.route[i].pickups) {
            scratch.pick_dep[q] = v.route[i].departure;
        }
    }
}

void assign_vehicle_update(Solution &sol, int p, const InsertionCand &cand, const Problem &prob,
                           EvalScratch &scratch) {
    sol.total_ride_time -= sol.vehicles[cand.vehicle_id].ride_time;
    sol.vehicles[cand.vehicle_id] = cand.vehicle;
    sol.total_ride_time += sol.vehicles[cand.vehicle_id].ride_time;

    if (sol.vehicle_assigned[p] == -1) {
        sol.served_count++;
        sol.third_party_cost -= 4LL * prob.requests[p].direct_travel_time;
    }
    sol.vehicle_assigned[p] = cand.vehicle_id;
    sol.dep_from_home[p] = cand.dep_home;
    refresh_vehicle_passenger_urt(sol.vehicles[cand.vehicle_id], sol, scratch);
}

Solution build_initial_solution(const Problem &prob, const std::vector<Vehicle> &base_vehicles,
                                const Config &cfg, std::mt19937 &rng) {
    const int R = prob.num_requests();
    const int V = static_cast<int>(base_vehicles.size());

    Solution sol;
    sol.vehicles = base_vehicles;
    sol.vehicle_assigned.assign(R, -1);
    sol.user_ride_time.assign(R, 0);
    sol.dep_from_home.assign(R, 0);
    for (int p = 0; p < R; ++p) {
        sol.third_party_cost += 4LL * prob.requests[p].direct_travel_time;
    }

    EvalScratch scratch(R);
    Vehicle work;
    for (int v = 0; v < V; ++v) {
        evaluate_route(prob, sol.vehicles[v], cfg.hard_latest_departure, scratch);
    }

    std::vector<int> order(R);
    for (int p = 0; p < R; ++p) order[p] = p;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        if (prob.requests[a].earliest_departure != prob.requests[b].earliest_departure) {
            return prob.requests[a].earliest_departure < prob.requests[b].earliest_departure;
        }
        return a < b;
    });

    std::vector<InsertionCand> cands;
    std::vector<int> active_vehicles;
    std::vector<bool> is_active(V, false);

    auto try_insert_passenger = [&](int p) -> bool {
        if (!prob.requests[p].servable) return false;
        cands.clear();

        // 1. Try one empty vehicle per distinct (depot, capacity) class
        std::vector<std::pair<int, int>> seen_classes;
        for (int v = 0; v < V; ++v) {
            if (is_active[v]) continue;
            std::pair<int, int> cls{sol.vehicles[v].depot, sol.vehicles[v].capacity};
            if (std::find(seen_classes.begin(), seen_classes.end(), cls) != seen_classes.end()) continue;
            seen_classes.push_back(cls);
            find_insertions_vehicle(prob, sol.vehicles[v], p, cfg.hard_latest_departure,
                                    scratch, work, cands);
        }
        if (!cands.empty()) {
            auto best_it = std::min_element(cands.begin(), cands.end(),
                                            [](const InsertionCand &a, const InsertionCand &b) {
                                                if (a.delta_urt != b.delta_urt) return a.delta_urt < b.delta_urt;
                                                if (a.depot_tt != b.depot_tt) return a.depot_tt < b.depot_tt;
                                                return a.vehicle_id < b.vehicle_id;
                                            });
            int vid = best_it->vehicle_id;
            assign_vehicle_update(sol, p, *best_it, prob, scratch);
            is_active[vid] = true;
            active_vehicles.push_back(vid);
            return true;
        }

        // 2. Otherwise search active vehicles and randomize over top 3 candidates
        for (int vid : active_vehicles) {
            find_insertions_vehicle(prob, sol.vehicles[vid], p, cfg.hard_latest_departure,
                                    scratch, work, cands);
        }
        if (cands.empty()) return false;

        std::sort(cands.begin(), cands.end(), [](const InsertionCand &a, const InsertionCand &b) {
            if (a.delta_urt != b.delta_urt) return a.delta_urt < b.delta_urt;
            return a.vehicle_id < b.vehicle_id;
        });
        int top_k = std::min(3, static_cast<int>(cands.size()));
        int pick = (top_k == 1) ? 0 : static_cast<int>(rng() % top_k);
        assign_vehicle_update(sol, p, cands[pick], prob, scratch);
        return true;
    };

    std::vector<int> pending = order;
    for (int pass = 0; pass <= cfg.max_retries && !pending.empty(); ++pass) {
        std::vector<int> next_pending;
        int inserted_this_pass = 0;
        for (int p : pending) {
            if (try_insert_passenger(p)) {
                ++inserted_this_pass;
            } else if (prob.requests[p].servable) {
                next_pending.push_back(p);
            }
        }
        if (inserted_this_pass == 0) break;
        pending = std::move(next_pending);
    }

    return sol;
}

struct IndexSet {
    std::vector<int> items;
    std::vector<int> pos;
    explicit IndexSet(int n = 0) : pos(n, -1) {}
    void add(int x) {
        if (pos[x] >= 0) return;
        pos[x] = static_cast<int>(items.size());
        items.push_back(x);
    }
    void remove(int x) {
        int idx = pos[x];
        if (idx < 0) return;
        int back = items.back();
        items[idx] = back;
        pos[back] = idx;
        items.pop_back();
        pos[x] = -1;
    }
    bool contains(int x) const { return pos[x] >= 0; }
    bool empty() const { return items.empty(); }
    size_t size() const { return items.size(); }
    int operator[](size_t i) const { return items[i]; }
};

struct SAStats {
    long long accepted_improving = 0;
    long long accepted_worsening = 0;
    long long rejected = 0;
};

Solution run_sa_chain(const Problem &prob, const Solution &initial, const Config &cfg,
                      unsigned long long chain_seed, SAStats &stats) {
    Solution cur = initial;
    Solution best = initial;
    const int R = prob.num_requests();
    const int V = static_cast<int>(cur.vehicles.size());
    if (R == 0 || V == 0 || cfg.max_static_iterations == 0) return best;

    std::mt19937 rng(chain_seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    EvalScratch scratch(R);
    Vehicle work;
    std::vector<InsertionCand> cands;

    IndexSet served(R), unserved(R), active(V), idle(V);
    for (int p = 0; p < R; ++p) {
        if (cur.vehicle_assigned[p] >= 0) served.add(p);
        else if (prob.requests[p].servable) unserved.add(p);
    }
    std::vector<std::pair<int, int>> all_classes;
    for (int v = 0; v < V; ++v) {
        if (cur.vehicles[v].route.size() > 2) active.add(v);
        else idle.add(v);
        std::pair<int, int> cls{cur.vehicles[v].depot, cur.vehicles[v].capacity};
        if (std::find(all_classes.begin(), all_classes.end(), cls) == all_classes.end()) {
            all_classes.push_back(cls);
        }
    }
    const size_t num_veh_classes = all_classes.size();

    auto accept_delta = [&](long long delta, double temp) -> bool {
        if (delta < 0) {
            stats.accepted_improving++;
            return true;
        }
        if (delta == 0) {
            return true;
        }
        double prob_acc = std::exp(-static_cast<double>(delta) / std::max(1e-9, temp));
        if (u01(rng) < prob_acc) {
            stats.accepted_worsening++;
            return true;
        }
        stats.rejected++;
        return false;
    };

    std::vector<std::pair<int, int>> seen_empty;
    auto skip_dup_empty = [&](const Vehicle &veh) {
        if (veh.route.size() != 2) return false;
        std::pair<int, int> cls{veh.depot, veh.capacity};
        if (std::find(seen_empty.begin(), seen_empty.end(), cls) != seen_empty.end()) return true;
        seen_empty.push_back(cls);
        return false;
    };

    std::vector<int> targets;
    auto sample_active = [&](int exclude_v) {
        targets.clear();
        if (active.size() <= kMaxSaTargetVehicles) {
            for (int v : active.items) {
                if (v != exclude_v) targets.push_back(v);
            }
            return;
        }
        for (size_t t = 0; t < kMaxSaTargetVehicles * 2 && targets.size() < kMaxSaTargetVehicles; ++t) {
            int v = active[rng() % active.size()];
            if (v != exclude_v && std::find(targets.begin(), targets.end(), v) == targets.end()) {
                targets.push_back(v);
            }
        }
    };

    double temp = cfg.init_temperature;
    int cur_maxnrep = std::max(1, cfg.maxnrep);
    int nrep = 0;

    for (int it = 0; it < cfg.max_static_iterations; ++it) {
        double move_draw = u01(rng);
        bool accepted_any = false;

        if (!unserved.empty() && move_draw < 0.15) {
            int p = unserved[rng() % unserved.size()];
            cands.clear();
            seen_empty.clear();
            for (size_t idx = 0; idx < idle.size() && seen_empty.size() < num_veh_classes; ++idx) {
                int v = idle[idx];
                if (skip_dup_empty(cur.vehicles[v])) continue;
                find_insertions_vehicle(prob, cur.vehicles[v], p, cfg.hard_latest_departure,
                                        scratch, work, cands);
            }
            sample_active(-1);
            for (int v : targets) {
                find_insertions_vehicle(prob, cur.vehicles[v], p, cfg.hard_latest_departure,
                                        scratch, work, cands);
            }
            if (!cands.empty()) {
                auto best_it = std::min_element(cands.begin(), cands.end(),
                                                [](const InsertionCand &a, const InsertionCand &b) {
                                                    return a.delta_urt < b.delta_urt;
                                                });
                long long delta = best_it->delta_urt - 4LL * prob.requests[p].direct_travel_time;
                if (accept_delta(delta, temp)) {
                    int vid = best_it->vehicle_id;
                    assign_vehicle_update(cur, p, *best_it, prob, scratch);
                    unserved.remove(p);
                    served.add(p);
                    if (idle.contains(vid)) {
                        idle.remove(vid);
                        active.add(vid);
                    }
                    accepted_any = true;
                }
            } else {
                stats.rejected++;
            }
        } else if (active.size() >= 2 && move_draw < 0.30) {
            // Empty a vehicle with <= 6 passengers onto active vehicles (no full Solution clone)
            int vid = active[rng() % active.size()];
            std::vector<int> pax;
            for (int i = 1; i + 1 < static_cast<int>(cur.vehicles[vid].route.size()); ++i) {
                for (int p : cur.vehicles[vid].route[i].pickups) pax.push_back(p);
            }
            if (!pax.empty() && pax.size() <= 6) {
                std::shuffle(pax.begin(), pax.end(), rng);
                sample_active(vid);
                std::map<int, Vehicle> modified;
                std::vector<std::pair<int, InsertionCand>> moves;
                bool all_ok = true;
                for (int p : pax) {
                    cands.clear();
                    for (int v : targets) {
                        auto it_mod = modified.find(v);
                        const Vehicle &target_v = (it_mod != modified.end()) ? it_mod->second : cur.vehicles[v];
                        find_insertions_vehicle(prob, target_v, p, cfg.hard_latest_departure,
                                                scratch, work, cands);
                    }
                    if (cands.empty()) {
                        all_ok = false;
                        break;
                    }
                    auto best_it = std::min_element(cands.begin(), cands.end(),
                                                    [](const InsertionCand &a, const InsertionCand &b) {
                                                        return a.delta_urt < b.delta_urt;
                                                    });
                    modified[best_it->vehicle_id] = best_it->vehicle;
                    moves.emplace_back(p, *best_it);
                }
                if (all_ok) {
                    long long delta = -cur.vehicles[vid].ride_time;
                    for (const auto &kv : modified) {
                        delta += kv.second.ride_time - cur.vehicles[kv.first].ride_time;
                    }
                    if (accept_delta(delta, temp)) {
                        cur.vehicles[vid].route = {cur.vehicles[vid].route.front(), cur.vehicles[vid].route.back()};
                        evaluate_route(prob, cur.vehicles[vid], cfg.hard_latest_departure, scratch);
                        active.remove(vid);
                        idle.add(vid);
                        for (auto &kv : modified) {
                            cur.vehicles[kv.first] = std::move(kv.second);
                            refresh_vehicle_passenger_urt(cur.vehicles[kv.first], cur, scratch);
                        }
                        for (const auto &mv : moves) {
                            cur.vehicle_assigned[mv.first] = mv.second.vehicle_id;
                            cur.dep_from_home[mv.first] = mv.second.dep_home;
                        }
                        cur.total_ride_time += delta;
                        accepted_any = true;
                    }
                } else {
                    stats.rejected++;
                }
            }
        } else if (!served.empty()) {
            int p = served[rng() % served.size()];
            int v1 = cur.vehicle_assigned[p];
            Vehicle v1_without = cur.vehicles[v1];
            remove_passenger(prob, v1_without, p, cfg.hard_latest_departure, scratch);
            long long v1_delta = v1_without.ride_time - cur.vehicles[v1].ride_time;

            cands.clear();
            seen_empty.clear();
            // Same-vehicle re-insertion only kept if it strictly improves v1 (no self no-ops).
            find_insertions_vehicle(prob, v1_without, p, cfg.hard_latest_departure,
                                    scratch, work, cands);
            if (!cands.empty()) {
                if (cands[0].veh_urt < cur.vehicles[v1].ride_time) {
                    cands[0].delta_urt = cands[0].veh_urt - cur.vehicles[v1].ride_time;
                } else {
                    cands.clear();
                }
            }
            for (size_t idx = 0; idx < idle.size() && seen_empty.size() < num_veh_classes; ++idx) {
                int v = idle[idx];
                if (v == v1 || skip_dup_empty(cur.vehicles[v])) continue;
                size_t prev_sz = cands.size();
                find_insertions_vehicle(prob, cur.vehicles[v], p, cfg.hard_latest_departure,
                                        scratch, work, cands);
                for (size_t k = prev_sz; k < cands.size(); ++k) cands[k].delta_urt += v1_delta;
            }
            sample_active(v1);
            for (int v : targets) {
                size_t prev_sz = cands.size();
                find_insertions_vehicle(prob, cur.vehicles[v], p, cfg.hard_latest_departure,
                                        scratch, work, cands);
                for (size_t k = prev_sz; k < cands.size(); ++k) cands[k].delta_urt += v1_delta;
            }
            if (!cands.empty()) {
                std::sort(cands.begin(), cands.end(), [](const InsertionCand &a, const InsertionCand &b) {
                    if (a.delta_urt != b.delta_urt) return a.delta_urt < b.delta_urt;
                    return a.vehicle_id < b.vehicle_id;
                });
                size_t pick = 0;
                if (cands[0].delta_urt >= 0) {
                    size_t first_pos = 0;
                    while (first_pos < cands.size() && cands[first_pos].delta_urt == 0) ++first_pos;
                    if (first_pos < cands.size()) {
                        size_t end_pos = std::min(cands.size(), first_pos + 5);
                        pick = first_pos + (rng() % (end_pos - first_pos));
                    } else {
                        pick = rng() % std::min<size_t>(cands.size(), 5);
                    }
                }
                const InsertionCand &chosen = cands[pick];
                long long delta = chosen.delta_urt;
                if (accept_delta(delta, temp)) {
                    if (chosen.vehicle_id == v1) {
                        assign_vehicle_update(cur, p, chosen, prob, scratch);
                    } else {
                        cur.total_ride_time -= cur.vehicles[v1].ride_time;
                        cur.vehicles[v1] = std::move(v1_without);
                        cur.total_ride_time += cur.vehicles[v1].ride_time;
                        refresh_vehicle_passenger_urt(cur.vehicles[v1], cur, scratch);
                        if (cur.vehicles[v1].route.size() == 2) {
                            active.remove(v1);
                            idle.add(v1);
                        }
                        assign_vehicle_update(cur, p, chosen, prob, scratch);
                        int vid = chosen.vehicle_id;
                        if (idle.contains(vid)) {
                            idle.remove(vid);
                            active.add(vid);
                        }
                    }
                    accepted_any = true;
                }
            } else {
                stats.rejected++;
            }
        }

        if (accepted_any && cur.objective() < best.objective()) {
            best = cur;
        }

        if (++nrep >= cur_maxnrep) {
            nrep = 0;
            cur_maxnrep += cfg.increase_rep;
            temp = std::max(1e-3, temp * cfg.lambda);
        }
    }

    return best;
}

void validate_solution(const Problem &prob, Solution &sol, bool hard_ld) {
    const int R = prob.num_requests();
    const int V = static_cast<int>(sol.vehicles.size());
    EvalScratch scratch(R);

    std::vector<int> pick_count(R, 0), drop_count(R, 0), owner(R, -1), pick_idx(R, -1);
    long long total_urt = 0;
    int served = 0;

    for (int v = 0; v < V; ++v) {
        long long veh_urt = 0;
        if (!evaluate_route(prob, sol.vehicles[v], hard_ld, scratch, &veh_urt)) {
            std::cerr << "FATAL: vehicle " << v << " failed route validation\n";
            std::exit(2);
        }
        const auto &route = sol.vehicles[v].route;
        for (int i = 0; i < static_cast<int>(route.size()); ++i) {
            for (int p : route[i].dropoffs) {
                if (p < 0 || p >= R || owner[p] != v || pick_idx[p] < 1 || pick_idx[p] >= i) {
                    std::cerr << "FATAL: invalid dropoff order for passenger " << p << " on vehicle " << v << "\n";
                    std::exit(2);
                }
                if (std::find(prob.requests[p].stops_destination.begin(),
                              prob.requests[p].stops_destination.end(),
                              route[i].station) == prob.requests[p].stops_destination.end()) {
                    std::cerr << "FATAL: invalid dropoff station for passenger " << p << "\n";
                    std::exit(2);
                }
                drop_count[p]++;
                int ride = route[i].arrival - route[pick_idx[p]].departure;
                sol.user_ride_time[p] = ride;
                total_urt += ride;
            }
            for (int p : route[i].pickups) {
                if (p < 0 || p >= R || pick_count[p] != 0) {
                    std::cerr << "FATAL: duplicate or invalid pickup for passenger " << p << "\n";
                    std::exit(2);
                }
                if (std::find(prob.requests[p].stops_origin.begin(),
                              prob.requests[p].stops_origin.end(),
                              route[i].station) == prob.requests[p].stops_origin.end()) {
                    std::cerr << "FATAL: invalid pickup station for passenger " << p << "\n";
                    std::exit(2);
                }
                pick_count[p]++;
                owner[p] = v;
                pick_idx[p] = i;
            }
        }
    }

    long long tp_cost = 0;
    for (int p = 0; p < R; ++p) {
        if (pick_count[p] != drop_count[p] || pick_count[p] > 1) {
            std::cerr << "FATAL: mismatched pickup/dropoff counts for passenger " << p << "\n";
            std::exit(2);
        }
        if (pick_count[p] == 1) {
            if (sol.vehicle_assigned[p] != owner[p]) {
                std::cerr << "FATAL: vehicle_assigned mismatch for passenger " << p << "\n";
                std::exit(2);
            }
            ++served;
        } else {
            if (sol.vehicle_assigned[p] != -1) {
                std::cerr << "FATAL: unserved passenger " << p << " has vehicle_assigned=" << sol.vehicle_assigned[p] << "\n";
                std::exit(2);
            }
            sol.user_ride_time[p] = 0;
            tp_cost += 4LL * prob.requests[p].direct_travel_time;
        }
    }
    sol.total_ride_time = total_urt;
    sol.third_party_cost = tp_cost;
    sol.served_count = served;
}

std::string base_name(const std::string &path) {
    size_t pos = path.find_last_of("/\\");
    return (pos == std::string::npos) ? path : path.substr(pos + 1);
}

std::string csv_escape(const std::string &s) {
    bool need_quotes = s.find_first_of(",\"\n\r") != std::string::npos;
    if (!need_quotes) return s;
    std::string out = "\"";
    for (char c : s) {
        if (c == '"') out += "\"\"";
        else out += c;
    }
    out += '"';
    return out;
}

void write_output(const Config &cfg, const Problem &prob, const Solution &sol,
                  const SAStats &stats, double elapsed_sec) {
    const int R = prob.num_requests();
    const int V = static_cast<int>(sol.vehicles.size());
    const int served = sol.served_count;
    const int third_party = R - served;
    double served_pct = (R > 0) ? (100.0 * static_cast<double>(served) / R) : 0.0;

    double total_extra_tt = 0.0;
    double sum_tt_ratio = 0.0;
    double sum_wait = 0.0;
    std::vector<int> pick_dep(R, -1), pick_st(R, -1), drop_arr(R, -1), drop_st(R, -1);
    for (const Vehicle &veh : sol.vehicles) {
        for (size_t i = 1; i + 1 < veh.route.size(); ++i) {
            const Stop &st = veh.route[i];
            for (int p : st.dropoffs) {
                int dtt = prob.tt1(pick_st[p], st.station);
                drop_arr[p] = st.arrival;
                drop_st[p] = st.station;
                total_extra_tt += static_cast<double>(sol.user_ride_time[p] - dtt);
                sum_tt_ratio += static_cast<double>(sol.user_ride_time[p]) / static_cast<double>(dtt);
                sum_wait += static_cast<double>(std::max(0, pick_dep[p] - prob.requests[p].earliest_departure));
            }
            for (int p : st.pickups) {
                pick_dep[p] = st.departure;
                pick_st[p] = st.station;
            }
        }
    }

    double kilometers_run = 0.0;
    long long deadhead_tt = 0;
    long long shared_tt = 0;
    long long total_veh_tt = 0;
    int active_vehicles = 0;
    double sum_occ = 0.0, sum_occ4 = 0.0, sum_occ8 = 0.0, sum_occ12 = 0.0;
    int cnt4 = 0, cnt8 = 0, cnt12 = 0;
    int max_cap_hits = 0, max_cap4 = 0, max_cap8 = 0, max_cap12 = 0;

    for (const Vehicle &veh : sol.vehicles) {
        const auto &route = veh.route;
        int n_stops = static_cast<int>(route.size()) - 1;
        double veh_avg_occ = 0.0;
        int veh_full_hits = 0;
        if (n_stops > 1) {
            ++active_vehicles;
            long long veh_tt = route[n_stops].arrival - route[0].departure;
            kilometers_run += static_cast<double>(veh_tt) / 180.0;
            total_veh_tt += veh_tt;
            deadhead_tt += route[1].arrival - route[0].departure;
            for (int i = 1; i < n_stops; ++i) {
                long long leg = route[i + 1].arrival - route[i].departure;
                if (route[i].free_capacity == veh.capacity) deadhead_tt += leg;
                int used = veh.capacity - route[i].free_capacity;
                if (used >= 2) shared_tt += leg;
                veh_avg_occ += static_cast<double>(used);
                if (route[i].free_capacity == 0) veh_full_hits++;
            }
            if (n_stops > 2) veh_avg_occ /= static_cast<double>(n_stops - 2);
            else veh_avg_occ = 0.0;
        }
        sum_occ += veh_avg_occ;
        max_cap_hits += veh_full_hits;
        if (veh.capacity == 4) { sum_occ4 += veh_avg_occ; ++cnt4; max_cap4 += veh_full_hits; }
        if (veh.capacity == 8) { sum_occ8 += veh_avg_occ; ++cnt8; max_cap8 += veh_full_hits; }
        if (veh.capacity == 12) { sum_occ12 += veh_avg_occ; ++cnt12; max_cap12 += veh_full_hits; }
    }

    double pass_per_km = (kilometers_run > 0.0) ? (static_cast<double>(served) / kilometers_run) : 0.0;
    double avg_extra = (served > 0) ? (total_extra_tt / served) : 0.0;
    double avg_ratio = (served > 0) ? (sum_tt_ratio / served) : 0.0;
    double avg_urt = (served > 0) ? (static_cast<double>(sol.total_ride_time) / served) : 0.0;
    double avg_veh_tt = (V > 0) ? (static_cast<double>(total_veh_tt) / V) : 0.0;
    double avg_wait = (served > 0) ? (sum_wait / served) : 0.0;
    double occ_all = (V > 0) ? (sum_occ / V) : 0.0;
    double occ4 = (cnt4 > 0) ? (sum_occ4 / cnt4) : 0.0;
    double occ8 = (cnt8 > 0) ? (sum_occ8 / cnt8) : 0.0;
    double occ12 = (cnt12 > 0) ? (sum_occ12 / cnt12) : 0.0;

    if (!cfg.output_file.empty()) {
        std::ofstream out(cfg.output_file, std::ios::app);
        if (!out) {
            std::cerr << "ERROR: cannot open output file: " << cfg.output_file << "\n";
            std::exit(1);
        }

        out << cfg.requests_file << " " << served << " " << third_party << " " << R << " "
            << pass_per_km << " " << avg_extra << " " << avg_ratio << " "
            << deadhead_tt << " " << shared_tt << " "
            << sol.total_ride_time << " " << sol.total_ride_time << " avgurt: "
            << avg_urt << " " << avg_veh_tt << " " << cfg.seed << " " << V << " "
            << occ_all << " " << occ4 << " " << occ8 << " " << occ12 << " "
            << max_cap_hits << " " << max_cap4 << " " << max_cap8 << " " << max_cap12 << " "
            << avg_wait << " " << 0.0 << " " << elapsed_sec << " "
            << static_cast<long long>(elapsed_sec) << "\n";

        out << "\n=== VEHICLE ROUTES ===\n";
        for (int v = 0; v < V; ++v) {
            const auto &route = sol.vehicles[v].route;
            if (route.size() <= 2) continue;
            out << "\nVehicle " << v << " (capacity: " << sol.vehicles[v].capacity << "):\n";
            for (size_t i = 0; i < route.size(); ++i) {
                const Stop &st = route[i];
                std::vector<int> pax;
                pax.reserve(st.dropoffs.size() + st.pickups.size());
                pax.insert(pax.end(), st.dropoffs.begin(), st.dropoffs.end());
                pax.insert(pax.end(), st.pickups.begin(), st.pickups.end());
                out << "  Stop " << i << ": Station " << st.station
                    << " | Passengers: " << pax.size() << " [";
                for (size_t j = 0; j < pax.size(); ++j) {
                    if (j > 0) out << ",";
                    out << pax[j];
                }
                out << "] | Arrival: " << st.arrival
                    << " | Departure: " << st.departure
                    << " | Slack: " << st.slack
                    << " | Free capacity: " << st.free_capacity << "\n";
            }
        }

        out << "\n=== PASSENGER ASSIGNMENTS ===\n";
        for (int p = 0; p < R; ++p) {
            if (sol.vehicle_assigned[p] >= 0) {
                out << "Passenger " << p << ": Vehicle " << sol.vehicle_assigned[p]
                    << " | Ride time: " << sol.user_ride_time[p]
                    << " | Departure from home: " << sol.dep_from_home[p] << "\n";
            } else {
                out << "Passenger " << p << ": UNSERVED (3rd party)\n";
            }
        }
        out.close();
    }

    if (!cfg.kpi_file.empty()) {
        std::ofstream kout(cfg.kpi_file);
        if (!kout) {
            std::cerr << "ERROR: cannot open KPI file: " << cfg.kpi_file << "\n";
            std::exit(1);
        }
        kout << "instance,mode,seed,threads,requests,served,unserved,served_pct,"
             << "vehicles_total,vehicles_used,total_ride_time,third_party_cost,objective,"
             << "avg_ride_time,avg_extra_time,avg_detour_ratio,avg_wait_time,pass_per_km,"
             << "deadhead_time,shared_time,total_veh_time,avg_occupancy,"
             << "sa_acc_imp,sa_acc_worse,sa_rej,runtime_sec\n";
        kout << std::fixed << std::setprecision(3)
             << csv_escape(base_name(cfg.requests_file)) << ","
             << (cfg.greedy_only ? "GR" : "SA") << ","
             << cfg.seed << "," << cfg.threads << ","
             << R << "," << served << "," << third_party << "," << served_pct << ","
             << V << "," << active_vehicles << ","
             << sol.total_ride_time << "," << sol.third_party_cost << "," << sol.objective() << ","
             << avg_urt << "," << avg_extra << "," << avg_ratio << "," << avg_wait << ","
             << pass_per_km << "," << deadhead_tt << "," << shared_tt << "," << total_veh_tt << ","
             << occ_all << ","
             << stats.accepted_improving << "," << stats.accepted_worsening << "," << stats.rejected << ","
             << elapsed_sec << "\n";
    }

    if (!cfg.passenger_file.empty()) {
        std::ofstream pout(cfg.passenger_file);
        if (!pout) {
            std::cerr << "ERROR: cannot open passenger file: " << cfg.passenger_file << "\n";
            std::exit(1);
        }
        pout << "passenger_id,served,vehicle,pickup_station,dropoff_station,"
             << "pickup_time,dropoff_time,ride_time,wait_time,dep_from_home\n";
        for (int p = 0; p < R; ++p) {
            if (sol.vehicle_assigned[p] >= 0) {
                int wait = std::max(0, pick_dep[p] - prob.requests[p].earliest_departure);
                pout << prob.requests[p].id << ",1," << sol.vehicle_assigned[p] << ","
                     << pick_st[p] << "," << drop_st[p] << ","
                     << pick_dep[p] << "," << drop_arr[p] << ","
                     << sol.user_ride_time[p] << "," << wait << "," << sol.dep_from_home[p] << "\n";
            } else {
                pout << prob.requests[p].id << ",0,-1,-1,-1,-1,-1,0,-1,-1\n";
            }
        }
    }
}

}  // namespace

int main(int argc, char **argv) {
    Config cfg;
    if (!parse_args(argc, argv, cfg)) return 1;

    auto t_start = std::chrono::high_resolution_clock::now();
    std::mt19937 rng(static_cast<unsigned int>(cfg.seed));

    Problem prob;
    prob.travel_time = read_travel_time(cfg.travel_time_file);
    for (int d : cfg.depots) {
        if (d < 0 || d >= prob.num_stations()) {
            std::cerr << "ERROR: depot station " << d << " out of range [0, "
                      << (prob.num_stations() - 1) << "]\n";
            return 1;
        }
    }
    read_requests(cfg.requests_file, cfg, prob, rng);

    std::vector<int> fleet = cfg.fleet;
    if (fleet.empty()) {
        for (int t = 0; t < cfg.type_vehicles; ++t) {
            double pct = (t < 3 && cfg.fleet_pct[t] >= 0.0) ? cfg.fleet_pct[t] : 0.0;
            fleet.push_back(static_cast<int>(std::ceil((pct / 100.0) * prob.num_requests())));
        }
    }

    std::vector<Vehicle> vehicles;
    int next_depot = 0;
    for (int t = 0; t < cfg.type_vehicles; ++t) {
        for (int c = 0; c < fleet[t]; ++c) {
            int vid = static_cast<int>(vehicles.size());
            int dep = cfg.depots[next_depot];
            next_depot = (next_depot + 1) % cfg.number_depots;
            Vehicle veh;
            veh.id = vid;
            veh.depot = dep;
            veh.capacity = cfg.capacities[t];
            veh.route = {
                Stop{dep, {}, {}, 0, 0, kHorizon, 0, veh.capacity},
                Stop{dep, {}, {}, kHorizon, kHorizon, kHorizon, 0, veh.capacity},
            };
            vehicles.push_back(std::move(veh));
        }
    }

    Solution best = build_initial_solution(prob, vehicles, cfg, rng);

    SAStats total_stats;
    if (!cfg.greedy_only && prob.num_requests() > 0 && !vehicles.empty() && cfg.max_static_iterations > 0) {
        int n_chains = cfg.threads;
        std::vector<Solution> chain_best(n_chains);
        std::vector<SAStats> chain_stats(n_chains);

#ifdef _OPENMP
#pragma omp parallel for num_threads(n_chains) schedule(static)
#endif
        for (int tid = 0; tid < n_chains; ++tid) {
            unsigned long long chain_seed = static_cast<unsigned long long>(cfg.seed) +
                                            static_cast<unsigned long long>(tid) * 1000003ULL;
            chain_best[tid] = run_sa_chain(prob, best, cfg, chain_seed, chain_stats[tid]);
        }

        for (int tid = 0; tid < n_chains; ++tid) {
            total_stats.accepted_improving += chain_stats[tid].accepted_improving;
            total_stats.accepted_worsening += chain_stats[tid].accepted_worsening;
            total_stats.rejected += chain_stats[tid].rejected;
            if (chain_best[tid].objective() < best.objective()) {
                best = std::move(chain_best[tid]);
            }
        }
    }

    validate_solution(prob, best, cfg.hard_latest_departure);

    auto t_end = std::chrono::high_resolution_clock::now();
    double elapsed = std::chrono::duration<double>(t_end - t_start).count();

    write_output(cfg, prob, best, total_stats, elapsed);

    std::cout << "served=" << best.served_count << "/" << prob.num_requests()
              << " ride_time=" << best.total_ride_time
              << " objective=" << best.objective()
              << " sa_acc_imp=" << total_stats.accepted_improving
              << " sa_acc_worse=" << total_stats.accepted_worsening
              << " sa_rej=" << total_stats.rejected
              << " time=" << elapsed << "s\n";
    return 0;
}
