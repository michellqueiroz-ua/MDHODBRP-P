// MDHODBRP_model_v2.cpp - exact MIP (Gurobi) for the static MDHODBRP, for small instances.
//
// Same problem and objective as odbrp-parallel.cpp (SA / --greedy_only):
//   - every request is either served or handed to a third party at cost 4 * direct_travel_time
//   - a served request uses one stop of stops_orgn and one of stops_dest, both on one vehicle
//   - pickup (departure from the stop) >= earliest_departure (and <= latest_departure only with
//     --hard_latest_departure)
//   - drop-off (arrival at the stop) <= latest_arrival
//   - load <= capacity of the vehicle; vehicles start at their depot and may stay unused
//   - minimise  sum of ride times (drop-off - pickup) + sum of third-party costs
//
// Formulation: x[k][i][j] only for arcs a feasible route can use; time T, load Q and
// ride time per node / request (one vehicle visits a node at most once). Every arc
// takes at least 1 s, so routes cannot loop between nodes at the same station.
//
// Build:  g++ -std=c++11 -O2 -I$GUROBI_HOME/include MDHODBRP_model_v2.cpp -o model_v2 \
//             -L$GUROBI_HOME/lib -lgurobi_c++ -lgurobi<version>
// Run:    ./model_v2 --filename_requests 3 instance.csv --filename_travel_time travel_time.csv \
//             --output_file results.txt --number_depots 1 --depot 423 --type_vehicles 2 \
//             --capacity_vehicles 4 8 --fleet 2 1 --max_requests 10 --time_limit 3600 --threads 4
// The fleet is given either as --fleet <count per type> or, as in odbrp-parallel.cpp,
// --number_vehicles<k> <percent of the requests> (rounded up). Unknown arguments
// (the SA settings of the solver's job lines) are ignored.
//
// Parts of a solution (used by matheuristic.py):
//   --request_subset 3,7,12      only these requests (0-based row numbers in the file)
//   --vehicles 4:423,8:423       these vehicles (capacity:depot), instead of the fleet options
//   --start_file routes.txt      starting solution: lines "ROUTE <k> P:<row>:<station> D:<row>:<station> ..."
//                                (k = position in --vehicles) and "THIRDPARTY <row>"
//   --same_station_gap g         minimum seconds between two nodes at the same station (default 1; 0 only with --fix_start)
//   --fix_start                  keep the starting routes and only compute their best times (evaluation)
//   --solution_file out.txt      write the solution in the start-file format, plus "VEHCOST <k> <ride time>"
//   --hard_latest_departure      also bound the pickup time by latest_departure (default off: the SA lets a vehicle
//                                arrive after it; only latest_arrival is hard, author decision 2026-11-11)
//   --third_party_factor f       cost of an unserved request = f * direct time + penalty (default f = 4, penalty 0)
//   --unserved_penalty M         seconds added per unserved request; with f = 0 and M large (1e6) the model serves as
//                                many requests as possible first and minimises the ride time second
//   --latest_arrival_shift s     add s seconds to every latest_arrival (default 0; the SA adds 3600, so
//                                use 3600 to price routes the SA built)
// Requests are always printed with their row number in the file.

#include "gurobi_c++.h"
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>
using namespace std;

struct Request {
	int id, row, ed, ld, la, dtt;  // row: 0-based position in the file
	vector<int> stops_o, stops_d;
	vector<double> walk_o, walk_d;  // metres, only used to pick --max_stops stops
};

enum Kind { PICKUP, DROPOFF, START, END };

struct Node {
	Kind kind;
	int station, request, vehicle;
	int q;            // +1 pickup, -1 drop-off, 0 depot
	int early, late;  // time window of T
};

struct Arc {
	int i, j;
};

static vector<vector<int>> travel_time;  // [from][to], seconds
static vector<Request> requests;

static int same_gap = 1;  // seconds between two nodes at the SAME station (--same_station_gap; 0 only with --fix_start)
static int tt1(int a, int b) { return a == b ? same_gap : max(1, travel_time[a][b]); }

static vector<string> split_csv(const string &line) {
	vector<string> cells;
	string cell;
	bool quoted = false;
	for (char c : line) {
		if (c == '"')
			quoted = !quoted;
		else if (c == ',' && !quoted) {
			cells.push_back(cell);
			cell.clear();
		} else if (c != '\r')
			cell += c;
	}
	cells.push_back(cell);
	return cells;
}

static vector<double> parse_list(string s) {
	for (char &c : s)
		if (c == '[' || c == ']' || c == ',')
			c = ' ';
	vector<double> values;
	stringstream str(s);
	double v;
	while (str >> v)
		values.push_back(v);
	return values;
}

static void read_travel_time(const string &path) {
	ifstream file(path);
	if (!file) {
		cerr << "cannot open " << path << endl;
		exit(1);
	}
	string line;
	getline(file, line);  // header: ,0,1,2,...
	while (getline(file, line)) {
		vector<string> cells = split_csv(line);
		vector<int> row;
		for (size_t c = 1; c < cells.size(); c++)  // cell 0 is the row label
			row.push_back((int)atof(cells[c].c_str()));
		travel_time.push_back(row);
	}
	for (auto &row : travel_time)
		if (row.size() != travel_time.size()) {
			cerr << "travel time matrix is not square" << endl;
			exit(1);
		}
}

static void read_requests(const string &path, int max_requests) {
	ifstream file(path);
	if (!file) {
		cerr << "cannot open " << path << endl;
		exit(1);
	}
	string line;
	getline(file, line);
	vector<string> header = split_csv(line);
	map<string, int> col;
	for (size_t c = 0; c < header.size(); c++)
		col[header[c]] = c;
	for (const char *name : {"earliest_departure", "latest_departure", "latest_arrival", "direct_travel_time",
	                         "stops_orgn", "stops_dest"})
		if (!col.count(name)) {
			cerr << path << ": no column " << name << endl;
			exit(1);
		}
	bool walking = col.count("stops_orgn_walking_distance") && col.count("stops_dest_walking_distance");
	int row = 0;
	while (getline(file, line) && (max_requests <= 0 || (int)requests.size() < max_requests)) {
		if (line.empty() || line == "\r") continue;
		vector<string> cells = split_csv(line);
		Request r;
		r.id = atoi(cells[0].c_str());
		r.row = row++;
		r.ed = (int)atof(cells[col["earliest_departure"]].c_str());
		r.ld = (int)atof(cells[col["latest_departure"]].c_str());
		r.la = (int)atof(cells[col["latest_arrival"]].c_str());
		r.dtt = (int)atof(cells[col["direct_travel_time"]].c_str());
		for (double s : parse_list(cells[col["stops_orgn"]])) r.stops_o.push_back((int)s);
		for (double s : parse_list(cells[col["stops_dest"]])) r.stops_d.push_back((int)s);
		r.walk_o = walking ? parse_list(cells[col["stops_orgn_walking_distance"]]) : vector<double>(r.stops_o.size(), 0);
		r.walk_d = walking ? parse_list(cells[col["stops_dest_walking_distance"]]) : vector<double>(r.stops_d.size(), 0);
		for (int s : r.stops_o) if (s < 0 || s >= (int)travel_time.size()) { cerr << "request " << r.id << ": station " << s << " not in the travel time matrix" << endl; exit(1); }
		for (int s : r.stops_d) if (s < 0 || s >= (int)travel_time.size()) { cerr << "request " << r.id << ": station " << s << " not in the travel time matrix" << endl; exit(1); }
		requests.push_back(r);
	}
}

// Indices of the stops to keep: all, or the max_stops with the shortest walk.
static vector<int> kept_stops(const vector<double> &walk, int n, int max_stops) {
	vector<int> idx(n);
	iota(idx.begin(), idx.end(), 0);
	if (max_stops > 0 && max_stops < n) {
		stable_sort(idx.begin(), idx.end(), [&](int a, int b) { return walk[a] < walk[b]; });
		idx.resize(max_stops);
		sort(idx.begin(), idx.end());
	}
	return idx;
}

static vector<int> parse_ints(string s) {
	for (char &c : s)
		if (c == ',' || c == ':') c = ' ';
	vector<int> values;
	stringstream str(s);
	int v;
	while (str >> v) values.push_back(v);
	return values;
}

struct StartStop {
	Kind kind;
	int row, station;
};

int main(int argc, char **argv) {
	string requests_file, travel_time_file, output_file = "results_v2.txt", lp_file, start_file, solution_file;
	vector<int> request_subset, vehicle_spec;  // vehicle_spec: capacity, depot, capacity, depot, ...
	bool fix_start = false;
	bool hard_ld = false;  // latest_departure as a hard bound on the pickup time (off: only latest_arrival is hard)
	double third_factor = 4.0, unserved_penalty = 0;  // z cost = factor * direct time + penalty
	int la_shift = 0;  // seconds added to every latest_arrival; odbrp-parallel.cpp adds 3600 ("ensure feasibility")
	int number_depots = 1, type_vehicles = 1, max_requests = 0, max_stops = 0, threads = 0;
	double time_limit = 3600, mip_gap = 1e-4;
	bool third_party = true;
	vector<int> depots, capacities, fleet;
	vector<double> fleet_percent(3, -1);

	for (int i = 1; i < argc; i++) {
		string a = argv[i];
		auto next = [&]() -> string {
			if (i + 1 >= argc) { cerr << a << " needs a value" << endl; exit(1); }
			return argv[++i];
		};
		if (a == "--filename_requests") {
			requests_file = next();
			// odbrp-parallel.cpp form: --filename_requests <type> <file>
			if (i + 1 < argc && strspn(requests_file.c_str(), "0123456789") == requests_file.size() && argv[i + 1][0] != '-')
				requests_file = next();
		} else if (a == "--filename_travel_time") travel_time_file = next();
		else if (a == "--output_file") output_file = next();
		else if (a == "--number_depots") number_depots = stoi(next());
		else if (a == "--depot") for (int d = 0; d < number_depots; d++) depots.push_back(stoi(next()));
		else if (a == "--type_vehicles") type_vehicles = stoi(next());
		else if (a == "--capacity_vehicles") for (int t = 0; t < type_vehicles; t++) capacities.push_back(stoi(next()));
		else if (a == "--fleet") for (int t = 0; t < type_vehicles; t++) fleet.push_back(stoi(next()));
		else if (a == "--number_vehicles1") fleet_percent[0] = stof(next());
		else if (a == "--number_vehicles2") fleet_percent[1] = stof(next());
		else if (a == "--number_vehicles3") fleet_percent[2] = stof(next());
		else if (a == "--max_requests") max_requests = stoi(next());
		else if (a == "--max_stops") max_stops = stoi(next());
		else if (a == "--time_limit") time_limit = stod(next());
		else if (a == "--mip_gap") mip_gap = stod(next());
		else if (a == "--threads") threads = stoi(next());
		else if (a == "--no_third_party") third_party = false;
		else if (a == "--write_lp") lp_file = next();
		else if (a == "--request_subset") request_subset = parse_ints(next());
		else if (a == "--vehicles") vehicle_spec = parse_ints(next());
		else if (a == "--start_file") start_file = next();
		else if (a == "--solution_file") solution_file = next();
		else if (a == "--fix_start") fix_start = true;
		else if (a == "--latest_arrival_shift") la_shift = stoi(next());
		else if (a == "--hard_latest_departure") hard_ld = true;
		else if (a == "--same_station_gap") same_gap = stoi(next());
		else if (a == "--third_party_factor") third_factor = stod(next());
		else if (a == "--unserved_penalty") unserved_penalty = stod(next());
		else cout << "ignored argument: " << a << endl;
	}
	bool own_vehicles = !vehicle_spec.empty();
	if (requests_file.empty() || travel_time_file.empty() || (own_vehicles && vehicle_spec.size() % 2) ||
	    (!own_vehicles && ((int)depots.size() != number_depots || (int)capacities.size() != type_vehicles))) {
		cerr << "need --filename_requests, --filename_travel_time and either --vehicles or "
		        "--number_depots + --depot + --type_vehicles + --capacity_vehicles" << endl;
		return 1;
	}
	if (same_gap < 1 && !fix_start) {  // zero-time arcs would allow disconnected cycles in a free model
		cerr << "--same_station_gap 0 is only allowed together with --fix_start" << endl;
		return 1;
	}
	if (fix_start && start_file.empty()) {
		cerr << "--fix_start needs --start_file" << endl;
		return 1;
	}

	read_travel_time(travel_time_file);
	read_requests(requests_file, request_subset.empty() ? max_requests : 0);
	for (Request &r : requests) r.la += la_shift;
	if (!request_subset.empty()) {
		vector<Request> kept;
		for (int row : request_subset) {
			if (row < 0 || row >= (int)requests.size()) { cerr << "--request_subset: no row " << row << endl; return 1; }
			kept.push_back(requests[row]);
		}
		requests = kept;
	}
	int R = requests.size();
	map<int, int> local;  // file row -> position in requests
	for (int r = 0; r < R; r++) local[requests[r].row] = r;

	// starting solution
	vector<vector<StartStop>> start_routes;
	vector<bool> start_third(R, false);
	if (!start_file.empty()) {
		ifstream file(start_file);
		if (!file) { cerr << "cannot open " << start_file << endl; return 1; }
		string line, word;
		while (getline(file, line)) {
			stringstream str(line);
			if (!(str >> word)) continue;
			if (word == "ROUTE") {
				int k;
				str >> k;
				if (k >= (int)start_routes.size()) start_routes.resize(k + 1);
				while (str >> word) {
					vector<int> v = parse_ints(word.substr(2));
					if (v.size() != 2 || !local.count(v[0])) { cerr << "start file: bad stop " << word << endl; return 1; }
					start_routes[k].push_back({word[0] == 'P' ? PICKUP : DROPOFF, v[0], v[1]});
				}
			} else if (word == "THIRDPARTY") {
				int row;
				str >> row;
				if (!local.count(row)) { cerr << "start file: request row " << row << " not in the model" << endl; return 1; }
				start_third[local[row]] = true;
			}
		}
	}
	if (fleet.empty())  // percentages of the requests, rounded up as odbrp-parallel.cpp does
		for (int t = 0; t < type_vehicles; t++) {
			float perc = (t < 3 && fleet_percent[t] >= 0) ? (float)fleet_percent[t] / 100 : 0;
			fleet.push_back((int)ceil(perc * R));
		}

	// ---- nodes
	vector<Node> nodes;
	vector<vector<int>> O(R), D(R);
	int horizon = 0;
	for (int r = 0; r < R; r++) {
		const Request &req = requests[r];
		vector<int> ko = kept_stops(req.walk_o, req.stops_o.size(), max_stops);
		vector<int> kd = kept_stops(req.walk_d, req.stops_d.size(), max_stops);
		for (auto &route : start_routes)  // the stops of the starting solution are always kept
			for (const StartStop &st : route) {
				if (st.row != req.row) continue;
				const vector<int> &stops = st.kind == PICKUP ? req.stops_o : req.stops_d;
				vector<int> &keep = st.kind == PICKUP ? ko : kd;
				int a = find(stops.begin(), stops.end(), st.station) - stops.begin();
				if (a == (int)stops.size()) { cerr << "start file: station " << st.station << " is not a stop of row " << st.row << endl; return 1; }
				if (find(keep.begin(), keep.end(), a) == keep.end()) keep.push_back(a);
			}
		for (int a : ko) {
			int s = req.stops_o[a], late = INT_MIN;
			for (int b : kd) late = max(late, req.la - tt1(s, req.stops_d[b]));
			if (hard_ld) late = min(late, req.ld);
			if (req.ed <= late) {
				O[r].push_back(nodes.size());
				nodes.push_back({PICKUP, s, r, -1, +1, req.ed, late});
			}
		}
		for (int b : kd) {
			int s = req.stops_d[b], early = INT_MAX;
			for (int a : ko) early = min(early, req.ed + tt1(req.stops_o[a], s));
			if (early <= req.la) {
				D[r].push_back(nodes.size());
				nodes.push_back({DROPOFF, s, r, -1, -1, early, req.la});
			}
		}
		horizon = max(horizon, req.la);
		if ((O[r].empty() || D[r].empty()) && !third_party)
			cout << "warning: request " << req.id << " cannot be served in time and third party is off" << endl;
	}
	int request_nodes = nodes.size();
	vector<int> start, end, capacity, type;
	int next_depot = 0;
	if (own_vehicles) {
		type_vehicles = 0;
		capacities.clear();
		for (size_t v = 0; v < vehicle_spec.size(); v += 2) {
			int k = start.size(), depot = vehicle_spec[v + 1];
			if (depot < 0 || depot >= (int)travel_time.size()) { cerr << "--vehicles: no station " << depot << endl; return 1; }
			start.push_back(nodes.size());
			nodes.push_back({START, depot, -1, k, 0, 0, horizon});
			end.push_back(nodes.size());
			nodes.push_back({END, depot, -1, k, 0, 0, INT_MAX});
			capacity.push_back(vehicle_spec[v]);
			capacities.push_back(vehicle_spec[v]);
			type.push_back(vehicle_spec[v]);
		}
	}
	for (int t = 0; t < type_vehicles; t++)
		for (int n = 0; n < fleet[t]; n++) {
			int k = start.size(), depot = depots[next_depot];
			next_depot = (next_depot + 1) % number_depots;  // round robin, as odbrp-parallel.cpp
			start.push_back(nodes.size());
			nodes.push_back({START, depot, -1, k, 0, 0, horizon});
			end.push_back(nodes.size());
			nodes.push_back({END, depot, -1, k, 0, 0, INT_MAX});
			capacity.push_back(capacities[t]);
			type.push_back(t);
		}
	int V = start.size(), N = nodes.size();
	int max_capacity = capacities.empty() ? 0 : *max_element(capacities.begin(), capacities.end());

	// ---- arcs a feasible route can use
	vector<Arc> shared;  // between request nodes, available to every vehicle
	for (int i = 0; i < request_nodes; i++)
		for (int j = 0; j < request_nodes; j++) {
			const Node &a = nodes[i], &b = nodes[j];
			if (i == j) continue;
			if (a.request == b.request && (a.kind == b.kind || (a.kind == DROPOFF && b.kind == PICKUP))) continue;
			if (a.early + tt1(a.station, b.station) > b.late) continue;
			shared.push_back({i, j});
		}
	vector<vector<Arc>> arcs(V, shared);
	for (int k = 0; k < V; k++) {
		for (int r = 0; r < R; r++) {
			for (int o : O[r])
				if (tt1(nodes[start[k]].station, nodes[o].station) <= nodes[o].late) arcs[k].push_back({start[k], o});
			for (int d : D[r]) arcs[k].push_back({d, end[k]});
		}
		arcs[k].push_back({start[k], end[k]});
	}
	long long n_x = 0;
	for (auto &a : arcs) n_x += a.size();
	cout << "requests " << R << "  vehicles " << V << "  nodes " << N << "  x " << n_x << endl;

	try {
		GRBEnv env;
		GRBModel model(env);
		model.set(GRB_DoubleParam_TimeLimit, time_limit);
		model.set(GRB_DoubleParam_MIPGap, mip_gap);
		if (threads > 0) model.set(GRB_IntParam_Threads, threads);

		vector<vector<GRBVar>> x(V);
		vector<vector<GRBLinExpr>> out(V, vector<GRBLinExpr>(N)), in(V, vector<GRBLinExpr>(N));
		for (int k = 0; k < V; k++)
			for (const Arc &a : arcs[k]) {
				GRBVar v = model.addVar(0, 1, 0, GRB_BINARY);
				x[k].push_back(v);
				out[k][a.i] += v;
				in[k][a.j] += v;
			}
		vector<GRBVar> T(N), Q(N), ride(R), z(R);
		for (int i = 0; i < N; i++) {
			bool end_node = nodes[i].kind == END;
			T[i] = model.addVar(nodes[i].early, end_node ? GRB_INFINITY : nodes[i].late, 0, GRB_CONTINUOUS);
			Q[i] = model.addVar(0, nodes[i].kind == START ? 0 : max_capacity, 0, GRB_CONTINUOUS);
		}
		for (int r = 0; r < R; r++) {
			ride[r] = model.addVar(0, max(0, requests[r].la - requests[r].ed), 1, GRB_CONTINUOUS);
			bool servable = !O[r].empty() && !D[r].empty();
			z[r] = model.addVar(servable ? 0 : 1, third_party ? 1 : 0, third_factor * requests[r].dtt + unserved_penalty, GRB_BINARY);
		}
		auto visits = [&](int i) {  // number of vehicles leaving node i (0 or 1)
			GRBLinExpr e = 0;
			for (int k = 0; k < V; k++) e += out[k][i];
			return e;
		};

		// served once or third party; pickup and drop-off on the same vehicle
		for (int r = 0; r < R; r++) {
			GRBLinExpr served = 0;
			for (int k = 0; k < V; k++) {
				GRBLinExpr pick = 0, drop = 0;
				for (int o : O[r]) pick += out[k][o];
				for (int d : D[r]) drop += out[k][d];
				served += pick;
				model.addConstr(pick == drop);
			}
			model.addConstr(served + z[r] == 1);
		}
		// leave the start depot once, reach the end depot once, flow at request nodes
		for (int k = 0; k < V; k++) {
			model.addConstr(out[k][start[k]] == 1);
			model.addConstr(in[k][end[k]] == 1);
			for (int i = 0; i < request_nodes; i++)
				model.addConstr(in[k][i] == out[k][i]);
		}
		// time and load along used arcs (arcs into an end depot carry no condition)
		vector<GRBLinExpr> used(shared.size());
		for (int k = 0; k < V; k++)
			for (size_t a = 0; a < shared.size(); a++) used[a] += x[k][a];
		auto arc_rows = [&](const Arc &a, const GRBLinExpr &use) {
			const Node &ni = nodes[a.i], &nj = nodes[a.j];
			if (nj.kind == END) return;
			int t = tt1(ni.station, nj.station);
			int M = ni.late + t - nj.early;
			if (M > 0) model.addConstr(T[a.j] >= T[a.i] + t - M * (1 - use));
			model.addConstr(Q[a.j] >= Q[a.i] + nj.q - (max_capacity + 1) * (1 - use));
		};
		for (size_t a = 0; a < shared.size(); a++) arc_rows(shared[a], used[a]);
		for (int k = 0; k < V; k++)
			for (size_t a = shared.size(); a < arcs[k].size(); a++) arc_rows(arcs[k][a], x[k][a]);
		// capacity of the vehicle that visits the node: <= C after a pickup, <= C - 1 after a drop-off
		for (int i = 0; i < request_nodes; i++) {
			GRBLinExpr cap = 0;
			for (int k = 0; k < V; k++) cap += (capacity[k] - (nodes[i].kind == DROPOFF ? 1 : 0)) * in[k][i];
			model.addConstr(Q[i] <= cap);
		}
		// pickup before drop-off, and ride time, for the stops a request uses
		for (int r = 0; r < R; r++)
			for (int o : O[r]) {
				GRBLinExpr vo = visits(o);
				for (int d : D[r]) {
					GRBLinExpr both = 2 - vo - visits(d);
					int t = tt1(nodes[o].station, nodes[d].station);
					int M1 = nodes[o].late + t - nodes[d].early;
					if (M1 > 0) model.addConstr(T[d] - T[o] >= t - M1 * both);
					int M2 = nodes[d].late - nodes[o].early;
					model.addConstr(ride[r] >= T[d] - T[o] - M2 * both);
				}
			}
		// lower bounds on the ride time (valid inequalities, they tighten the LP relaxation):
		// the drop-off stop used is at least the shortest trip from any pickup stop away,
		// and the pickup stop used at least the shortest trip to any drop-off stop
		for (int r = 0; r < R; r++) {
			if (O[r].empty() || D[r].empty()) continue;  // cannot be served
			GRBLinExpr by_drop = 0, by_pick = 0;
			for (int d : D[r]) {
				int best = INT_MAX;
				for (int o : O[r]) best = min(best, tt1(nodes[o].station, nodes[d].station));
				by_drop += best * visits(d);
			}
			for (int o : O[r]) {
				int best = INT_MAX;
				for (int d : D[r]) best = min(best, tt1(nodes[o].station, nodes[d].station));
				by_pick += best * visits(o);
			}
			model.addConstr(ride[r] >= by_drop);
			model.addConstr(ride[r] >= by_pick);
		}
		// identical vehicles (same type and depot): an unused vehicle comes after the used ones
		// (left out with a starting solution, which need not follow that order)
		for (int k = 0; k + 1 < V && start_file.empty(); k++)
			if (type[k] == type[k + 1] && nodes[start[k]].station == nodes[start[k + 1]].station)
				model.addConstr(x[k].back() <= x[k + 1].back());  // last arc = start -> end

		// starting solution: x and z, all of them, so Gurobi only has to fill in T, Q and ride
		if (!start_file.empty()) {
			if ((int)start_routes.size() > V) { cerr << "start file has more routes than vehicles" << endl; return 1; }
			start_routes.resize(V);
			bool complete = true;
			for (int k = 0; k < V; k++) {
				vector<int> seq = {start[k]};
				for (const StartStop &st : start_routes[k]) {
					int r = local[st.row], found = -1;
					for (int i : (st.kind == PICKUP ? O[r] : D[r]))
						if (nodes[i].station == st.station) { found = i; break; }
					if (found < 0) {
						cout << "warning: start stop " << (st.kind == PICKUP ? "P" : "D") << ":" << st.row << ":" << st.station
						     << " is outside its time window" << endl;
						complete = false;
						continue;
					}
					seq.push_back(found);
				}
				seq.push_back(end[k]);
				map<pair<int, int>, int> on_route;
				for (size_t s = 0; s + 1 < seq.size(); s++) on_route[{seq[s], seq[s + 1]}] = 1;
				size_t matched = 0;
				for (size_t a = 0; a < arcs[k].size(); a++) {
					int value = on_route.count({arcs[k][a].i, arcs[k][a].j});
					matched += value;
					x[k][a].set(GRB_DoubleAttr_Start, value);
					if (fix_start) { x[k][a].set(GRB_DoubleAttr_LB, value); x[k][a].set(GRB_DoubleAttr_UB, value); }
				}
				if (matched != on_route.size()) {
					cout << "warning: route " << k << " of the start uses " << on_route.size() - matched
					     << " arc(s) the model does not have (time windows)" << endl;
					complete = false;
				}
			}
			for (int r = 0; r < R; r++) {
				z[r].set(GRB_DoubleAttr_Start, start_third[r] ? 1 : 0);
				if (fix_start) { z[r].set(GRB_DoubleAttr_LB, start_third[r] ? 1 : 0); z[r].set(GRB_DoubleAttr_UB, start_third[r] ? 1 : 0); }
			}
			cout << "start solution " << (complete ? "loaded" : "INCOMPLETE") << endl;
		}

		model.update();
		cout << "variables " << model.get(GRB_IntAttr_NumVars) << "  rows " << model.get(GRB_IntAttr_NumConstrs)
		     << "  nonzeros " << model.get(GRB_IntAttr_NumNZs) << endl;
		if (!lp_file.empty()) model.write(lp_file);
		model.optimize();

		int status = model.get(GRB_IntAttr_Status), solutions = model.get(GRB_IntAttr_SolCount);
		double runtime = model.get(GRB_DoubleAttr_Runtime);
		ofstream result(output_file, ios::app);
		if (solutions == 0) {
			cout << "no solution, status " << status << endl;
			result << requests_file << " status " << status << " no_solution " << runtime << endl;
			return 0;
		}
		int served = 0, handed = 0;
		for (int r = 0; r < R; r++) (z[r].get(GRB_DoubleAttr_X) > 0.5 ? handed : served)++;
		double obj = model.get(GRB_DoubleAttr_ObjVal), bound = model.get(GRB_DoubleAttr_ObjBound);
		result << requests_file << " status " << status << " served " << served << " third_party " << handed
		       << " objective " << obj << " bound " << bound << " gap " << model.get(GRB_DoubleAttr_MIPGap)
		       << " seconds " << runtime << " requests " << R << " vehicles " << V << endl;

		// routes: STOP <vehicle> <P|D> <request row> <station> <T> <Q>
		ofstream solution;
		if (!solution_file.empty()) solution.open(solution_file);
		for (int k = 0; k < V; k++) {
			map<int, int> next_node;
			for (size_t a = 0; a < arcs[k].size(); a++)
				if (x[k][a].get(GRB_DoubleAttr_X) > 0.5) next_node[arcs[k][a].i] = arcs[k][a].j;
			cout << "VEHICLE " << k << " depot " << nodes[start[k]].station << " capacity " << capacity[k] << endl;
			if (solution.is_open()) solution << "ROUTE " << k;
			double vehicle_ride = 0;
			for (int i = next_node[start[k]], steps = 0; i != end[k] && steps <= N; i = next_node[i], steps++) {
				const Node &n = nodes[i];
				const char *kind = n.kind == PICKUP ? "P" : "D";
				cout << "STOP " << k << " " << kind << " " << requests[n.request].row << " " << n.station << " "
				     << T[i].get(GRB_DoubleAttr_X) << " " << Q[i].get(GRB_DoubleAttr_X) << endl;
				if (solution.is_open()) solution << " " << kind << ":" << requests[n.request].row << ":" << n.station;
				if (n.kind == PICKUP) vehicle_ride += ride[n.request].get(GRB_DoubleAttr_X);
			}
			if (solution.is_open()) solution << endl;
			cout << "VEHCOST " << k << " " << vehicle_ride << endl;
			if (solution.is_open()) solution << "VEHCOST " << k << " " << vehicle_ride << endl;
		}
		for (int r = 0; r < R; r++)
			if (z[r].get(GRB_DoubleAttr_X) > 0.5) {
				cout << "THIRDPARTY " << requests[r].row << endl;
				if (solution.is_open()) solution << "THIRDPARTY " << requests[r].row << endl;
			}
		if (solution.is_open()) solution << "OBJECTIVE " << obj << " BOUND " << bound << " STATUS " << status << endl;
		cout << "objective " << obj << " bound " << bound << " served " << served << " third_party " << handed << endl;
	} catch (GRBException &e) {
		cerr << "Gurobi error " << e.getErrorCode() << ": " << e.getMessage() << endl;
		return 1;
	}
	return 0;
}
