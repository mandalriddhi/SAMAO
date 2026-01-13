// ========================= FULL CODE WITH CSV GENERATION + TRANSMISSION LATENCY =========================

#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>
#include <map>
#include <limits>
#include <random>
#include <iomanip>
#include <chrono>
#include <fstream>

using namespace std;

// CONSTANTS
const double ALPHA = 5.0;
const double BETA = 0.999;
const double XI = 1750.0;
const double TR_MAX = 100.0;
const double EPSILON_SCARCITY = 2.0;
const double ZETA_IDLE = 1.5;
const double S_IMPROVEMENT = 0.5;
const double K_MIGRATION = 3.0;
const double THETA_STEP = 0.02;
const double NU_CONVERGENCE = 0.001;
const int MAX_NEWTON_ITER = 50;
const double RHO_MAX = 20.0;

// Deadline constants
const double MIN_DEADLINE = 150.0;
const double MAX_DEADLINE = 500.0;

// High priority constraint
const double HIGH_PRIORITY_THRESHOLD = 3.0;
const int MAX_HIGH_PRIORITY_IN_100 = 20;


// STRUCTURES 

struct Vehicle {
    int id;
    double priority;
    double data_size_req;
    double data_size_res;
    double tau;
    double lambda;
    int current_server;
    int current_bs;
    double distance_to_bs;
    double eta_allocated;
    double satisfaction;
    bool in_migration;

    double deadline;
    double accumulated_time;
    bool task_completed;
    bool deadline_met;
    int completion_time_slot;

    Vehicle(int _id, double _priority = 1.0) :
        id(_id), priority(_priority), data_size_req(1.0), data_size_res(0.5),
        tau(1000.0), lambda(1.0), current_server(-1), current_bs(0),
        distance_to_bs(100.0), eta_allocated(0.0), satisfaction(0.0),
        in_migration(false), deadline(0.0), accumulated_time(0.0),
        task_completed(false), deadline_met(false), completion_time_slot(-1) {}

    void set_random_deadline(mt19937& rng) {
        uniform_real_distribution<double> dist(MIN_DEADLINE, MAX_DEADLINE);
        deadline = dist(rng);
    }
};

struct EdgeServer {
    int id;
    double capacity;
    double used_capacity;
    vector<int> serving_vehicles;
    double theta;

    EdgeServer(int _id, double _capacity) :
        id(_id), capacity(_capacity), used_capacity(0.0), theta(0.9) {}

    double get_remaining() const { return capacity - used_capacity; }

    double get_avg_allocated() const {
        if (serving_vehicles.empty()) return 0.0;
        return used_capacity / serving_vehicles.size();
    }
};

struct BaseStation {
    int id;
    double power;
    int connected_server;
    BaseStation(int _id, int _server) :
        id(_id), power(1.0), connected_server(_server) {}
};


// SYSTEM MODEL 

class VECSystem {
private:
    vector<Vehicle> vehicles;
    vector<EdgeServer> servers;
    vector<BaseStation> base_stations;
    map<int, double> vehicle_eta_map;

    double W;
    double sigma;
    double I;
    double omega;

    int current_time_slot;
    mt19937 rng;

    ofstream csv;

public:
    VECSystem(double bandwidth = 20.0, double path_loss = 3.0,
              double interference = 1e-9, double mig_weight = 0.8)
        : W(bandwidth), sigma(path_loss), I(interference), omega(mig_weight),
          current_time_slot(0)
    {
        rng.seed(chrono::system_clock::now().time_since_epoch().count());

        // Create and write CSV header with transmission latency
        csv.open("simulation_output.csv");
        csv << "TimeSlot,VehicleID,Priority,Deadline,AccumulatedTime,CurrentServer,EtaAllocated,"
               "TransmissionLatency,ComputationDelay,TotalLatency,Satisfaction,Completed\n";
    }

    ~VECSystem() {
        if (csv.is_open()) csv.close();
    }

    // CSV logging per vehicle with transmission latency
    void log_to_csv(const Vehicle& v, double trans_lat, double comp_delay, double total_lat) {
        csv << current_time_slot << ","
            << v.id << ","
            << v.priority << ","
            << v.deadline << ","
            << v.accumulated_time << ","
            << v.current_server << ","
            << v.eta_allocated << ","
            << trans_lat << ","
            << comp_delay << ","
            << total_lat << ","
            << v.satisfaction << ","
            << (v.task_completed ? "YES" : "NO")
            << "\n";
    }

    void log_summary_to_csv(int total, int completed, int missed) {
        csv << "\n\nSummary\n";
        csv << "Total Vehicles," << total << "\n";
        csv << "Completed On Time," << completed << "\n";
        csv << "Missed Deadline," << missed << "\n";
    }

    void add_vehicle(Vehicle& v) {
        v.set_random_deadline(rng);
        vehicles.push_back(v);
    }

    void add_server(const EdgeServer& s) { servers.push_back(s); }
    void add_base_station(const BaseStation& bs) { base_stations.push_back(bs); }

    void assign_vehicle_to_server(int vehicle_id, int server_id) {
        for (auto& v : vehicles) {
            if (v.id == vehicle_id) {
                servers[server_id].serving_vehicles.push_back(vehicle_id);
                v.current_server = server_id;

                cout << "Assigned vehicle " << vehicle_id
                     << " (priority=" << v.priority
                     << ", deadline=" << v.deadline << " ms)"
                     << " to server " << server_id << endl;
                return;
            }
        }
    }

    // Check high priority constraint
    void check_high_priority_constraint() {
        int check_limit = min((int)vehicles.size(), 100);
        int high_priority_count = 0;

        for (int i = 0; i < check_limit; i++) {
            if (vehicles[i].priority > HIGH_PRIORITY_THRESHOLD) {
                high_priority_count++;
            }
        }

        if (high_priority_count > MAX_HIGH_PRIORITY_IN_100) {
            cout << "\n*** WARNING: many high priority cars ***\n";
            cout << "High priority vehicles (priority > " << HIGH_PRIORITY_THRESHOLD 
                 << ") in first 100: " << high_priority_count 
                 << " (max allowed: " << MAX_HIGH_PRIORITY_IN_100 << ")\n\n";
        }
    }

    // COMPUTATION FUNCTIONS

    double compute_uplink_rate(const Vehicle& v) {
        double P_uq = base_stations[v.current_bs].power;
        double d_sigma = pow(v.distance_to_bs, -sigma);
        return W * log2(1.0 + (P_uq * d_sigma) / I);
    }

    double compute_downlink_rate(const Vehicle& v) {
        double P_s = 2.0;
        double d_sigma = pow(v.distance_to_bs, -sigma);
        return W * log2(1.0 + (P_s * d_sigma) / I);
    }

    double compute_transmission_latency(const Vehicle& v) {
        double R_up = compute_uplink_rate(v);
        double R_down = compute_downlink_rate(v);
        if (R_up <= 0) R_up = 1e-9;
        if (R_down <= 0) R_down = 1e-9;
        return v.data_size_req / R_up + v.data_size_res / R_down;
    }

    double compute_computation_delay(const Vehicle& v, double eta) {
        if (eta <= 0) return 1e9;
        return (v.data_size_req * v.tau) / eta;
    }

    double compute_total_latency(const Vehicle& v, double eta) {
        return compute_transmission_latency(v) +
               compute_computation_delay(v, eta);
    }

    double compute_satisfaction(const Vehicle& v, double latency) {
        if (latency >= TR_MAX) return 0.0;
        return v.priority * 
               (ALPHA * (1 - pow(BETA, XI / latency)))
               /
               (1 + exp(-v.lambda * (TR_MAX - latency)));
    }

    double compute_sub_utility(const Vehicle& v, double eta, double theta) {
        double latency = compute_total_latency(v, eta);
        return theta * compute_satisfaction(v, latency)
               - (1 - theta) * eta;
    }

    double compute_gradient(const Vehicle& v, double eta, double theta) {
        double h = 0.0001;
        return (compute_sub_utility(v, eta + h, theta) -
                compute_sub_utility(v, eta - h, theta)) / (2 * h);
    }

    double optimize_eta_newton(const Vehicle& v, double theta, double initial_eta = 5.0) {
        double eta = initial_eta;

        for (int iter = 0; iter < MAX_NEWTON_ITER; iter++) {
            double grad = compute_gradient(v, eta, theta);
            if (abs(grad) < NU_CONVERGENCE) break;

            double h = 0.0001;
            double grad_plus = compute_gradient(v, eta + h, theta);
            double grad_minus = compute_gradient(v, eta - h, theta);
            double hessian = (grad_plus - grad_minus) / (2 * h);
            if (abs(hessian) < 1e-10) hessian = 1e-6;

            double delta = grad / hessian;
            double alpha = 1.0;
            double new_eta = eta;

            for (int ls = 0; ls < 10; ls++) {
                new_eta = eta - alpha * delta;
                new_eta = max(0.1, min(RHO_MAX, new_eta));
                if (compute_sub_utility(v, new_eta, theta) >
                    compute_sub_utility(v, eta, theta))
                    break;
                alpha *= 0.5;
            }
            eta = new_eta;
        }
        return max(0.1, min(RHO_MAX, eta));
    }

    // RESOURCE ALLOCATION & MIGRATION

    void algorithm1_allocate_resources(EdgeServer& server) {
        double total_needed = 0.0;
        map<int, double> new_alloc;

        for (int vid : server.serving_vehicles) {
            Vehicle& v = get_vehicle(vid);
            if (v.task_completed) continue;

            double optimal_eta = optimize_eta_newton(v, server.theta);
            new_alloc[vid] = optimal_eta;
            total_needed += optimal_eta;
        }

        if (total_needed > server.capacity && total_needed > 0) {
            double scale = server.capacity / total_needed;
            for (auto& p : new_alloc) p.second *= scale;
            total_needed = server.capacity;
        }

        server.used_capacity = 0.0;
        for (auto& p : new_alloc) {
            Vehicle& v = get_vehicle(p.first);
            v.eta_allocated = p.second;
            server.used_capacity += p.second;
            double latency = compute_total_latency(v, v.eta_allocated);
            v.satisfaction = compute_satisfaction(v, latency);
        }
    }

    double compute_avg_satisfaction(const EdgeServer& server) {
        double total = 0.0, total_priority = 0.0;
        for (int vid : server.serving_vehicles) {
            const Vehicle& v = get_vehicle(vid);
            if (!v.task_completed) {
                total += v.satisfaction;
                total_priority += v.priority;
            }
        }
        if (total_priority == 0) return 0;
        return total / total_priority;
    }

    void algorithm2_adjust_theta(EdgeServer& server) {
        double rem = server.get_remaining();
        double avg_eta = server.get_avg_allocated();
        double avg_sat = compute_avg_satisfaction(server);

        if (rem < EPSILON_SCARCITY * avg_eta) {
            double old = avg_sat;
            double nt = server.theta;

            while (nt > 0) {
                nt -= THETA_STEP;
                server.theta = nt;
                algorithm1_allocate_resources(server);

                double ns = compute_avg_satisfaction(server);
                if (ns - old >= S_IMPROVEMENT) {
                    cout << "Server " << server.id << " Theta decreased to " << nt << endl;
                    return;
                }
            }
            server.theta += THETA_STEP;
            algorithm1_allocate_resources(server);
        }
        else if (rem >= ZETA_IDLE * avg_eta && avg_sat < 5.0) {
            double old = avg_sat;
            double nt = server.theta;

            while (nt < 1.0) {
                nt += THETA_STEP;
                server.theta = nt;
                algorithm1_allocate_resources(server);

                double ns = compute_avg_satisfaction(server);
                if (ns - old >= S_IMPROVEMENT) {
                    cout << "Server " << server.id << " Theta increased to " << nt << endl;
                    return;
                }
            }
        }
    }

    double compute_migration_energy(const Vehicle& v, int target) {
        return 0.1 * v.data_size_req + 0.05 + 0.01 * v.eta_allocated;
    }

    double compute_migration_utility(const Vehicle& v, int s, double eta) {
        double lat = compute_total_latency(v, eta);
        double sat = compute_satisfaction(v, lat);
        double e = compute_migration_energy(v, s);
        return omega * sat - (1 - omega) * e;
    }

    void algorithm3_migration_decision(Vehicle& v) {
        if (v.task_completed) return;
        if (v.satisfaction >= K_MIGRATION) return;

        vector<int> cands;
        for (size_t i = 0; i < servers.size(); i++)
            if ((int)i != v.current_server) cands.push_back(i);

        if (cands.empty()) return;

        if (cands.size() > 5) cands.resize(5);

        double cur_util = omega * v.satisfaction - (1 - omega) * 0.01 * v.eta_allocated;

        int best_srv = -1;
        double best_eta = v.eta_allocated;
        double best_util = cur_util;

        for (int sid : cands) {
            EdgeServer& targ = servers[sid];
            double pred = optimize_eta_newton(v, targ.theta);

            if (targ.get_remaining() < pred) continue;

            double util = compute_migration_utility(v, sid, pred);
            if (util > best_util) {
                best_util = util;
                best_srv = sid;
                best_eta = pred;
            }
        }

        if (best_srv != -1) {
            EdgeServer& old_srv = servers[v.current_server];
            old_srv.used_capacity -= v.eta_allocated;
            old_srv.serving_vehicles.erase(
                remove(old_srv.serving_vehicles.begin(),
                       old_srv.serving_vehicles.end(), v.id),
                old_srv.serving_vehicles.end()
            );

            EdgeServer& ns = servers[best_srv];
            ns.serving_vehicles.push_back(v.id);
            ns.used_capacity += best_eta;

            v.current_server = best_srv;
            v.eta_allocated = best_eta;

            double lat = compute_total_latency(v, v.eta_allocated);
            v.satisfaction = compute_satisfaction(v, lat);
        }
    }

    // DEADLINE PROGRESS UPDATE

    void update_vehicle_progress() {
        for (auto& v : vehicles) {
            if (v.task_completed) continue;

            double trans_lat = compute_transmission_latency(v);
            double comp_delay = compute_computation_delay(v, v.eta_allocated);
            double total_lat = trans_lat + comp_delay;
            
            v.accumulated_time += total_lat;

            // Console output with transmission latency
            cout << "Vehicle " << v.id 
                 << ": Trans_Lat=" << fixed << setprecision(2) << trans_lat 
                 << "ms, Comp_Delay=" << comp_delay 
                 << "ms, Total_Lat=" << total_lat 
                 << "ms, Accumulated=" << v.accumulated_time << "ms" << endl;

            if (v.accumulated_time >= v.deadline) {
                v.task_completed = true;
                v.deadline_met = true;
                v.completion_time_slot = current_time_slot;

                cout << "✓ Vehicle " << v.id << " completed within deadline.\n";
            }

            // Log into CSV with separate transmission latency
            log_to_csv(v, trans_lat, comp_delay, total_lat);
        }
    }

    // TIME SLOT EXECUTION

    void run_time_slot() {
        cout << "\n=== TIME SLOT " << current_time_slot << " ===\n";

        for (auto& s : servers)
            if (!s.serving_vehicles.empty())
                algorithm1_allocate_resources(s);

        for (auto& s : servers)
            if (!s.serving_vehicles.empty())
                algorithm2_adjust_theta(s);

        for (auto& v : vehicles)
            if (!v.task_completed)
                algorithm3_migration_decision(v);

        update_vehicle_progress();

        current_time_slot++;
    }



    void print_final_summary() {
        int total = vehicles.size(), completed = 0, missed = 0;

        for (auto& v : vehicles)
            if (v.task_completed) completed++;
            else missed++;

        cout << "\n=== FINAL SUMMARY ===\n";
        cout << "Total Vehicles: " << total << endl;
        cout << "Completed on Time: " << completed << endl;
        cout << "Missed Deadline: " << missed << endl;

        log_summary_to_csv(total, completed, missed);
    }

    Vehicle& get_vehicle(int id) {
        for (auto& v : vehicles)
            if (v.id == id) return v;
        throw runtime_error("Vehicle not found");
    }
};


//MAIN

int main() {
    cout << "SAMAO + Priority + Deadline with Transmission Latency Tracking\n";

    VECSystem system;

    system.add_base_station(BaseStation(0, 0));
    system.add_base_station(BaseStation(1, 1));

    system.add_server(EdgeServer(0, 50.0));
    system.add_server(EdgeServer(1, 60.0));

    mt19937 rng(chrono::system_clock::now().time_since_epoch().count());

    int num_vehicles;
    cout << "Enter number of vehicles: ";
    cin >> num_vehicles;

    uniform_real_distribution<double> dist_priority(0.5, 3.5);
    uniform_real_distribution<double> dist_data_req(0.5, 5.0);
    uniform_real_distribution<double> dist_data_res(0.2, 1.0);
    uniform_real_distribution<double> dist_tau(500.0, 2000.0);
    uniform_real_distribution<double> dist_lambda(0.5, 2.0);
    uniform_real_distribution<double> dist_distance(20.0, 120.0);
    uniform_int_distribution<int> dist_bs(0, 1);
    uniform_int_distribution<int> dist_srv(0, 1);

    cout << "\nCreating vehicles...\n";

    for (int i = 0; i < num_vehicles; i++) {
        Vehicle v(i + 1, dist_priority(rng));

        v.data_size_req = dist_data_req(rng);
        v.data_size_res = dist_data_res(rng);
        v.tau = dist_tau(rng);
        v.lambda = dist_lambda(rng);
        v.current_bs = dist_bs(rng);
        v.distance_to_bs = dist_distance(rng);
        v.eta_allocated = 1.0;

        system.add_vehicle(v);

        int srv = dist_srv(rng);
        system.assign_vehicle_to_server(i + 1, srv);
    }

    // Check high priority constraint after all vehicles are created
    system.check_high_priority_constraint();

    const int SIM_SLOTS = 5;
    for (int t = 0; t < SIM_SLOTS; t++)
        system.run_time_slot();

    system.print_final_summary();

    cout << "\nSimulation Complete! Output saved to simulation_output.csv\n";
    return 0;
}