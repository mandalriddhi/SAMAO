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

//CONSTANTS
const double ALPHA = 5.0;
const double BETA = 0.999;
const double XI = 1750.0;
const double T_R_MAX = 100.0;  // Maximum latency threshold (ms)
const double EPSILON_SCARCITY = 2.0;
const double ZETA_IDLE = 1.5;
const double S_IMPROVEMENT = 0.5;
const double K_MIGRATION = 3.0;  // Migration threshold for satisfaction
const double THETA_STEP = 0.02;
const double NU_CONVERGENCE = 0.001;
const int MAX_NEWTON_ITER = 50;
const double RHO_MAX = 20.0;
const double OMEGA = 0.8;  // Weight for migration utility

//STRUCTURES

struct Vehicle {
    int id;
    double data_size_req;  // Request data size (MB)
    double data_size_res;  // Response data size (MB)
    double tau;            // Computation intensity (cycles/bit)
    double lambda;         // Tolerance parameter for satisfaction
    int current_server;
    int current_bs;
    double distance_to_bs;
    double eta_allocated;  // Allocated computation resources
    double satisfaction;
    bool in_migration;

    Vehicle(int _id) :
        id(_id), data_size_req(1.0), data_size_res(0.5),
        tau(1000.0), lambda(1.0), current_server(-1), current_bs(0),
        distance_to_bs(100.0), eta_allocated(0.0), satisfaction(0.0),
        in_migration(false) {}
};

struct EdgeServer {
    int id;
    double capacity;       // Total capacity (GHz)
    double used_capacity;
    vector<int> serving_vehicles;
    double theta;          // Weight factor for resource allocation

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

    double W;      // Bandwidth (MHz)
    double sigma;  // Path loss exponent
    double I;      // Interference noise (W)
    double omega;  // Migration weight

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

        csv.open("samao_simulation_output.csv");
        csv << "TimeSlot,VehicleID,Lambda,CurrentServer,EtaAllocated,"
               "TransmissionLatency,ComputationDelay,TotalLatency,Satisfaction\n";
    }

    ~VECSystem() {
        if (csv.is_open()) csv.close();
    }

    void log_to_csv(const Vehicle& v, double trans_lat, double comp_delay, double total_lat) {
        csv << current_time_slot << ","
            << v.id << ","
            << v.lambda << ","
            << v.current_server << ","
            << v.eta_allocated << ","
            << trans_lat << ","
            << comp_delay << ","
            << total_lat << ","
            << v.satisfaction << "\n";
    }

    void log_summary_to_csv(double avg_satisfaction, double avg_computation_cost) {
        csv << "\n\nSummary\n";
        csv << "Average Satisfaction," << avg_satisfaction << "\n";
        csv << "Average Computation Cost (GHz)," << avg_computation_cost << "\n";
    }

    void add_vehicle(Vehicle& v) {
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
                     << " (lambda=" << v.lambda << ")"
                     << " to server " << server_id << endl;
                return;
            }
        }
    }

    //COMPUTATION FUNCTIONS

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

    // Service satisfaction model from Eq. (8) in the paper
    double compute_satisfaction(const Vehicle& v, double latency) {
        if (latency >= T_R_MAX) return 0.0;
        
        double exponent = (latency * XI) / (v.lambda * T_R_MAX);
        double satisfaction = ALPHA * pow(BETA, exponent);
        
        return ceil(satisfaction);  // Discretize to levels 0-5
    }

    // Sub-utility function from Eq. (17) in the paper
    double compute_sub_utility(const Vehicle& v, double eta, double theta) {
        double latency = compute_total_latency(v, eta);
        double satisfaction = compute_satisfaction(v, latency);
        return theta * satisfaction - (1 - theta) * eta;
    }

    double compute_gradient(const Vehicle& v, double eta, double theta) {
        double h = 0.0001;
        return (compute_sub_utility(v, eta + h, theta) -
                compute_sub_utility(v, eta - h, theta)) / (2 * h);
    }

    // Algorithm 1: Resource Allocation based on Newton's Method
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

            // Backtracking line search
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

    // ---------- ALGORITHM 1: ALLOCATE RESOURCES ----------
    void algorithm1_allocate_resources(EdgeServer& server) {
        double total_needed = 0.0;
        map<int, double> new_alloc;

        // Optimize resources for each vehicle
        for (int vid : server.serving_vehicles) {
            Vehicle& v = get_vehicle(vid);
            double optimal_eta = optimize_eta_newton(v, server.theta);
            new_alloc[vid] = optimal_eta;
            total_needed += optimal_eta;
        }

        // Scale if exceeding capacity
        if (total_needed > server.capacity && total_needed > 0) {
            double scale = server.capacity / total_needed;
            for (auto& p : new_alloc) p.second *= scale;
            total_needed = server.capacity;
        }

        // Apply allocations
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
        if (server.serving_vehicles.empty()) return 0.0;
        
        double total = 0.0;
        for (int vid : server.serving_vehicles) {
            const Vehicle& v = get_vehicle(vid);
            total += v.satisfaction;
        }
        return total / server.serving_vehicles.size();
    }

    //ALGORITHM 2: ADJUST THETA
    void algorithm2_adjust_theta(EdgeServer& server) {
        if (server.serving_vehicles.empty()) return;

        double rem = server.get_remaining();
        double avg_eta = server.get_avg_allocated();
        double avg_sat = compute_avg_satisfaction(server);

        // Resource scarcity state
        if (rem < EPSILON_SCARCITY * avg_eta) {
            double old_sat = avg_sat;
            double new_theta = server.theta;

            while (new_theta > 0) {
                new_theta -= THETA_STEP;
                if (new_theta < 0) break;

                server.theta = new_theta;
                algorithm1_allocate_resources(server);

                double new_sat = compute_avg_satisfaction(server);
                if (new_sat - old_sat >= S_IMPROVEMENT) {
                    cout << "Server " << server.id << " Theta decreased to " 
                         << fixed << setprecision(2) << new_theta << endl;
                    return;
                }
            }
            // Revert if no improvement
            server.theta += THETA_STEP;
            algorithm1_allocate_resources(server);
        }
        // Resource idle state
        else if (rem >= ZETA_IDLE * avg_eta && avg_sat < 5.0) {
            double old_sat = avg_sat;
            double new_theta = server.theta;

            while (new_theta < 1.0) {
                new_theta += THETA_STEP;
                if (new_theta > 1.0) break;

                server.theta = new_theta;
                algorithm1_allocate_resources(server);

                double new_sat = compute_avg_satisfaction(server);
                if (new_sat - old_sat >= S_IMPROVEMENT) {
                    cout << "Server " << server.id << " Theta increased to " 
                         << fixed << setprecision(2) << new_theta << endl;
                    return;
                }
            }
        }
    }

    // Migration energy computation from Eq. (11)
    double compute_migration_energy(const Vehicle& v, int target) {
        return 0.1 * v.data_size_req + 0.05 + 0.01 * v.eta_allocated;
    }

    // Migration utility from Eq. (22)
    double compute_migration_utility(const Vehicle& v, int s, double eta) {
        double lat = compute_total_latency(v, eta);
        double sat = compute_satisfaction(v, lat);
        double e = compute_migration_energy(v, s);
        return omega * sat - (1 - omega) * e;
    }

    //ALGORITHM 3: MIGRATION DECISION
    void algorithm3_migration_decision(Vehicle& v) {
        if (v.satisfaction >= K_MIGRATION) return;

        // Build candidate set (nearest 5 servers)
        vector<int> candidates;
        for (size_t i = 0; i < servers.size(); i++) {
            if ((int)i != v.current_server) 
                candidates.push_back(i);
        }

        if (candidates.empty()) return;
        if (candidates.size() > 5) candidates.resize(5);

        // Current utility
        double cur_util = omega * v.satisfaction - (1 - omega) * 0.01 * v.eta_allocated;

        int best_srv = -1;
        double best_eta = v.eta_allocated;
        double best_util = cur_util;

        // Evaluate each candidate
        for (int sid : candidates) {
            EdgeServer& target = servers[sid];
            double pred_eta = optimize_eta_newton(v, target.theta);

            if (target.get_remaining() < pred_eta) continue;

            double util = compute_migration_utility(v, sid, pred_eta);
            if (util > best_util) {
                best_util = util;
                best_srv = sid;
                best_eta = pred_eta;
            }
        }

        // Perform migration if beneficial
        if (best_srv != -1) {
            EdgeServer& old_srv = servers[v.current_server];
            old_srv.used_capacity -= v.eta_allocated;
            old_srv.serving_vehicles.erase(
                remove(old_srv.serving_vehicles.begin(),
                       old_srv.serving_vehicles.end(), v.id),
                old_srv.serving_vehicles.end()
            );

            EdgeServer& new_srv = servers[best_srv];
            new_srv.serving_vehicles.push_back(v.id);
            new_srv.used_capacity += best_eta;

            v.current_server = best_srv;
            v.eta_allocated = best_eta;

            double lat = compute_total_latency(v, v.eta_allocated);
            v.satisfaction = compute_satisfaction(v, lat);

            cout << "Vehicle " << v.id << " migrated from server " 
                 << old_srv.id << " to server " << new_srv.id << endl;
        }
    }

    // TIME SLOT EXECUTION
    void run_time_slot() {
        cout << "\n=== TIME SLOT " << current_time_slot << " ===\n";

        // Step 1: Allocate resources
        for (auto& s : servers) {
            if (!s.serving_vehicles.empty()) {
                algorithm1_allocate_resources(s);
            }
        }

        // Step 2: Adjust theta
        for (auto& s : servers) {
            if (!s.serving_vehicles.empty()) {
                algorithm2_adjust_theta(s);
            }
        }

        // Step 3: Migration decisions
        for (auto& v : vehicles) {
            algorithm3_migration_decision(v);
        }

        // Step 4: Log results
        for (auto& v : vehicles) {
            double trans_lat = compute_transmission_latency(v);
            double comp_delay = compute_computation_delay(v, v.eta_allocated);
            double total_lat = trans_lat + comp_delay;

            cout << "Vehicle " << v.id 
                 << ": Trans=" << fixed << setprecision(2) << trans_lat 
                 << "ms, Comp=" << comp_delay 
                 << "ms, Total=" << total_lat 
                 << "ms, Sat=" << v.satisfaction << endl;

            log_to_csv(v, trans_lat, comp_delay, total_lat);
        }

        current_time_slot++;
    }

    // FINAL SUMMARY
    void print_final_summary() {
        double total_satisfaction = 0.0;
        double total_computation = 0.0;
        int vehicle_count = vehicles.size();

        for (auto& v : vehicles) {
            total_satisfaction += v.satisfaction;
            total_computation += v.eta_allocated;
        }

        double avg_satisfaction = total_satisfaction / vehicle_count;
        double avg_computation = total_computation / vehicle_count;

        cout << "\n=== FINAL SUMMARY ===\n";
        cout << "Total Vehicles: " << vehicle_count << endl;
        cout << "Average Satisfaction: " << fixed << setprecision(3) 
             << avg_satisfaction << endl;
        cout << "Average Computation Cost (GHz): " << fixed << setprecision(3) 
             << avg_computation << endl;

        log_summary_to_csv(avg_satisfaction, avg_computation);
    }

    Vehicle& get_vehicle(int id) {
        for (auto& v : vehicles) {
            if (v.id == id) return v;
        }
        throw runtime_error("Vehicle not found");
    }
};

// MAIN FUNCTION

int main() {
    cout << "SAMAO: Service Satisfaction-Aware Adaptive Service Migration\n";
    cout << "and Resource Allocation in Vehicular Edge Computing\n\n";

    VECSystem system;

    system.add_base_station(BaseStation(0, 0));
    system.add_base_station(BaseStation(1, 1));

    system.add_server(EdgeServer(0, 50.0));
    system.add_server(EdgeServer(1, 60.0));

    mt19937 rng(chrono::system_clock::now().time_since_epoch().count());

    int num_vehicles;
    cout << "Enter number of vehicles: ";
    cin >> num_vehicles;

    // Random distributions
    uniform_real_distribution<double> dist_data_req(0.5, 5.0);
    uniform_real_distribution<double> dist_data_res(0.2, 1.0);
    uniform_real_distribution<double> dist_tau(500.0, 2000.0);
    uniform_real_distribution<double> dist_lambda(0.5, 2.0);
    uniform_real_distribution<double> dist_distance(20.0, 120.0);
    uniform_int_distribution<int> dist_bs(0, 1);
    uniform_int_distribution<int> dist_srv(0, 1);

    cout << "\nCreating vehicles...\n";

    for (int i = 0; i < num_vehicles; i++) {
        Vehicle v(i + 1);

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

    const int SIM_SLOTS = 5;
    for (int t = 0; t < SIM_SLOTS; t++) {
        system.run_time_slot();
    }

    system.print_final_summary();

    cout << "\nSimulation Complete! Output saved to samao_simulation_output.csv\n";
    return 0;
}