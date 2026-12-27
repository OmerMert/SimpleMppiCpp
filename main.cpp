#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <cmath>
#include <chrono>
#include <algorithm>
#include "Eigen/Dense"

#include "MPPIController.h"
#include "UDP.h"

#include <nlohmann/json.hpp>
using json = nlohmann::json;

// ---- Configuration (loaded from config.json) ----
double delta_t;
double wheel_base;
double ref_point_lr;     // config rear_axle_to_ref_point; 0 = rear-axle model (Log/33)
double max_steer_abs;
double max_accel_abs;
int    horizon_step_T;
int    number_of_samples_K;
double param_exploration;
double param_lambda;
double param_alpha;

Matrix2d sigma;
Vector4d stage_cost_weight;
Vector4d terminal_cost_weight;

// CBF (obstacle) parameters
float influence_radius;
float cbf_weight;
float decay_rate;

// Vehicle body box for the collision check and the CBF (config VEHICLE_FOOTPRINT).
double vehicle_width;
double vehicle_length;
double vehicle_safety_margin;

// Obstacles for the MPPI CBF: exact [x,y,r] circles from OBSTACLES_FILE (the scenario
// master, data/beamng_rl/scenario.json), rather than from config.json.
std::vector<Obstacle> config_obstacles;
std::string obstacles_filepath;

std::string ref_path_filepath;

// Obstacle costmap grid: reference-path extent +/- GRID_MARGIN, at GRID_RESOLUTION
// metres per cell. The bounds must match rl_scenarios.py exactly. The grid adds
// cost on top of the analytic CBF rather than replacing it; weight 0 disables it.
double      grid_resolution;
double      grid_margin;
std::string obstacle_costmap_filepath;
double      obstacle_costmap_weight;

// Roughness layer (soft, scaled by v^2), same grid convention as the obstacle costmap.
// Absent file or weight 0 disables it, which keeps the paper configuration unchanged.
std::string roughness_filepath;
double      roughness_cost_weight;

// The car on the elevation map (Log/78) and the costs of vibration and of ground it cannot
// cross. The map itself comes with a scenario (server mode).
CarOnGround car_on_ground;
double vibration_weight;
double impassable_ground_cost;


// [x,y,r] circles or [x,y,w,h] rectangles (as their circumscribing circle).
std::vector<Obstacle> parseObstacles(const json& arr) {
    std::vector<Obstacle> out;
    for (const auto& o : arr) {
        if (o.size() < 3) continue;
        Obstacle ob;
        ob.x = (float)o[0];
        ob.y = (float)o[1];
        if (o.size() == 3) {
            ob.r = (float)o[2];                             // [x, y, r] circle
        } else {                                            // [x, y, w, h] rectangle
            float w = (float)o[2], h = (float)o[3];
            ob.r = 0.5f * std::sqrt(w * w + h * h);         // circumscribing circle
        }
        out.push_back(ob);
    }
    return out;
}


void ReadConfig() {
    std::ifstream f("config.json");
    json cfg = json::parse(f);

    delta_t             = cfg["delta_t"];
    wheel_base          = cfg["wheel_base"];
    ref_point_lr        = cfg.value("rear_axle_to_ref_point", 0.0);
    max_steer_abs       = cfg["max_steer_abs"];
    max_accel_abs       = cfg["max_accel_abs"];
    horizon_step_T      = cfg["horizon_step_T"];
    number_of_samples_K = cfg["number_of_samples_K"];
    param_exploration   = cfg["param_exploration"];
    param_lambda        = cfg["param_lambda"];
    param_alpha         = cfg["param_alpha"];

    sigma << cfg["sigma"][0][0], cfg["sigma"][0][1],
             cfg["sigma"][1][0], cfg["sigma"][1][1];

    stage_cost_weight    << cfg["stage_cost_weight"][0],    cfg["stage_cost_weight"][1],
                            cfg["stage_cost_weight"][2],    cfg["stage_cost_weight"][3];
    terminal_cost_weight << cfg["terminal_cost_weight"][0], cfg["terminal_cost_weight"][1],
                            cfg["terminal_cost_weight"][2], cfg["terminal_cost_weight"][3];

    influence_radius = cfg["CBF_PARAMETERS"]["influence_radius"];
    cbf_weight       = cfg["CBF_PARAMETERS"]["cbf_weight"];
    decay_rate       = cfg["CBF_PARAMETERS"]["decay_rate"];

    // Vehicle footprint
    {
        const auto& fp = cfg["VEHICLE_FOOTPRINT"];
        vehicle_width         = fp.value("width", 1.9);
        vehicle_length        = fp.value("length", 4.5);
        vehicle_safety_margin = fp.value("safety_margin_rate", 1.0);
    }

    ref_path_filepath = cfg["REF_PATH_FILE"];

    // Obstacle costmap: additive cost on top of the CBF below; weight 0 turns it off.
    grid_resolution           = cfg.value("GRID_RESOLUTION", 1.0);
    grid_margin               = cfg.value("GRID_MARGIN", 10.0);
    obstacle_costmap_filepath = cfg.value("OBSTACLE_COSTMAP_FILE", std::string(""));
    obstacle_costmap_weight   = cfg.value("OBSTACLE_COSTMAP_WEIGHT", 0.0);

    roughness_filepath    = cfg.value("ROUGHNESS_FILE", std::string(""));
    roughness_cost_weight = cfg.value("ROUGHNESS_COST_WEIGHT", 0.0);

    // The car on the elevation map
    {
        const auto& c = cfg["CAR_ON_GROUND"];
        const auto slope = [](double degrees) { return (float)std::tan(degrees * 3.14159265358979 / 180.0); };
        CarOnGround& car = car_on_ground;
        car.axle_front = c["axles"][0];
        car.axle_rear  = c["axles"][1];
        car.half_track = 0.5f * (float)c["track"];
        car.max_scrape = c["max_scrape"];
        car.max_climb  = slope(c["max_climb_deg"]);
        car.max_roll   = slope(c["max_roll_deg"]);
        car.gz_x       = c["reported_point"][0];
        car.gz_y       = c["reported_point"][1];
        car.gz_rate    = c["gz_filter_rate"];
        if (c["underbody"].size() > MAX_UNDERBODY) {
            throw std::runtime_error("CAR_ON_GROUND: too many underbody points (MAX_UNDERBODY)");
        }
        car.n_under = 0;
        for (const auto& q : c["underbody"]) {
            car.under[car.n_under++] = {(float)q[0], (float)q[1], (float)q[2]};
        }
    }
    vibration_weight       = cfg["VIBRATION_WEIGHT"];
    impassable_ground_cost = cfg["IMPASSABLE_GROUND_COST"];

    // Obstacles for the CBF: exact circles from OBSTACLES_FILE. Either the scenario master
    // (data/beamng_rl/scenario.json, an object whose "obstacles" key holds [x,y,r] or
    // [x,y,w,h] entries; one file for obstacles and roughness zones) or a plain array of
    // such entries. These no longer live in config.json.
    config_obstacles.clear();
    obstacles_filepath = cfg.value("OBSTACLES_FILE", std::string(""));
    if (!obstacles_filepath.empty()) {
        std::ifstream of(obstacles_filepath);
        if (!of.is_open()) {
            throw std::runtime_error("can not open obstacles file: " + obstacles_filepath +
                                     " - check config.json OBSTACLES_FILE.");
        }
        const json obs = json::parse(of);
        config_obstacles = parseObstacles(obs.is_object() ? obs.value("obstacles", json::array())
                                                          : obs);
    }
}


// Read the reference path CSV (columns: x, y, yaw, v).
MatrixXd loadRefPath(const std::string& filepath) {
    std::ifstream file(filepath);
    if (!file.is_open()) {
        throw std::runtime_error("can not open CSV file: " + filepath);
    }

    std::vector<std::vector<double>> data;
    std::string line;
    std::getline(file, line);  // skip header

    while (std::getline(file, line)) {
        std::vector<double> row;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            row.push_back(std::stod(cell));
        }
        data.push_back(row);
    }
    file.close();

    if (data.empty()) {
        throw std::runtime_error("Cannot read or empty CSV.");
    }

    MatrixXd matrix(data.size(), data[0].size());
    for (size_t i = 0; i < data.size(); ++i)
        for (size_t j = 0; j < data[i].size(); ++j)
            matrix(i, j) = data[i][j];

    // Normalize the path yaw column (index 2) from [0, 2pi] to [-pi, pi] to match the
    // MPPI state yaw (atan2 output); the GPU-side angle-diff expects this range.
    if (matrix.cols() >= 3) {
        const double PI_D = 3.14159265358979323846;
        for (int i = 0; i < matrix.rows(); ++i) {
            double y = matrix(i, 2);
            while (y >  PI_D) y -= 2.0 * PI_D;
            while (y < -PI_D) y += 2.0 * PI_D;
            matrix(i, 2) = y;
        }
    }
    return matrix;
}


// Load a layer grid CSV (row-major floats, no header) from make_beamng_scenario.py or
// rl_scenarios.py.
// Returns false if the file is missing or ragged.
bool loadGrid(const std::string& filepath, std::vector<float>& out,
              int& rows, int& cols) {
    std::ifstream file(filepath);
    if (!file.is_open()) return false;

    out.clear();
    rows = 0;
    cols = 0;
    std::string line;
    while (std::getline(file, line)) {
        if (line.empty()) continue;
        std::stringstream ss(line);
        std::string cell;
        int c = 0;
        while (std::getline(ss, cell, ',')) {
            out.push_back(std::stof(cell));
            ++c;
        }
        if (cols == 0)      cols = c;
        else if (c != cols) return false;   // ragged grid
        ++rows;
    }
    return rows > 0 && cols > 0;
}


// ==========================================================================
// Server mode (RL environment): a ResetPacket names a directory holding scenario.json,
// written by rl_scenarios.py for every episode:
//   {"obstacles": [[x, y, r], ...],
//    "grid": {"res": 0.5, "x_min": -40.0, "y_min": -10.0},
//    "obstacle_layer_file": ".../obstacle_layer.csv",
//    "roughness_layer_file": ".../roughness_layer.csv",
//    "ref_path_file": "data/ovalpath.csv",              (optional)
//    "obstacle_layer_speed_scaled": true,               (optional, Log/60: the step layer)
//    "elevation_file": ".../elevation.csv",             (optional, Log/78: heights at the
//    "elevation_grid": {"res", "x_min", "y_min"},        corners of its own grid)
//    "mppi_seed": 12345}                                (optional)
// Both layers share the grid. The layer weights are not part of the scenario; they come
// with every StateWeightsPacket. mppi_seed restarts the sampling noise, so the same
// scenario gives the same run whatever came before it in this process.
// ==========================================================================
float g_w_obstacle = 0.0f;   // last layer weights received, kept across a reset
float g_w_rough    = 0.0f;

bool LoadScenario(const std::string& dir, MPPIController& mppi, std::string& err,
                  long long& noise_seed) {
    const std::string path = dir + "/scenario.json";
    std::ifstream f(path);
    if (!f.is_open()) { err = "can not open " + path; return false; }
    json sc;
    try { sc = json::parse(f); }
    catch (const std::exception& e) { err = std::string("bad json: ") + e.what(); return false; }

    if (sc.contains("ref_path_file")) {
        try { mppi.set_ref_path(loadRefPath(sc["ref_path_file"].get<std::string>())); }
        catch (const std::exception& e) { err = e.what(); return false; }
    }
    mppi.set_obstacles(parseObstacles(sc.value("obstacles", json::array())));

    const json g = sc.value("grid", json::object());
    const float res = g.value("res", 1.0f), x_min = g.value("x_min", 0.0f), y_min = g.value("y_min", 0.0f);
    std::vector<float> grid;
    int rows = 0, cols = 0;
    const std::string obs_file = sc.value("obstacle_layer_file", std::string(""));
    if (!obs_file.empty() && !loadGrid(obs_file, grid, rows, cols)) { err = "bad grid " + obs_file; return false; }
    mppi.set_obstacle_costmap(grid, rows, cols, res, x_min, y_min, g_w_obstacle);   // no file: none
    mppi.set_obstacle_costmap_speed_scaled(sc.value("obstacle_layer_speed_scaled", false));
    const std::string rough_file = sc.value("roughness_layer_file", std::string(""));
    grid.clear(); rows = cols = 0;
    if (!rough_file.empty() && !loadGrid(rough_file, grid, rows, cols)) { err = "bad grid " + rough_file; return false; }
    mppi.set_roughness_map(grid, rows, cols, res, x_min, y_min, g_w_rough);
    const std::string elev_file = sc.value("elevation_file", std::string(""));
    grid.clear(); rows = cols = 0;
    if (!elev_file.empty() && !loadGrid(elev_file, grid, rows, cols)) { err = "bad grid " + elev_file; return false; }
    const json e = sc.value("elevation_grid", json::object());
    mppi.set_elevation(grid, rows, cols, e.value("res", 1.0f), e.value("x_min", 0.0f), e.value("y_min", 0.0f));
    noise_seed = sc.value("mppi_seed", -1LL);
    return true;
}


// ==========================================================================
// Control loop, shared by the BeamNG bridge and the RL environment:
//   1) receive the vehicle state (optionally with cost-layer weights)
//   2) compute the optimal control with MPPI
//   3) send the control back
// No vehicle dynamics are simulated here; the plant is BeamNG or the Python environment.
// server = false is the bridge's loop, unchanged: 5 s timeout, 5000-step cap.
// server = true (RL): ResetPacket loads a new scenario and restarts the controller, the
// receive never times out because the learner pauses for policy updates, and only
// valid=0 ends the process.
// ==========================================================================
void SimulateBeamNG(MPPIController& mppi, SOCKET serverSocket, SOCKADDR_IN destAddr,
                    bool server) {
    std::cout << "[BeamNG] Waiting for first state from bridge..." << std::endl;

    IncomingPacket in;
    ControlPacket ctrl_pkt;
    const int timeout_ms = server ? 0 : 5000;

    // In server mode a failed receive (unknown packet, ICMP reset) just means "wait again".
    auto next_packet = [&]() -> bool {
        while (!receiveIncoming(serverSocket, in, timeout_ms)) {
            if (!server) return false;
            Sleep(1);
        }
        return true;
    };

    // Block until the first packet arrives (waits while BeamNG stabilizes).
    if (!receiveIncoming(serverSocket, in, 0) && !(server && next_packet())) {
        std::cerr << "[BeamNG] Failed to receive first state." << std::endl;
        return;
    }
    std::cout << "[BeamNG] Connected. Starting control loop..." << std::endl;

    int step = 0;
    const int max_steps = 5000;  // safety limit (bridge only)
    int episodes = 0;

    // Per-step MPPI solve time (only calc_control_input is timed -> pure compute, no
    // UDP/BeamNG overhead). It is sent to the bridge in each ControlPacket so it lands in
    // the single run_log_<controller>.csv; this vector is just for the console summary.
    std::vector<double> solve_times;

    while (server || step < max_steps) {
        if (in.kind == IncomingPacket::RESET) {
            ctrl_pkt = ControlPacket{};
            if (server) {
                std::string err;
                long long noise_seed = -1;
                bool ok = LoadScenario(in.scenario_dir, mppi, err, noise_seed);
                if (noise_seed >= 0) mppi.reset((unsigned int)noise_seed);
                else                 mppi.reset();
                ctrl_pkt.reset = ok ? 2 : -1;     // 2 = scenario loaded, -1 = load failed
                if (!ok) std::cerr << "[Server] Scenario load failed: " << err << std::endl;
                else if (++episodes % 50 == 0)
                    std::cout << "[Server] episode " << episodes << ": " << in.scenario_dir << std::endl;
            } else {
                std::cerr << "[BeamNG] Ignoring ResetPacket outside server mode." << std::endl;
                ctrl_pkt.reset = -1;
            }
            sendControlPacket(serverSocket, destAddr, ctrl_pkt);
            if (!next_packet()) {
                std::cerr << "[BeamNG] State timeout - did the bridge stop?" << std::endl;
                break;
            }
            continue;
        }

        const StatePacket& state_pkt = in.state;
        if (!state_pkt.valid) {
            std::cout << "[BeamNG] Bridge sent stop signal (valid=0). Exiting." << std::endl;
            break;
        }
        if (in.n_weights >= 2) {
            g_w_obstacle = (float)in.w[0];
            g_w_rough    = (float)in.w[1];
            mppi.set_layer_weights(g_w_obstacle, g_w_rough);
        }
        if (in.n_weights >= 5) {     // tracking weights (Log/60): position (x and y), yaw, speed
            const Vector4d w_track(in.w[2], in.w[2], in.w[3], in.w[4]);
            mppi.set_tracking_weights(w_track, w_track);      // terminal = stage (user's choice)
        }
        if (in.n_weights >= 6) {     // vibration on the elevation map (Log/78)
            mppi.set_ground_costs(in.w[5], impassable_ground_cost);
        }
        if (in.n_weights >= 7) {     // the obstacles' barrier (Log/79)
            mppi.set_cbf_weight(in.w[6]);
        }

        State x0;
        x0 << state_pkt.x, state_pkt.y, state_pkt.yaw, state_pkt.v;

        Control u_opt;
        MatrixXd traj;
        double solve_ms = 0.0;
        try {
            auto _t0 = std::chrono::high_resolution_clock::now();
            std::tie(u_opt, traj) = mppi.calc_control_input(x0);
            solve_ms = std::chrono::duration<double, std::milli>(
                std::chrono::high_resolution_clock::now() - _t0).count();
            solve_times.push_back(solve_ms);
        } catch (const std::out_of_range&) {
            std::cout << "[BeamNG] End of path - completed!" << std::endl;
            // reset=1 -> tell the bridge we are done
            ctrl_pkt.time     = state_pkt.time;
            ctrl_pkt.steer    = 0.0;
            ctrl_pkt.accel    = -max_accel_abs;
            ctrl_pkt.solve_ms = 0.0;
            ctrl_pkt.reset    = 1;
            sendControlPacket(serverSocket, destAddr, ctrl_pkt);
            if (!server || !next_packet()) break;
            continue;                     // server: wait for the next ResetPacket
        }

        ctrl_pkt.time     = state_pkt.time;
        ctrl_pkt.steer    = u_opt[0];
        ctrl_pkt.accel    = u_opt[1];
        ctrl_pkt.solve_ms = solve_ms;   // sent to the bridge -> logged in run_log
        ctrl_pkt.reset    = 0;
        sendControlPacket(serverSocket, destAddr, ctrl_pkt);

        if (!server && step % 20 == 0) {
            std::cout << "[" << step << "] pos=(" << state_pkt.x << "," << state_pkt.y
                      << ") yaw=" << state_pkt.yaw << " v=" << state_pkt.v
                      << " | u=(" << u_opt[0] << "," << u_opt[1] << ")" << std::endl;
        }

        // Wait for the next state (5 s timeout for the bridge).
        if (!next_packet()) {
            std::cerr << "[BeamNG] State timeout - did the bridge stop?" << std::endl;
            break;
        }
        step++;
    }

    std::cout << "[BeamNG] Loop finished. Total steps: " << step << std::endl;

    // --- MPPI solve-time summary (mean / median / p95 / max) ---
    if (!solve_times.empty()) {
        std::vector<double> s = solve_times;
        std::sort(s.begin(), s.end());
        double sum = 0.0;
        for (double v : s) sum += v;
        double mean = sum / s.size();
        double median = s[s.size() / 2];
        double p95 = s[(size_t)(0.95 * (s.size() - 1))];
        std::cout << "[TIMING] MPPI solve (ms) over " << s.size() << " steps: "
                  << "mean " << mean << " | median " << median
                  << " | p95 " << p95 << " | max " << s.back()
                  << "  (also per-step in run_log)" << std::endl;
    }
}


int main(int argc, char* argv[]) {
    std::cout << "[INFO] C++ MPPI controller (BeamNG mode)" << std::endl;

    // --- UDP setup (ports optionally overridden by the bridge) ---
    SOCKET serverSocket;
    sockaddr_in destAddr;
    int cpp_listen_port = 5005;
    int py_send_port    = 5006;
    if (argc >= 3) {
        cpp_listen_port = std::stoi(argv[1]);
        py_send_port    = std::stoi(argv[2]);
    }
    // Third argument "server": RL environment (scenario reloads, no timeout, no step cap).
    const bool server = (argc >= 4 && std::string(argv[3]) == "server");
    if (!setupUDPSender(serverSocket, destAddr, cpp_listen_port, py_send_port)) {
        return 1;
    }
    std::cout << "[INFO] UDP 127.0.0.1:" << cpp_listen_port
              << " -> 127.0.0.1:" << py_send_port << std::endl;
    if (server) std::cout << "[INFO] Server mode (RL environment)" << std::endl;

    // --- config + reference path ---
    ReadConfig();

    MatrixXd ref_path;
    try {
        ref_path = loadRefPath(ref_path_filepath);
        std::cout << "[INFO] Reference path: " << ref_path_filepath
                  << "  (" << ref_path.rows() << "x" << ref_path.cols() << ")" << std::endl;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        cleanupUDPSender(serverSocket);
        return 1;
    }

    std::cout << "[INFO] Obstacles: " << config_obstacles.size() << " from "
              << (obstacles_filepath.empty() ? "(none)" : obstacles_filepath) << std::endl;

    // --- MPPI controller (BeamNG runs at 20 Hz, matching delta_t = 0.05 s) ---
    MPPIController mppi(
        delta_t, wheel_base, max_steer_abs, max_accel_abs,
        ref_path, horizon_step_T, number_of_samples_K,
        param_exploration, param_lambda, param_alpha,
        sigma, stage_cost_weight, terminal_cost_weight,
        config_obstacles, influence_radius, cbf_weight, decay_rate
    );
    mppi.set_vehicle_footprint(vehicle_width, vehicle_length, vehicle_safety_margin);
    mppi.set_ref_point_lr(ref_point_lr);
    mppi.set_car_on_ground(car_on_ground);
    mppi.set_ground_costs(vibration_weight, impassable_ground_cost);

    // Grid bounds convention must match rl_scenarios.py exactly.
    const float grid_x_min = (float)(ref_path.col(0).minCoeff() - grid_margin);
    const float grid_y_min = (float)(ref_path.col(1).minCoeff() - grid_margin);

    // --- Obstacle costmap: additional cost on top of the CBF, not a replacement ---
    if (!obstacle_costmap_filepath.empty() && obstacle_costmap_weight > 0.0) {
        std::vector<float> obs_grid;
        int o_rows = 0, o_cols = 0;
        if (loadGrid(obstacle_costmap_filepath, obs_grid, o_rows, o_cols)) {
            mppi.set_obstacle_costmap(obs_grid, o_rows, o_cols, (float)grid_resolution,
                                      grid_x_min, grid_y_min, (float)obstacle_costmap_weight);
            std::cout << "[INFO] Obstacle costmap: " << obstacle_costmap_filepath
                      << "  (" << o_rows << "x" << o_cols
                      << ", weight " << obstacle_costmap_weight << ")" << std::endl;
        } else {
            std::cerr << "[WARN] Obstacle costmap unreadable: " << obstacle_costmap_filepath
                      << " - continuing WITHOUT the extra obstacle-costmap term "
                      << "(the analytic CBF is unaffected)." << std::endl;
        }
    }

    // --- Roughness layer: soft cost scaled by v^2 ---
    if (!roughness_filepath.empty() && roughness_cost_weight > 0.0) {
        std::vector<float> rough;
        int r_rows = 0, r_cols = 0;
        if (loadGrid(roughness_filepath, rough, r_rows, r_cols)) {
            mppi.set_roughness_map(rough, r_rows, r_cols, (float)grid_resolution,
                                   grid_x_min, grid_y_min, (float)roughness_cost_weight);
            std::cout << "[INFO] Roughness layer: " << roughness_filepath
                      << "  (" << r_rows << "x" << r_cols
                      << ", weight " << roughness_cost_weight << ")" << std::endl;
        } else {
            std::cerr << "[WARN] Roughness layer unreadable: " << roughness_filepath
                      << " - continuing WITHOUT the roughness cost." << std::endl;
        }
    }

    // Print the shared MPPI config so a fair comparison (same K/T/dt/L) is visible.
    std::cout << "[CONFIG] MPPI: K=" << number_of_samples_K << " T=" << horizon_step_T
              << " dt=" << delta_t << " L=" << wheel_base << " lr=" << ref_point_lr
              << " lambda=" << param_lambda << std::endl;
    std::cout << "[CONFIG] footprint: " << vehicle_width << " x " << vehicle_length
              << " m, safety_margin " << vehicle_safety_margin << std::endl;
    std::cout << "[CONFIG] car on the elevation map: axles " << car_on_ground.axle_front << " / "
              << car_on_ground.axle_rear << " m, " << car_on_ground.n_under
              << " underbody points; per step " << vibration_weight << " x a_z^2, "
              << impassable_ground_cost << " beyond the car's limits" << std::endl;

    SimulateBeamNG(mppi, serverSocket, destAddr, server);

    cleanupUDPSender(serverSocket);
    return 0;
}
