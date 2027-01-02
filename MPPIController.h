#ifndef MPPI_CONTROLLER_H
#define MPPI_CONTROLLER_H

#pragma once

#include "Eigen/Dense"
#include "ground_model.h"
#include <vector>
#include <tuple>
#include <random>

using namespace Eigen;

// State vector: [x, y, yaw, v]
using State = Vector4d; 
// Control vector: [steer, accel]
using Control = Vector2d; 

struct Obstacle {
    float x;
    float y;
    float r;
};


extern "C" void launch_mppi_gpu(
    const float* h_initial_state,
    const float* h_u_prev,
    const float* h_noise,
    const float* h_ref_path,
    int path_size,
    const Obstacle* h_obstacles,
    int num_obs,
    float* h_costs,
    int K, int T, float dt,
    int prev_idx,
    float param_exploration, 
    float w_x, float w_y, float w_yaw, float w_v,
    float term_w_x, float term_w_y, float term_w_yaw, float term_w_v,
    float param_gamma, float inv_sigma_steer, float inv_sigma_accel,
        float max_steer, float max_accel, float wheelbase, float ref_point_lr,
    float vehicle_w_param, float vehicle_l_param, float safety_margin,
    float influence_radius_param, float cbf_weight_param, float decay_rate_param,
    float direction_weight_param, float direction_range_param,
    const GroundModel* h_ground
);

class MPPIController {
public:
    MPPIController(
        double delta_t,
        double wheel_base,
        double max_steer_abs,
        double max_accel_abs,
        const MatrixXd& ref_path,
        int horizon_step_T,
        int number_of_samples_K,
        double param_exploration,
        double param_lambda,
        double param_alpha,
        const Matrix2d& sigma,
        double noise_correlation,
        const Vector4d& stage_cost_weight,
        const Vector4d& terminal_cost_weight,
        const std::vector<Obstacle>& obstacles,
        const float influence_radius,
        const float cbf_weight,
        const float decay_rate,
        const float direction_weight,
        const float direction_range
    );

    std::tuple<Control, MatrixXd> calc_control_input(const State& observed_x);

    // Returns: [ref_x, ref_y, ref_yaw, ref_v]
    Vector4d _get_nearest_waypoint(double x, double y, bool update_prev_idx = false);

    // Vehicle body box used by the collision check and the CBF. Read from config.json
    // VEHICLE_FOOTPRINT.
    void set_vehicle_footprint(double width, double length, double safety_margin);

    // Lever arm [m] from the no-slip point (rear axle) to the state point; see ref_point_lr.
    void set_ref_point_lr(double lr) { ref_point_lr = lr; }

    // Elevation map (Log/78): heights [m] at the corners of a square grid, height[r * cols + c]
    // at (x_min + c * res, y_min + r * res). Every rollout puts the car's four wheels on it and
    // pays for the vibration it predicts, for the slope it stands on and for ground the car
    // cannot cross. An empty map = flat ground.
    void set_elevation(const std::vector<float>& height, int rows, int cols,
                       float resolution, float x_min, float y_min);

    // The car on that ground: its wheels, underside and accelerometer.
    void set_car_on_ground(const CarOnGround& car) { ground.car = car; }

    // Costs per step: vibration_weight * a_z^2, slope_weight * (pitch^2 + roll^2) (Log/92), and
    // impassable_cost where the car's underside digs in.
    void set_ground_costs(double vibration_weight, double slope_weight, double impassable_cost);

    // Tracking weights [x, y, yaw, v] chosen at run time (RL, Log/60); config.json's
    // stage_cost_weight and terminal_cost_weight until the first call.
    void set_tracking_weights(const Vector4d& stage, const Vector4d& terminal);

    // New scenario: obstacle circles for the CBF / collision check, and the reference path.
    void set_obstacles(const std::vector<Obstacle>& obs);
    void set_ref_path(const MatrixXd& path);

    // Forget the previous plan and the waypoint index (start of a new episode) and restart
    // the noise stream, so an episode no longer depends on the ones before it in the same
    // process. Without a seed the stream starts where a fresh process starts.
    void reset();
    void reset(unsigned int noise_seed);
private:

    int dim_x = 4; // dimension of system state vector
    int dim_u = 2; // dimension of control input vector
    int T; // prediction horizon
    int K; // number of sample trajectories

    // MPPI parameters
    double param_exploration; //  constant parameter of mppi
    double param_lambda; //  constant parameter of mppi
    double param_alpha; //  constant parameter of mppi
    double param_gamma; //  constant parameter of mppi
    Matrix2d Sigma; // covariance of the noise at every step
    double noise_correlation; // of a sample's noise between neighbouring steps, 0 <= r < 1
    Vector4d stage_cost_weight;
    Vector4d terminal_cost_weight;
    std::vector<Obstacle> obstacles;
    // Vehicle body box (etk800). These defaults are only a fallback; main.cpp overwrites
    // them from config.json VEHICLE_FOOTPRINT via set_vehicle_footprint().
    double vehicle_width = 1.9;
    double vehicle_length = 4.5;
    double safety_margin_rate = 1.0;

    // Vehicle parameters
    double dt;
    double L;
    // Distance [m] from the no-slip point (rear axle) forward to the state point; the model
    // then also moves the state point sideways by ref_point_lr * yaw_rate. 0 = rear-axle
    // model. main.cpp sets it from config.json rear_axle_to_ref_point (Log/33).
    double ref_point_lr = 0.0;
    double max_steer;
    double max_accel;

    // CBF parameters: the barrier's distance part, then its direction part (mppi_core.cu)
    float influence_radius;
    float cbf_weight;
    float decay_rate;
    float direction_weight;
    float direction_range;

    // Elevation map and the car's shape on it (Log/78)
    std::vector<float> elevation_data;
    GroundModel ground;

    // Reference path
    MatrixXd ref_path; // N x 4 [x, y, yaw, v]
    int prev_waypoints_idx = 0;

    MatrixXd u_prev; // T x dim_u

    // Random number generator
    std::default_random_engine generator;
    Matrix2d cholesky_L; 
    std::normal_distribution<double> std_normal_dist{0.0, 1.0};

    // System dynamics (kinematic bicycle) used to roll out the optimal trajectory
    State _F(const State& x_t, const Control& v_t) const;

    // Clamp a control input to the actuator limits
    Control _g(const Control& v) const;

    // Draw the noise of the K samples over T steps: ~ N(0, Sigma) at every step, changing slowly
    // along the horizon (noise_correlation)
    MatrixXd _calc_epsilon();

    // Information-theoretic sample weights from the rollout costs
    VectorXd _compute_weights(const VectorXd& S) const;

    // Temporal smoothing of the control update
    MatrixXd _moving_average_filter(const MatrixXd& xx, int window_size) const;
};

#endif // MPPI_CONTROLLER_H