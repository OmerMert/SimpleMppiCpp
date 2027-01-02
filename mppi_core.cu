#include <cuda_runtime.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <vector>

#include "ground_model.h"

#define M_PI 3.14159265358979323846f

// Kernel block size. 256 is the default; MPPI_BLOCK overrides it so the choice can be
// swept without rebuilding (must be a multiple of the 32-thread warp).
static int mppi_block_size() {
    static int bs = -1;
    if (bs < 0) {
        const char* e = getenv("MPPI_BLOCK");
        int v = e ? atoi(e) : 256;
        bs = (v >= 32 && v <= 1024 && v % 32 == 0) ? v : 256;
    }
    return bs;
}

struct Obstacle {
    float x, y, r;
};

// An obstacle where the path has it (place_on_path): how far along the path its middle is, how
// far beside the path (left +), and its radius [m].
struct PathObstacle {
    float s, d, r;
};

__device__ float normalize_angle_diff(float diff) {
    while (diff > M_PI) diff -= 2.0f * M_PI;
    while (diff < -M_PI) diff += 2.0f * M_PI;
    return diff;
}

// Kinematic bicycle whose state point, the middle of the car's body, sits ref_point_lr metres
// AHEAD of the no-slip point (rear axle). That point is not carried along its heading: in a
// bend it also moves sideways at lr * yaw_rate (rigid body), which is the CG-referenced
// kinematic bicycle (Kong et al. 2015) written with the longitudinal speed v. lr = 0 is the
// plain rear-axle model, term for term. For the etk800 it is 1.30 m (measured in BeamNG,
// Log/33 and Log/78); without this term the model put the car ~0.35 m (1 s) outside of where
// it really goes in bends.
__device__ void update_state_gpu(
    float* x, float* y, float* yaw, float* v,
    float steer, float accel, float dt,
    float wheelbase, float ref_point_lr
) {
    float current_x = *x;
    float current_y = *y;
    float current_yaw = *yaw;
    float current_v = *v;
    float yaw_rate = current_v / wheelbase * tanf(steer);

    *x = current_x + current_v * cosf(current_yaw) * dt - ref_point_lr * yaw_rate * sinf(current_yaw) * dt;
    *y = current_y + current_v * sinf(current_yaw) * dt + ref_point_lr * yaw_rate * cosf(current_yaw) * dt;
    *yaw = current_yaw + yaw_rate * dt;
    *v = current_v + accel * dt;

}

// Ground height at a world point, between the four corners of the elevation map around it
// (bilinear). Beyond the map: its edge.
__device__ float ground_height(float x, float y, const GroundModel& g) {
    float u = fminf(fmaxf((x - g.x_min) / g.res, 0.0f), (float)g.cols - 1.001f);
    float w = fminf(fmaxf((y - g.y_min) / g.res, 0.0f), (float)g.rows - 1.001f);
    int c = (int)u, r = (int)w;
    float a = u - (float)c, b = w - (float)r;
    const float* h = g.height + r * g.cols + c;
    return (1.0f - b) * ((1.0f - a) * h[0] + a * h[1])
         + b * ((1.0f - a) * h[g.cols] + a * h[g.cols + 1]);
}

// The body standing with its four wheels on the ground (rigid, no suspension): its height at
// the state point [m] and its slopes [m/m], pitch (nose up +) and roll (left side up +).
struct BodyPose {
    float z, pitch, roll;
};

__device__ BodyPose body_on_ground(float x, float y, float c, float s, const GroundModel& g) {
    const CarOnGround& car = g.car;
    float fx = x + car.axle_front * c, fy = y + car.axle_front * s;
    float rx = x + car.axle_rear * c,  ry = y + car.axle_rear * s;
    float tx = -car.half_track * s,    ty = car.half_track * c;       // to the left wheel
    float fl = ground_height(fx + tx, fy + ty, g), fr = ground_height(fx - tx, fy - ty, g);
    float rl = ground_height(rx + tx, ry + ty, g), rr = ground_height(rx - tx, ry - ty, g);
    float front = 0.5f * (fl + fr), rear = 0.5f * (rl + rr);
    BodyPose p;
    p.pitch = (front - rear) / (car.axle_front - car.axle_rear);
    p.roll = 0.5f * ((fl + rl) - (fr + rr)) / (2.0f * car.half_track);
    p.z = rear - p.pitch * car.axle_rear;
    return p;
}

// Where BeamNG's accelerometer (gz2) is on that body.
struct GzPoint {
    float x, y, z;
};

__device__ GzPoint gz_point(float x, float y, float c, float s, const BodyPose& p,
                            const GroundModel& g) {
    float a = g.car.gz_x, b = g.car.gz_y;
    return {x + a * c - b * s, y + a * s + b * c, p.z + p.pitch * a + p.roll * b};
}

// The part of the acceleration (ax, ay, az: world) it feels: along the body's own upward axis,
// at right angles to the ground. Speeding up or turning on a slope lifts the car too, but along
// the ground, and gives none (Log/82).
__device__ float along_up(float ax, float ay, float az, float c, float s, const BodyPose& p) {
    float ahead = ax * c + ay * s, left = ay * c - ax * s;
    return (az - p.pitch * ahead - p.roll * left)
         / sqrtf(1.0f + p.pitch * p.pitch + p.roll * p.roll);
}

// Smallest gap [m] between the car's underside and the ground; below 0 they touch.
__device__ float underbody_gap(float x, float y, float c, float s, const BodyPose& p,
                               const GroundModel& g) {
    float gap = 1e10f;
    for (int i = 0; i < g.car.n_under; ++i) {
        const UnderbodyPoint& q = g.car.under[i];
        float ground = ground_height(x + q.x * c - q.y * s, y + q.x * s + q.y * c, g);
        gap = fminf(gap, p.z + p.pitch * q.x + p.roll * q.y + q.h - ground);
    }
    return gap;
}

// Ground the car cannot cross: its underside would dig in deeper than it takes. How steep the
// ground is forbids nothing, the slope's weight only makes it dear (Log/96).
__device__ bool impassable(float x, float y, float c, float s, const BodyPose& p,
                           const GroundModel& g) {
    return underbody_gap(x, y, c, s, p, g) < -g.car.max_scrape;
}

// Distance [m] from the car's body, a rectangle vl x vw around x, y, to an obstacle's edge; below
// 0 = they touch. Exact (Log/82): until then nine points of the body stood for it, up to 0.5 m
// too far, and a rock narrower than half the car could pass between them unseen.
// As rl_scenarios.py clearance.
__device__ float body_gap(float x, float y, float c, float s, const Obstacle& o, float vw, float vl) {
    float dx = o.x - x, dy = o.y - y;
    float ahead = fmaxf(fabsf(dx * c + dy * s) - 0.5f * vl, 0.0f);
    float side = fmaxf(fabsf(dy * c - dx * s) - 0.5f * vw, 0.0f);
    return sqrtf(ahead * ahead + side * side) - o.r;
}

__device__ float compute_cbf_cost(
    float x, float y, float yaw, 
    const Obstacle* obstacles, int num_obs,
    float vw, float vl,
    float influence_radius, float cbf_weight, float decay_rate) 
    {
    float total_barrier_cost = 0.0f;
    float c = cosf(yaw);
    float s = sinf(yaw);

    for(int i = 0; i < num_obs; ++i) {
        float h = body_gap(x, y, c, s, obstacles[i], vw, vl);
        if (h <= 0.0f) {
            return 1000000000.0f;   // the body touches the obstacle -> collision
        }
        if (h < influence_radius) {
            total_barrier_cost += cbf_weight * expf(-decay_rate * h);
        }
    }

    return total_barrier_cost;
}

// The barrier's other part, the car's direction (Log/98). In front of an obstacle in the middle of
// the path, turning hardly changes the distance compute_cbf_cost looks at, only braking does, so
// the car stopped there. This part asks whether the car would hit the obstacle if it went on the
// way it is heading. It is the barrier function of the collision cone (C3BF, Thontepu et al.,
// arXiv 2209.11524):
//     h = sqrt(p^2 - R^2) - ahead   [m]
// p = the distance to the obstacle's middle, ahead = its part along the car's heading, R = the
// obstacle's radius + half the car's width + clearance. h < 0: the car would pass closer than R.
// The cost per step is weight * max(-h, 0), the violated CBF condition as Shield-MPPI puts it into
// the cost (Yin et al., RA-L 2023, eq. 17 with alpha = 0): every bit of turning away lowers it.
// All of it along the path: s, d = the car's place on it (d: left +), dyaw = its heading against
// the path's. In a bend, an obstacle that the road turns away from then does not count.
__device__ float compute_direction_cost(
    float s, float d, float dyaw,
    const PathObstacle* obstacles, int num_obs, float vw,
    float clearance, float weight, float range)
    {
    float c = cosf(dyaw), q = sinf(dyaw), sum = 0.0f;
    for (int i = 0; i < num_obs; ++i) {
        float ds = obstacles[i].s - s, dd = obstacles[i].d - d;
        float R = obstacles[i].r + 0.5f * vw + clearance;
        float p2 = ds * ds + dd * dd, ahead = ds * c + dd * q;
        if (ahead <= 0.0f || p2 > range * range) continue;
        sum += fmaxf(ahead - sqrtf(fmaxf(p2 - R * R, 0.0f)), 0.0f);
    }
    return weight * sum;
}

__device__ bool check_collision_gpu(
    float x, float y, float yaw, 
    const Obstacle* obstacles, int num_obs,
    float vw, float vl) {
    float c = cosf(yaw), s = sinf(yaw);
    for(int i = 0; i < num_obs; ++i) {
        if (body_gap(x, y, c, s, obstacles[i], vw, vl) < 0.0f) return true;
    }
    return false;
}

__device__ void get_nearest_waypoint_gpu(
    float x, float y,
    const float* path_points, int path_size,
    int prev_idx,
    float* ref_x, float* ref_y, float* ref_yaw, float* ref_v
) {
    float min_dist_sq = 1e10f;
    int nearest = prev_idx;
    
    // Forward-only search, same as the reference implementation (MizuhoAOKI
    // _get_nearest_waypoint, SEARCH_IDX_LEN=200). An earlier 50-step backward window was
    // dropped: over 2675 logged steps the nearest index never moved backwards, so it only
    // added ~25% search work per rollout step. Re-add it if the car can travel backwards
    // along the path, for example on slopes in the offroad branch.
    int SEARCH_FWD = 200;
    int start_idx = prev_idx > 0 ? prev_idx : 0;
    int end_idx = (prev_idx + SEARCH_FWD < path_size) ? prev_idx + SEARCH_FWD : path_size;

    for(int i = start_idx; i < end_idx; ++i) {
        float px = path_points[i * 4 + 0];
        float py = path_points[i * 4 + 1];
        
        float dx = x - px;
        float dy = y - py;
        float d_sq = dx*dx + dy*dy;
        
        if(d_sq < min_dist_sq) {
            min_dist_sq = d_sq;
            nearest = i;
        }
    }

    *ref_x   = path_points[nearest * 4 + 0];
    *ref_y   = path_points[nearest * 4 + 1];
    *ref_yaw = path_points[nearest * 4 + 2];
    *ref_v   = path_points[nearest * 4 + 3];
}

__global__ void mppi_rollout_kernel(
    const float* initial_state, // [x, y, yaw, v]
    const float* u_prev,        // [steer, accel] x T 
    const float* noise,         // [steer, accel] x K x T 
    const float* ref_path,      
    int path_size,
    const Obstacle* obstacles,  
    int num_obs,
    float* costs,               
    int K, int T, float dt,
    int prev_waypoint_idx,
    float param_exploration,
    float w_x, float w_y, float w_yaw, float w_v,
    float term_w_x, float term_w_y, float term_w_yaw, float term_w_v,
    float param_gamma,
    float inv_sigma_steer, // 1.0 / Sigma[0,0]
    float inv_sigma_accel,  // 1.0 / Sigma[1,1]
    float max_steer, float max_accel, float wheelbase, float ref_point_lr,
    float vehicle_w, float vehicle_l,
    float influence_radius, float cbf_weight, float decay_rate,
    const PathObstacle* on_path, int num_on_path, const float* path_s,
    float direction_weight, float direction_range,
    const GroundModel ground
) {

    int k = blockIdx.x * blockDim.x + threadIdx.x;
    if (k >= K) return; 

    float x = initial_state[0];
    float y = initial_state[1];
    float yaw = initial_state[2];
    float v = initial_state[3];

    float total_cost = 0.0f;

    int exploitation_count = (int)((1.0f - param_exploration) * K);
    bool is_exploration = (k >= exploitation_count);


    int local_waypoint_idx = prev_waypoint_idx;

    // The accelerometer's place and velocity at the start, for the vibration term below.
    const bool on_map = ground.height != nullptr;
    const float gz_gain = ground.car.gz_rate * dt / (1.0f + ground.car.gz_rate * dt);
    GzPoint gz = {0.0f, 0.0f, 0.0f};
    float gz_vx = 0.0f, gz_vy = 0.0f, gz_vz = 0.0f, a_z = 0.0f;
    if (on_map) {
        float c = cosf(yaw), s = sinf(yaw), bx = x - v * c * dt, by = y - v * s * dt;
        GzPoint before = gz_point(bx, by, c, s, body_on_ground(bx, by, c, s, ground), ground);
        gz = gz_point(x, y, c, s, body_on_ground(x, y, c, s, ground), ground);
        gz_vx = (gz.x - before.x) / dt;
        gz_vy = (gz.y - before.y) / dt;
        gz_vz = (gz.z - before.z) / dt;
    }

    for (int t = 0; t < T; ++t) {

        int idx = k * T * 2 + t * 2;
        int u_idx = t * 2;

        float n_steer = noise[idx + 0];
        float n_accel = noise[idx + 1];

        float u_prev_steer = u_prev[u_idx + 0];
        float u_prev_accel = u_prev[u_idx + 1];

        float steer, accel;

        if (is_exploration) {
            // Pure noise (Exploration)
            steer = n_steer;
            accel = n_accel;
        } else {
            // Previous plan + noise (Exploitation)
            steer = u_prev[u_idx + 0] + n_steer;
            accel = u_prev[u_idx + 1] + n_accel;
        }

        if(steer > max_steer) steer = max_steer;
        if(steer < -max_steer) steer = -max_steer;
        if(accel > max_accel) accel = max_accel;
        if(accel < -max_accel) accel = -max_accel;

        // (_F)
        update_state_gpu(&x, &y, &yaw, &v, steer, accel, dt, wheelbase, ref_point_lr);

        // Stage Cost (_c): search while tracking waypoint index along the horizon
        float rx, ry, ryaw, rv;
        {
            // Forward-only 200 (reference-identical); see note in get_nearest_waypoint_gpu.
            float min_d = 1e10f;
            int SFWD = 200;
            int si = local_waypoint_idx > 0 ? local_waypoint_idx : 0;
            int ei = (local_waypoint_idx + SFWD < path_size) ? local_waypoint_idx + SFWD : path_size;
            for (int i = si; i < ei; ++i) {
                float dx = x - ref_path[i*4+0];
                float dy = y - ref_path[i*4+1];
                float d = dx*dx + dy*dy;
                if (d < min_d) { min_d = d; local_waypoint_idx = i; }
            }
            rx   = ref_path[local_waypoint_idx*4+0];
            ry   = ref_path[local_waypoint_idx*4+1];
            ryaw = ref_path[local_waypoint_idx*4+2];
            rv   = ref_path[local_waypoint_idx*4+3];
        }

        float yaw_diff = normalize_angle_diff(yaw - ryaw);

        float stage_cost = w_x*(x-rx)*(x-rx) + 
                        w_y*(y-ry)*(y-ry) + 
                        w_yaw*(yaw_diff)*(yaw_diff) +
                        w_v*(v-rv)*(v-rv);

        // control barrier function (obstacles: HARD - collision / barrier): the distance ...
        stage_cost += compute_cbf_cost(x, y, yaw, obstacles, num_obs, vehicle_w, vehicle_l,
                                       influence_radius, cbf_weight, decay_rate);
        // ... and the direction: does the car head for an obstacle?
        if (num_on_path > 0) {
            float beside = (y - ry) * cosf(ryaw) - (x - rx) * sinf(ryaw);
            stage_cost += compute_direction_cost(path_s[local_waypoint_idx], beside, yaw_diff,
                                                 on_path, num_on_path, vehicle_w,
                                                 influence_radius, direction_weight, direction_range);
        }

        // The ground from the elevation map (Log/78): the car's four wheels stand on it.
        if (on_map) {
            float c = cosf(yaw), s = sinf(yaw);
            BodyPose body = body_on_ground(x, y, c, s, ground);
            // Slope: how steep the car stands, uphill and sideways together (Log/92).
            stage_cost += ground.w_slope * (body.pitch * body.pitch + body.roll * body.roll);
            // Vibration: the vertical acceleration as BeamNG measures it (gz2, a low-passed
            // signal), squared like the RL reward's roughness penalty.
            GzPoint q = gz_point(x, y, c, s, body, ground);
            float vx = (q.x - gz.x) / dt, vy = (q.y - gz.y) / dt, vz = (q.z - gz.z) / dt;
            a_z += gz_gain * (along_up((vx - gz_vx) / dt, (vy - gz_vy) / dt, (vz - gz_vz) / dt,
                                       c, s, body) - a_z);
            gz = q;
            gz_vx = vx;
            gz_vy = vy;
            gz_vz = vz;
            stage_cost += ground.w_vibration * a_z * a_z;
            // The underside digs into the ground: the rollout is dropped, like one that hits an
            // obstacle.
            if (impassable(x, y, c, s, body, ground)) {
                stage_cost += ground.impassable_cost;
            }
        }


        float control_cost = 0.0f;
        if (!is_exploration) {
            control_cost = param_gamma * (
                u_prev_steer * steer * inv_sigma_steer + 
                u_prev_accel * accel * inv_sigma_accel
            );
        }
        
        total_cost += stage_cost + control_cost;
    }

    // Terminal Cost: local_waypoint_idx reflects the position at the end of the horizon
    float rx, ry, ryaw, rv;
    get_nearest_waypoint_gpu(x, y, ref_path, path_size, local_waypoint_idx, &rx, &ry, &ryaw, &rv);

    float term_yaw_diff = normalize_angle_diff(yaw - ryaw);

    float terminal_cost = term_w_x*(x-rx)*(x-rx) + 
                        term_w_y*(y-ry)*(y-ry) + 
                        term_w_yaw*(term_yaw_diff)*(term_yaw_diff) +
                        term_w_v*(v-rv)*(v-rv);
                        
    if(check_collision_gpu(x, y, yaw, obstacles, num_obs, vehicle_w, vehicle_l)) {
        terminal_cost += 1000000000.0f;
    }

    total_cost += terminal_cost;

    costs[k] = total_cost;
}



// The obstacles on the stretch of path ahead, each at its nearest path point there, for
// compute_direction_cost. path_s[i] = the path's length up to its point i. The stretch: the next
// 300 path points (30-47 m), far beyond the horizon. An obstacle whose nearest point is the
// stretch's first one is beside the car or behind it, one at the last point further on: neither
// counts.
static std::vector<PathObstacle> place_on_path(
    const Obstacle* obstacles, int num_obs,
    const float* path, int path_size, const float* path_s, int prev_idx)
{
    const int first = prev_idx > 0 ? prev_idx : 0;
    const int last = (first + 300 < path_size ? first + 300 : path_size) - 1;
    std::vector<PathObstacle> out;
    for (int i = 0; i < num_obs; ++i) {
        const Obstacle& o = obstacles[i];
        int nearest = first;
        float min_d = 1e30f;
        for (int j = first; j <= last; ++j) {
            float dx = o.x - path[j * 4 + 0], dy = o.y - path[j * 4 + 1], d = dx * dx + dy * dy;
            if (d < min_d) { min_d = d; nearest = j; }
        }
        if (nearest == first || nearest == last) continue;
        const float* p = path + nearest * 4;
        out.push_back({path_s[nearest], (o.y - p[1]) * cosf(p[2]) - (o.x - p[0]) * sinf(p[2]), o.r});
    }
    return out;
}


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
) {
    float *d_state, *d_u, *d_noise, *d_path, *d_costs;
    Obstacle *d_obs;

    cudaMalloc(&d_state, 4 * sizeof(float));
    cudaMalloc(&d_u, T * 2 * sizeof(float));
    cudaMalloc(&d_noise, K * T * 2 * sizeof(float));
    cudaMalloc(&d_path, path_size * 4 * sizeof(float));
    cudaMalloc(&d_costs, K * sizeof(float));
    cudaMalloc(&d_obs, num_obs * sizeof(Obstacle));

    cudaMemcpy(d_state, h_initial_state, 4 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_u, h_u_prev, T * 2 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_noise, h_noise, K * T * 2 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_path, h_ref_path, path_size * 4 * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_obs, h_obstacles, num_obs * sizeof(Obstacle), cudaMemcpyHostToDevice);

    // The obstacles along the path, for the barrier's direction part
    std::vector<float> h_path_s(path_size, 0.0f);
    for (int i = 1; i < path_size; ++i) {
        const float* p = h_ref_path + i * 4;
        h_path_s[i] = h_path_s[i - 1] + hypotf(p[0] - p[-4], p[1] - p[-3]);
    }
    const std::vector<PathObstacle> h_on_path =
        place_on_path(h_obstacles, num_obs, h_ref_path, path_size, h_path_s.data(), prev_idx);
    const int num_on_path = (int)h_on_path.size();
    float *d_path_s = nullptr;
    PathObstacle *d_on_path = nullptr;                      // stays so if there is none ahead
    cudaMalloc(&d_path_s, path_size * sizeof(float));
    cudaMalloc(&d_on_path, num_on_path * sizeof(PathObstacle));
    cudaMemcpy(d_path_s, h_path_s.data(), path_size * sizeof(float), cudaMemcpyHostToDevice);
    cudaMemcpy(d_on_path, h_on_path.data(), num_on_path * sizeof(PathObstacle), cudaMemcpyHostToDevice);

    // Elevation map: optional; without it, or with all of its costs 0, the ground is flat.
    GroundModel ground = *h_ground;
    float *d_height = nullptr;
    const int height_cells = ground.rows * ground.cols;
    if (ground.height != nullptr && ground.rows > 1 && ground.cols > 1 &&
        (ground.w_vibration > 0.0f || ground.w_slope > 0.0f || ground.impassable_cost > 0.0f)) {
        cudaMalloc(&d_height, height_cells * sizeof(float));
        cudaMemcpy(d_height, ground.height, height_cells * sizeof(float), cudaMemcpyHostToDevice);
    }
    ground.height = d_height;

    int threadsPerBlock = mppi_block_size();
    int blocksPerGrid = (K + threadsPerBlock - 1) / threadsPerBlock;
    
    float final_w = vehicle_w_param * safety_margin;
    float final_l = vehicle_l_param * safety_margin;


    mppi_rollout_kernel<<<blocksPerGrid, threadsPerBlock>>>(
        d_state, d_u, d_noise, d_path, path_size, d_obs, num_obs, d_costs,
        K, T, dt, prev_idx, param_exploration,
        w_x, w_y, w_yaw, w_v,
        term_w_x, term_w_y, term_w_yaw, term_w_v,
        param_gamma, inv_sigma_steer, inv_sigma_accel,
        max_steer, max_accel, wheelbase, ref_point_lr,
        final_w, final_l,
        influence_radius_param, cbf_weight_param, decay_rate_param,
        d_on_path, num_on_path, d_path_s, direction_weight_param, direction_range_param,
        ground
    );


    cudaDeviceSynchronize();

    cudaMemcpy(h_costs, d_costs, K * sizeof(float), cudaMemcpyDeviceToHost);

    cudaFree(d_state); cudaFree(d_u); cudaFree(d_noise);
    cudaFree(d_path); cudaFree(d_costs); cudaFree(d_obs);
    cudaFree(d_path_s); cudaFree(d_on_path);
    if (d_height) cudaFree(d_height);
}