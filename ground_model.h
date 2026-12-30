#ifndef GROUND_MODEL_H
#define GROUND_MODEL_H

#pragma once

// The ground and the car on it as the rollouts see them (Log/78). Plain data, shared by
// MPPIController and mppi_core.cu.

// A point of the car's underside: x metres ahead and y metres left of the state point (the
// middle of the car), h metres above the ground when the car stands on flat ground.
struct UnderbodyPoint {
    float x, y, h;
};

constexpr int MAX_UNDERBODY = 24;

// The car, measured with BeamNG's etk800; the numbers are in config.json CAR_ON_GROUND.
struct CarOnGround {
    // The wheels: the axles' distance ahead of the state point (rear < 0), half the track.
    float axle_front = 0.0f, axle_rear = 0.0f, half_track = 0.0f;
    int n_under = 0;
    UnderbodyPoint under[MAX_UNDERBODY] = {};

    // What it cannot do: dig its underside deeper than max_scrape [m] into the ground, climb
    // steeper than max_climb or lean more than max_roll (both as slopes, m per m).
    float max_scrape = 0.0f, max_climb = 0.0f, max_roll = 0.0f;

    // BeamNG's accelerometer (gz2): where it sits, metres ahead and left of the state point,
    // and the rate [1/s] of the low-pass filter on its signal.
    float gz_x = 0.0f, gz_y = 0.0f, gz_rate = 0.0f;
};

struct GroundModel {
    // The elevation map: heights [m] at the corners of a square grid, the same corners as
    // BeamNG's terrain. height[r * cols + c] is the ground at (x_min + c * res,
    // y_min + r * res). nullptr = no map: flat ground, the terms below are off.
    const float* height = nullptr;
    int rows = 0, cols = 0;
    float res = 1.0f, x_min = 0.0f, y_min = 0.0f;

    CarOnGround car;

    float w_vibration = 0.0f;       // cost per step: w_vibration * a_z^2
    float w_slope = 0.0f;           // cost per step: w_slope * (pitch^2 + roll^2), in m per m
    float impassable_cost = 0.0f;   // cost per step on ground the car cannot cross
};

#endif // GROUND_MODEL_H
