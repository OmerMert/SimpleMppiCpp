#ifndef UDP_H
#define UDP_H

#pragma once

#define WIN32_LEAN_AND_MEAN
#include <iostream>
#include <winsock2.h>
#include <ws2tcpip.h>
#include <cstdint>

// ---- Packet structures (must be byte-identical to the Python side) ----
// We use pragma pack(1) to guarantee the byte layout.
#pragma pack(push, 1)

// C++ -> Python (control command sent to BeamNG)
// Python struct format: "ddddi" (4 doubles + 1 int32) = 36 bytes
struct ControlPacket {
    double time;
    double steer;        // radians, [-max_steer, +max_steer]
    double accel;        // m/s^2, negative = braking request
    double solve_ms;     // MPPI calc_control_input compute time [ms] (benchmark metric)
    int32_t reset;       // 0 = continue, 1 = reset scenario
};

// Python -> C++ (real vehicle state from BeamNG)
// Python struct format: "dddddi" (5 doubles + 1 int32) = 44 bytes
struct StatePacket {
    double time;
    double x;
    double y;
    double yaw;          // radians, world frame
    double v;            // forward speed (m/s)
    int32_t valid;       // 0 = not ready yet, 1 = usable
};

// Python -> C++ (state plus the six cost weights, sent by the RL environment)
// Python struct format: "dddddii6d" = 96 bytes. A plain StatePacket keeps the current
// weights, so the bridge drives with config.json's.
constexpr int N_WEIGHTS = 6;
struct StateWeightsPacket {
    double time;
    double x;
    double y;
    double yaw;
    double v;
    int32_t valid;
    int32_t pad;
    double w[N_WEIGHTS];      // the obstacles' barrier (CBF), vibration, slope, and the tracking
                              // of position (x and y), yaw and speed: rl_task.py W_NAMES
};

// Python -> C++ (load a new scenario and restart the controller, server mode only)
// Python struct format: "ii256s" = 264 bytes. Answered with a ControlPacket, reset = 2.
constexpr int32_t RESET_MAGIC = 0x31545352;   // "RST1"
struct ResetPacket {
    int32_t magic;
    int32_t pad;
    char scenario_dir[256];   // NUL-terminated; holds scenario.json
};

#pragma pack(pop)

// One received datagram, sorted by kind. Packets are told apart by size (44 / 96 / 264).
struct IncomingPacket {
    enum Kind { NONE, STATE, RESET } kind = NONE;
    StatePacket state{};
    bool has_weights = false;     // true only for a StateWeightsPacket
    double w[N_WEIGHTS] = {};
    char scenario_dir[256] = {0};
};

// ---- Functions ----

// Basic UDP setup
bool setupUDPSender(SOCKET& outSocket, sockaddr_in& outDestAddr,
                    int listenPort, int sendPort);

// C++ -> Python: send a control command to BeamNG
void sendControlPacket(SOCKET sock, const sockaddr_in& destAddr,
                       const ControlPacket& pkt);

// Blocking wait for StatePacket. timeout_ms=0 -> wait indefinitely.
// Returns: true = packet received, false = timeout
bool receiveStatePacket(SOCKET sock, StatePacket& outPkt, int timeout_ms);

// Waits for a StatePacket, StateWeightsPacket or ResetPacket. timeout_ms=0 -> wait
// indefinitely. Returns false on timeout or on a packet of unknown size.
bool receiveIncoming(SOCKET sock, IncomingPacket& out, int timeout_ms);

void cleanupUDPSender(SOCKET sock);

#endif // UDP_H
