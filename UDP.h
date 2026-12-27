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

// Python -> C++ (state plus cost weights, sent by the RL environment)
// Python struct format: "dddddii8d" = 112 bytes (80 bytes with 4 weights until Log/60).
// A plain StatePacket keeps the current weights, so the bridge's 44-byte packets behave
// exactly as before.
struct StateWeightsPacket {
    double time;
    double x;
    double y;
    double yaw;
    double v;
    int32_t valid;
    int32_t n_weights;   // how many entries of w are meaningful
    double w[8];         // [obstacle/step layer, roughness layer, tracking: position (x and y),
                         //  yaw, speed (Log/60; stage = terminal), vibration on the elevation
                         //  map (Log/78), obstacles' barrier (Log/79), unused]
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

// One received datagram, sorted by kind. Packets are told apart by size (44 / 112 / 264).
struct IncomingPacket {
    enum Kind { NONE, STATE, RESET } kind = NONE;
    StatePacket state{};
    int n_weights = 0;            // > 0 only for a StateWeightsPacket
    double w[8] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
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
