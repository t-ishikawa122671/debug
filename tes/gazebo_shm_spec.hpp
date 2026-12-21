#ifndef GAZEBO_SHM_SPEC_HPP
#define GAZEBO_SHM_SPEC_HPP

// =================================================================
// Gazebo simulation shared-memory layout
//
// Segment owner : robot_control (GazeboComm creates / zeroes / unlinks it)
// Attaches only : external ROS 2 node (Gazebo bridge)
//
// Each side writes only its own block (no locks). Command/State blocks use
// a seqlock counter `seq`:
//   writer : seq = odd -> write data -> seq = even
//   reader : read seq (must be even) -> copy -> re-read seq, retry if changed
//
// Units are SI: [rad], [rad/s]. Plain POD structs so a non-C++ node can map them.
// =================================================================

#include <cstdint>
#include <atomic>

// POSIX shm name (shm_open requires a leading '/'). File: /dev/shm/MicroArmGazeboSHM
constexpr const char* GZ_SHM_NAME = "/MicroArmGazeboSHM";
constexpr uint32_t GZ_SHM_MAGIC   = 0x475A4D41; // 'AMZG'
constexpr uint32_t GZ_SHM_VERSION = 1;
constexpr int      GZ_NUM_JOINTS  = 6;

// [Header] created by robot_control; node updates `ready` and `heartbeat`
struct alignas(64) GzHeader {
    std::atomic<uint32_t> magic;       // GZ_SHM_MAGIC (written last by the creator)
    std::atomic<uint32_t> version;     // GZ_SHM_VERSION
    std::atomic<uint32_t> ready;       // node: 1 = node attached and running
    uint32_t              num_joints;  // GZ_NUM_JOINTS
    std::atomic<uint64_t> heartbeat;   // node: incremented every node loop
};

// [Command] written by robot_control (GazeboComm)
struct alignas(64) GzCommandBlock {
    std::atomic<uint64_t> seq;
    double  goal_pos[GZ_NUM_JOINTS];       // [rad]
    double  goal_vel[GZ_NUM_JOINTS];       // [rad/s]
    uint8_t torque_enable[GZ_NUM_JOINTS];  // 0/1
};

// [State] written by the ROS 2 node
struct alignas(64) GzStateBlock {
    std::atomic<uint64_t> seq;
    double pos[GZ_NUM_JOINTS];     // [rad]
    double vel[GZ_NUM_JOINTS];     // [rad/s]
    double effort[GZ_NUM_JOINTS];  // joint effort / current (node-defined, optional)
};

struct GzShmLayout {
    GzHeader       header;
    GzCommandBlock command;
    GzStateBlock   state;
};

#endif // GAZEBO_SHM_SPEC_HPP
