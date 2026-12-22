#ifndef MID_DYNAMIXEL_CORE_PROTOCOL_HPP
#define MID_DYNAMIXEL_CORE_PROTOCOL_HPP

#include <cstdint>

namespace robot_control::mid::dynamixel::core {

// --- Protocol 2.0 Constants ---
constexpr uint8_t Header0 = 0xFF;
constexpr uint8_t Header1 = 0xFF;
constexpr uint8_t Header2 = 0xFD;
constexpr uint8_t Header3 = 0x00;
constexpr uint8_t BroadcastId = 0xFE;

// --- Instructions ---
constexpr uint8_t InstPing      = 0x01;
constexpr uint8_t InstRead      = 0x02;
constexpr uint8_t InstWrite     = 0x03;
constexpr uint8_t InstSyncRead  = 0x82;
constexpr uint8_t InstSyncWrite = 0x83;
constexpr uint8_t InstStatus    = 0x55;

} // namespace robot_control::mid::dynamixel::core

#endif // MID_DYNAMIXEL_CORE_PROTOCOL_HPP