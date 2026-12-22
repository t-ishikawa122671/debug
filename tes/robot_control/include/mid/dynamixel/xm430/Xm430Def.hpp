#ifndef MID_DYNAMIXEL_XM430_DEF_HPP
#define MID_DYNAMIXEL_XM430_DEF_HPP

#include <cstdint>

namespace robot_control::mid::dynamixel::xm430 {

// --- Control Table Address (XM430-W210 / W350) ---
namespace Addr {
    constexpr uint16_t TorqueEnable         = 64;  // 1 byte
    constexpr uint16_t HardwareErrorStatus  = 70;  // 1 byte
    constexpr uint16_t GoalVelocity         = 104; // 4 bytes
    constexpr uint16_t ProfileAcceleration  = 108; // 4 bytes
    constexpr uint16_t ProfileVelocity      = 112; // 4 bytes
    constexpr uint16_t GoalPosition         = 116; // 4 bytes

    constexpr uint16_t PresentCurrent       = 126; // 2 bytes
    constexpr uint16_t PresentVelocity      = 128; // 4 bytes
    constexpr uint16_t PresentPosition      = 132; // 4 bytes
    constexpr uint16_t PresentInputVoltage  = 144; // 2 bytes
    constexpr uint16_t PresentTemperature   = 146; // 1 byte
}

// --- Conversion Factors (XM430) ---
// Position: 0 ~ 4095 (1 revolution)
constexpr double PulsePerRev = 4096.0;
constexpr int32_t CenterPulse = 2048;

// Velocity: 1 unit = 0.229 rpm
constexpr double VelUnitRpm  = 0.229; 

// Acceleration: 1 unit = 214.577 rev/min^2
constexpr double AccUnitRM2 = 214.577;

// Current: 1 unit = 2.69 mA
constexpr double CurrUnitMa = 2.69;

// Math Constants
#ifndef PI
constexpr double PI = 3.14159265358979323846;
#endif

// Converters
constexpr double RpmToRads = 2.0 * PI / 60.0;
constexpr double RadsToRpm = 60.0 / (2.0 * PI);

} // namespace robot_control::mid::dynamixel::xm430

#endif // MID_DYNAMIXEL_XM430_DEF_HPP