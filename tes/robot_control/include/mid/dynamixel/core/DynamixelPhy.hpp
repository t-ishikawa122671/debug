#ifndef MID_DYNAMIXEL_CORE_PHY_HPP
#define MID_DYNAMIXEL_CORE_PHY_HPP

#include <vector>
#include <cstdint>
#include "MmioSerial/include/UartDriver.hpp"

namespace robot_control::mid::dynamixel::core {

class DynamixelPhy {
public:
    DynamixelPhy();
    ~DynamixelPhy();

    bool Initialize(MmioSerial::UartPort port, uint32_t baudrate, int dir_pin);
    void Finalize();

    bool SendPacket(const std::vector<uint8_t>& packet);
    int ReceivePacket(std::vector<uint8_t>& buffer, size_t expected_len);
    
    void FlushRx();

private:
    // --- Private Members (キャメルケース、_なし) ---
    MmioSerial::UartDriver uart;
    
    int dirPin;
    bool isInitialized;
};

} // namespace robot_control::mid::dynamixel::core

#endif // MID_DYNAMIXEL_CORE_PHY_HPP