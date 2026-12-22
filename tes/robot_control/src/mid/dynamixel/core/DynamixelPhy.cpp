#include "mid/dynamixel/core/DynamixelPhy.hpp"
#include "mid/GpioManager.hpp"
#include <thread>
#include <chrono>

namespace robot_control::mid::dynamixel::core {

DynamixelPhy::DynamixelPhy() : dirPin(-1), isInitialized(false) {}

DynamixelPhy::~DynamixelPhy() {
    Finalize();
}

bool DynamixelPhy::Initialize(MmioSerial::UartPort port, uint32_t baudrate, int dir_pin) {
    if (isInitialized) return true;

    if (!mid::GpioManager::Instance().IsInitialized()) {
        // RS485の送受信切り替えピンが操作できないため、Phy層の初期化を失敗させる
        return false; 
    }
    
    dirPin = dir_pin;

    auto& gpio = mid::GpioManager::Instance().Driver();
    {
        // 競合防止ロックをかけてピンのモードを設定
        std::lock_guard<std::mutex> lock(mid::GpioManager::Instance().Mutex());
        gpio.SetMode(dirPin, MmioGpio::PinMode::Output);
    }
    gpio.Write(dirPin, MmioGpio::PinLevel::Low);

    if (uart.Initialize(port, baudrate, 10000, true) != MmioSerial::Result::SUCCESS) {
        return false;
    }

    isInitialized = true;
    return true;
}

void DynamixelPhy::Finalize() {
    if (isInitialized) {
        uart.Close();
        isInitialized = false;
    }
}

bool DynamixelPhy::SendPacket(const std::vector<uint8_t>& packet) {
    if (!isInitialized) return false;

    auto& gpio = mid::GpioManager::Instance().Driver();
    gpio.Write(dirPin, MmioGpio::PinLevel::High);
    
    for (volatile int i = 0; i < 100; ++i) {}

    MmioSerial::Result res = uart.Write(packet);

    while (uart.IsTxBusy()) {
        asm volatile("nop");
    }

    gpio.Write(dirPin, MmioGpio::PinLevel::Low);

    return (res == MmioSerial::Result::SUCCESS);
}

int DynamixelPhy::ReceivePacket(std::vector<uint8_t>& buffer, size_t expected_len) {
    if (!isInitialized) return -1;
    return uart.Read(buffer, expected_len);
}

void DynamixelPhy::FlushRx() {
    if (!isInitialized) return;
    uart.Flush();
}

} // namespace robot_control::mid::dynamixel::core