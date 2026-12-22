#ifndef MID_GPIO_MANAGER_HPP
#define MID_GPIO_MANAGER_HPP

#include "MmioGpio/include/GpioDriver.hpp"
#include <mutex>
#include <atomic>

namespace robot_control::mid {

class GpioManager {
public:
    static GpioManager& Instance() {
        static GpioManager instance;
        return instance;
    }

    // アプリケーション起動時に1回だけ呼ぶ (RobotControl::Initialize内など)
    MmioGpio::Result Initialize() {
        std::lock_guard<std::mutex> lock(mutex_);
        if (is_initialized_.load()) return MmioGpio::Result::SUCCESS;

        auto res = driver_.Initialize();
        if (res == MmioGpio::Result::SUCCESS) {
            is_initialized_.store(true);
        }
        return res;
    }

    // アプリケーション終了時に呼ぶ
    void Finalize() {
        std::lock_guard<std::mutex> lock(mutex_);
        driver_.Close();
        is_initialized_.store(false);
    }

    // 実際のドライバ操作用
    MmioGpio::GpioDriver& Driver() { return driver_; }

    bool IsInitialized() const {
        return is_initialized_.load();
    }

    // SetMode等の Read-Modify-Write を伴う操作の競合を防ぐためのMutex
    std::mutex& Mutex() { return mutex_; }

private:
    GpioManager() = default;
    ~GpioManager() { Finalize(); }

    MmioGpio::GpioDriver driver_;
    std::mutex mutex_;

    std::atomic<bool> is_initialized_{false};
};

} // namespace robot_control::mid

#endif // MID_GPIO_MANAGER_HPP