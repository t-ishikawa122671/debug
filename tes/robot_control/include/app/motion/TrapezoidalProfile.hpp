#ifndef APP_MOTION_TRAPEZOIDAL_PROFILE_HPP
#define APP_MOTION_TRAPEZOIDAL_PROFILE_HPP

#include "app/motion/IVelocityProfile.hpp"

namespace robot_control::app::motion {

class TrapezoidalProfile : public IVelocityProfile {
public:
    void Config(double distance, double max_vel, double acc_time, 
                double start_vel = 0.0, double end_vel = 0.0) override;
    ProfileState GetState(double t) const override;
    double GetDuration() const override;

private:
    double dist = 0.0;
    double duration = 0.0;
    
    // 区間パラメータ
    double t_acc = 0.0;   // 加速終了時刻
    double t_dec = 0.0;   // 減速開始時刻
    double v_start = 0.0; // 初速
    double v_cruise = 0.0;// 巡航速度
    double v_end = 0.0;   // 終速
    
    double acc = 0.0;     // 加速度 (絶対値)
    double dec = 0.0;     // 減速度 (絶対値)
    
    // 内部計算用: 各区間の開始位置
    double x_acc_end = 0.0;
    double x_dec_start = 0.0;

    double scale = 1.0;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_TRAPEZOIDAL_PROFILE_HPP