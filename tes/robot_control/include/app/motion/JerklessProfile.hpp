#ifndef APP_MOTION_JERKLESS_PROFILE_HPP
#define APP_MOTION_JERKLESS_PROFILE_HPP

#include "app/motion/IVelocityProfile.hpp"
#include "app/motion/TrapezoidalProfile.hpp"

namespace robot_control::app::motion {

class JerklessProfile : public IVelocityProfile {
public:
    JerklessProfile() = default;
    ~JerklessProfile() override = default;

    /**
     * @brief ジャーク時間（S字加減速の滑らかさ）を設定する独自のSetter
     * @param jerk_time_s ジャーク時間 [s]
     */
    void SetJerkTime(double jerk_time_s);

    void Config(double distance, double max_vel, double acc_time, 
                double start_vel = 0.0, double end_vel = 0.0) override;

    ProfileState GetState(double t) const override;
    double GetDuration() const override;

private:
    double reqJerkTime = 0.075; // デフォルトのジャーク時間 (j_jerkt)

    // スケーリング用 (距離で正規化)
    double dist = 0.0;
    double scale = 1.0;

    // プロファイル結果
    double duration = 0.0;
    double v_cruise = 0.0;
    double jerk = 0.0;

    // フェーズ境界時刻
    double t_acc = 0.0;
    double t_jerk = 0.0;
    double t1, t2, t3, t4, t5, t6, t7;

    // 各フェーズの開始状態 (速度・位置の積分結果キャッシュ)
    double v1, v2, v3, v4, v5, v6, v7;
    double s1, s2, s3, s4, s5, s6, s7;

    // フォールバック制御
    bool useFallback = false;
    TrapezoidalProfile fallbackProfile;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_JERKLESS_PROFILE_HPP