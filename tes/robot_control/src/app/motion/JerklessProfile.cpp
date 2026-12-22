#include "app/motion/JerklessProfile.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

namespace robot_control::app::motion {

void JerklessProfile::SetJerkTime(double jerk_time_s) {
    reqJerkTime = std::max(0.0, jerk_time_s);
}

void JerklessProfile::Config(double distance, double max_vel, double acc_time, 
                             double start_vel, double end_vel) 
{
    dist = std::abs(distance);
    scale = (dist > 1e-9) ? (1.0 / dist) : 0.0;

    if (dist < 1e-9) {
        duration = 0.0;
        return;
    }

    // [案A] 非ゼロ発進/停止の場合は安全で安定した台形制御へフォールバック
    if (std::abs(start_vel) > 1e-9 || std::abs(end_vel) > 1e-9) {
        useFallback = true;
        fallbackProfile.Config(distance, max_vel, acc_time, start_vel, end_vel);
        duration = fallbackProfile.GetDuration();
        std::cout << "  [Jerkless] Fallback to Trapezoidal (start_vel or end_vel != 0)" << std::endl;
        return;
    }

    useFallback = false;
    double v_max = std::abs(max_vel);

    if (v_max < 1e-9 || acc_time < 1e-9) {
        duration = 0.0;
        return;
    }

    // 元コード (JointPosController.cpp) に準拠したフェーズ計算
    bool needCruising = (dist >= acc_time * v_max);
    
    if (needCruising) {
        // 巡航あり
        t_acc = acc_time;
        double cruise_time = (dist - acc_time * v_max) / v_max;
        duration = t_acc * 2.0 + cruise_time;
        
        t_jerk = (t_acc < 2.0 * reqJerkTime) ? (t_acc / 2.0) : reqJerkTime;
        v_cruise = v_max;
    } else {
        // 巡航なし (距離が小さく最高速度に達しない)
        t_acc = std::sqrt(acc_time * dist / v_max);
        duration = 2.0 * t_acc;
        
        t_jerk = (t_acc < 2.0 * reqJerkTime) ? (t_acc / 2.0) : reqJerkTime;
        v_cruise = (t_acc > 1e-9) ? (dist / t_acc) : 0.0;
    }

    // ジャーク算出 (ゼロ除算ガード)
    if (t_jerk > 1e-9 && (t_acc - t_jerk) > 1e-9) {
        jerk = v_cruise / (t_jerk * (t_acc - t_jerk));
    } else {
        jerk = 0.0; // 極小の場合は瞬時移動扱い
    }

    // --- 7つのフェーズの境界時間を計算 ---
    t1 = t_jerk;
    t2 = t_acc - t_jerk;
    t3 = t_acc;
    t4 = std::max(t3, duration - t_acc); // 巡航なし時は t3 と同じになるようガード
    t5 = duration - t_acc + t_jerk;
    t6 = duration - t_jerk;
    t7 = duration;

    // --- 積分による各フェーズ終了時の状態(v, s)を事前計算 ---
    double a_max = jerk * t1; // 最大加速度

    // Phase 1 (加速増)
    v1 = 0.5 * jerk * t1 * t1;
    s1 = (jerk * t1 * t1 * t1) / 6.0;

    // Phase 2 (等加速)
    double dt2 = t2 - t1;
    v2 = v1 + a_max * dt2;
    s2 = s1 + v1 * dt2 + 0.5 * a_max * dt2 * dt2;

    // Phase 3 (加速減)
    double dt3 = t3 - t2;
    v3 = v2 + a_max * dt3 - 0.5 * jerk * dt3 * dt3; // 本来は v_cruise に一致する
    s3 = s2 + v2 * dt3 + 0.5 * a_max * dt3 * dt3 - (jerk * dt3 * dt3 * dt3) / 6.0;

    // Phase 4 (等速巡航)
    double dt4 = t4 - t3;
    v4 = v3;
    s4 = s3 + v3 * dt4;

    // Phase 5 (減速増)
    double dt5 = t5 - t4;
    v5 = v4 - 0.5 * jerk * dt5 * dt5;
    s5 = s4 + v4 * dt5 - (jerk * dt5 * dt5 * dt5) / 6.0;

    // Phase 6 (等減速)
    double dt6 = t6 - t5;
    v6 = v5 - a_max * dt6;
    s6 = s5 + v5 * dt6 - 0.5 * a_max * dt6 * dt6;

    // Phase 7 (減速減)
    double dt7 = t7 - t6;
    v7 = v6 - a_max * dt7 + 0.5 * jerk * dt7 * dt7; // 本来は 0 に一致する
    s7 = s6 + v6 * dt7 - 0.5 * a_max * dt7 * dt7 + (jerk * dt7 * dt7 * dt7) / 6.0;

    std::cout << "  [JerklessProfile] Duration: " << duration 
              << ", V_cruise: " << v_cruise 
              << ", Jerk: " << jerk << std::endl;
}

ProfileState JerklessProfile::GetState(double t) const {
    if (dist < 1e-9) return {1.0, 0.0, 0.0};
    if (useFallback) return fallbackProfile.GetState(t);
    
    if (t < 0) return {0.0, 0.0, 0.0};
    if (t >= duration) return {1.0, 0.0, 0.0};

    double x = 0.0, v = 0.0, a = 0.0;
    double a_max = jerk * t_jerk;

    if (t <= t1) {
        // Phase 1: 加速増
        a = jerk * t;
        v = 0.5 * jerk * t * t;
        x = (jerk * t * t * t) / 6.0;
    } 
    else if (t <= t2) {
        // Phase 2: 等加速
        double dt = t - t1;
        a = a_max;
        v = v1 + a_max * dt;
        x = s1 + v1 * dt + 0.5 * a_max * dt * dt;
    }
    else if (t <= t3) {
        // Phase 3: 加速減
        double dt = t - t2;
        a = a_max - jerk * dt;
        v = v2 + a_max * dt - 0.5 * jerk * dt * dt;
        x = s2 + v2 * dt + 0.5 * a_max * dt * dt - (jerk * dt * dt * dt) / 6.0;
    }
    else if (t <= t4) {
        // Phase 4: 等速巡航
        double dt = t - t3;
        a = 0.0;
        v = v_cruise;
        x = s3 + v_cruise * dt;
    }
    else if (t <= t5) {
        // Phase 5: 減速増 (加速度は負)
        double dt = t - t4;
        a = -jerk * dt;
        v = v4 - 0.5 * jerk * dt * dt;
        x = s4 + v4 * dt - (jerk * dt * dt * dt) / 6.0;
    }
    else if (t <= t6) {
        // Phase 6: 等減速
        double dt = t - t5;
        a = -a_max;
        v = v5 - a_max * dt;
        x = s5 + v5 * dt - 0.5 * a_max * dt * dt;
    }
    else {
        // Phase 7: 減速減
        double dt = t - t6;
        a = -a_max + jerk * dt;
        v = v6 - a_max * dt + 0.5 * jerk * dt * dt;
        x = s6 + v6 * dt - 0.5 * a_max * dt * dt + (jerk * dt * dt * dt) / 6.0;
    }

    // 正規化して返す (距離1.0あたりの割合にスケーリング)
    return { x * scale, v * scale, a * scale };
}

double JerklessProfile::GetDuration() const {
    return duration;
}

} // namespace robot_control::app::motion