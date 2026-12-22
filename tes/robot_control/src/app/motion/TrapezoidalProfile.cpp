#include "app/motion/TrapezoidalProfile.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

namespace robot_control::app::motion {

void TrapezoidalProfile::Config(double distance, double max_vel, double acc_time, 
                                double start_vel, double end_vel) 
{
    dist = std::abs(distance);
    
    // 正規化係数 (距離0ならscale0)
    scale = (dist > 1e-9) ? (1.0 / dist) : 0.0;

    if (dist < 1e-9) {
        duration = 0.0;
        return;
    }

    double v_max = std::abs(max_vel);
    v_start = std::abs(start_vel); // 方向はdistで正規化済みとみなす
    v_end = std::abs(end_vel);

    // 加速度の計算 (v_maxまでacc_timeで到達するレート)
    // acc = v_max / acc_time  (厳密には v_max - 0 ですが、傾きとして定義)
    double a_req = (acc_time > 1e-9) ? (v_max / acc_time) : 0.0;
    if (a_req < 1e-9) {
        // 加速度0なら等速移動とみなす等の処理が必要だが、ここでは瞬時移動
        duration = 0.0;
        return;
    }
    
    acc = a_req;
    dec = a_req; // 減速も同じレートとする

    // 1. 巡航速度 v_cruise に到達可能かチェック
    // 加速区間の距離: (v_max^2 - v_start^2) / (2*a)
    // 減速区間の距離: (v_max^2 - v_end^2) / (2*d)
    double dist_acc = (v_max*v_max - v_start*v_start) / (2.0 * acc);
    double dist_dec = (v_max*v_max - v_end*v_end) / (2.0 * dec);
    
    // dist_acc や dist_dec が負になる場合（初速 > 最高速）の処理も数式通りでOK

    if (dist_acc + dist_dec <= dist) {
        // 台形 (巡航あり)
        v_cruise = v_max;
    } else {
        // 三角 (巡航なし) - 最高速度まで達しない
        // dist = (v_peak^2 - v_start^2)/2a + (v_peak^2 - v_end^2)/2a
        // 2a * dist = 2 * v_peak^2 - v_start^2 - v_end^2
        // v_peak = sqrt( a*dist + (v_start^2 + v_end^2)/2 )
        double v_sq = acc * dist + 0.5 * (v_start*v_start + v_end*v_end);
        v_cruise = std::sqrt(v_sq);
    }

    // 時間計算
    // t_acc = (v_cruise - v_start) / a
    // t_dec = (v_cruise - v_end) / a
    // cruise_dist = dist - dist_acc - dist_dec
    // t_cruise = cruise_dist / v_cruise
    
    double t1 = (v_cruise - v_start) / acc;
    double t3 = (v_cruise - v_end) / dec;
    
    // 加速・減速距離の再計算
    double d1 = (v_cruise + v_start) * t1 * 0.5;
    double d3 = (v_cruise + v_end) * t3 * 0.5;
    double d2 = dist - d1 - d3;
    
    double t2 = 0.0;
    if (v_cruise > 1e-9) {
        t2 = d2 / v_cruise;
    }

    t_acc = t1;
    t_dec = t1 + t2;
    duration = t1 + t2 + t3;
    
    x_acc_end = d1;
    x_dec_start = d1 + d2;

    // --- [LOG] プロファイル詳細 ---
    std::cout << "  [Profile] T_acc=" << t_acc 
              << ", T_dec=" << (t_dec - t_acc) 
              << ", T_cruise=" << (duration - t_dec) 
              << ", V_cruise=" << v_cruise << std::endl;
}

ProfileState TrapezoidalProfile::GetState(double t) const {
    if (dist < 1e-9) return {1.0, 0.0, 0.0};
    if (t >= duration) return {1.0, v_end * scale, 0.0};
    if (t < 0) return {0.0, v_start * scale, 0.0};

    double x = 0.0;
    double v = 0.0;
    double a = 0.0;

    if (t < t_acc) {
        // 加速区間: v = v0 + at, x = v0t + 0.5at^2
        v = v_start + acc * t;
        x = v_start * t + 0.5 * acc * t * t;
        a = acc;
    } else if (t < t_dec) {
        // 巡航区間
        double dt = t - t_acc;
        v = v_cruise;
        x = x_acc_end + v_cruise * dt;
        a = 0.0;
    } else {
        // 減速区間
        double dt = t - t_dec;
        // v = vc - at
        v = v_cruise - dec * dt;
        x = x_dec_start + v_cruise * dt - 0.5 * dec * dt * dt;
        a = -dec;
    }

    // 正規化して返す
    // ※Configで距離をscaleに変換済みなので、位置は scale倍、速度・加速度も scale倍
    return { x * scale, v * scale, a * scale };
}

double TrapezoidalProfile::GetDuration() const {
    return duration;
}

} // namespace robot_control::app::motion