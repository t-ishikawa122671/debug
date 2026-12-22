#include "app/motion/PtpMotionSegment.hpp"
#include "app/motion/TrapezoidalProfile.hpp"
#include "app/motion/JerklessProfile.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace robot_control::app::motion {

PtpMotionSegment::PtpMotionSegment(const JointVector& start, const JointVector& goal, 
                                   double speed_ratio, double acc_time, 
                                   const JointVector& max_vels_rad,
                                   const JointVector& start_vels,
                                   double jerk_time_s)
    : startAngle(start), goalAngle(goal) 
{
    // 1. 律速軸を探す
    double max_duration_needed = 0.0;
    int dominant_axis = 0;
    double dominant_dist = 0.0;
    
    double ratio = std::clamp(speed_ratio, 0.001, 1.0);

    for(int i=0; i<JOINT_NUM_RC; ++i) {
        double d = std::abs(goal[i] - start[i]);
        double v_limit = max_vels_rad[i] * ratio;
        
        double t = 0.0;
        if (v_limit > 1e-9) t = d / v_limit;
        
        if (t > max_duration_needed) {
            max_duration_needed = t;
            dominant_axis = i;
            dominant_dist = d;
        }
    }
    
    // 2. プロファイルのセットアップ
#ifdef USE_TRAPEZOIDAL_PROFILE
    profile = std::make_unique<TrapezoidalProfile>();
    (void)jerk_time_s; // 警告回避
#else
    auto jerkless = std::make_unique<JerklessProfile>();
    jerkless->SetJerkTime(jerk_time_s);
    profile = std::move(jerkless);
#endif

    // 移動量が小さすぎる(0を含む)場合
    if (max_duration_needed <= 1e-9) {
        // エラーとせず、即座に完了するプロファイル(距離0)を設定して終了
        // Config(dist=0, max_vel=0, acc=0, start=0, end=0) -> Duration=0 となる
        profile->Config(0.0, 0.0, 0.0, 0.0, 0.0);
        
        std::cout << "[PtpMotion] Target is close to Start. Zero motion planned." << std::endl;
        return;
    }

    // 律速軸のパラメータで正規化プロファイルを作る
    // 距離: 1.0 (正規化)
    // 最大速度: 1.0 / max_duration (これにより、1.0進むのにmax_durationかかる)
    double virtual_max_vel = (1.0 / max_duration_needed);
    
    // 初速の正規化: 
    // 律速軸の実初速 start_vels[i] を、律速軸の移動距離 dominant_dist で割ることで
    // 正規化空間における初速に変換する (単位: 1/s)
    double virtual_start_vel = 0.0;
    if (dominant_dist > 1e-9) {
        // 符号の一致を確認 (移動方向と同じ方向の速度成分のみ有効)
        double direction = (goal[dominant_axis] - start[dominant_axis]) >= 0 ? 1.0 : -1.0;
        double v_proj = start_vels[dominant_axis] * direction;
        if (v_proj > 0) {
            virtual_start_vel = v_proj / dominant_dist;
        }
        // 逆方向の速度成分がある場合は、一旦0とみなす（安全のため）
    }

    // 第4引数に start_vel を渡す
    profile->Config(1.0, virtual_max_vel, acc_time, virtual_start_vel, 0.0);

    // 加速時間が長すぎて計算不能になった場合などはDurationが正しく入らない可能性があるためチェックする
    if (profile->GetDuration() <= 1e-9) {
        throw std::runtime_error("PTP Motion Failed: Invalid Profile Duration generated.");
    }

    // --- [LOG] 軌道計算結果の確認 ---
    std::cout << "[PtpMotion] Plan Info:" << std::endl;
    std::cout << "  - SpeedRatio : " << speed_ratio * 100.0 << " [%]" << std::endl;
    std::cout << "  - AccTime    : " << acc_time << " [s]" << std::endl;
    std::cout << "  - Dominant Ax: J" << (dominant_axis + 1) 
              << " (Dist: " << dominant_dist << " rad)" << std::endl;
    std::cout << "  => Duration  : " << profile->GetDuration() << " [s]" << std::endl;
}

MotionState PtpMotionSegment::GetPoint(double t, const MotionState& prev_state, double prev_t) const {
    auto s_state = profile->GetState(t); // s, v, a (Normalized)
    
    MotionState next_state = prev_state;
    
    // 関節補間
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        double diff = goalAngle[i] - startAngle[i];
        next_state.pt.Position[i] = startAngle[i] + diff * s_state.s;
        next_state.pt.Velocity[i] = diff * s_state.v;     
        next_state.pt.Acceleration[i] = diff * s_state.a; 
    }
    
    next_state.pt.IsValid = true;

    // フェーズ判定
    double dot = 0.0;
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        dot += next_state.pt.Velocity[i] * next_state.pt.Acceleration[i];
    }

    if (dot > 1e-6) {
        next_state.status.primary_phase = MotionPhase::ACCELERATING;
    } else if (dot < -1e-6) {
        next_state.status.primary_phase = MotionPhase::DECELERATING;
    } else {
        next_state.status.primary_phase = MotionPhase::CRUISING;
    }

    // 時間が全体の所要時間を満たしていれば終了フラグを立てる
    next_state.status.is_finished = (t >= GetTotalDuration());

    return next_state;
}

double PtpMotionSegment::GetTotalDuration() const {
    return profile->GetDuration();
}

} // namespace robot_control::app::motion