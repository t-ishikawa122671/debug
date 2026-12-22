#include "app/motion/LinMotionSegment.hpp"
#include "app/motion/TrapezoidalProfile.hpp"
#include "app/motion/JerklessProfile.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "app/kinematics/Converter.hpp"
#include <cmath>
#include <iostream>

namespace robot_control::app::motion {

using namespace kinematics;

LinMotionSegment::LinMotionSegment(const JointVector& start_q, const TcpPose& goal_p, 
                                   double max_vel, double acc_time,
                                   double start_vel, double jerk_time_s)
    : startAngle(start_q), goalPose(goal_p)
{
    auto& kine = Kinematics::Instance();
    // 現在のTCP位置計算 (Start Pose)
    PoseFlags proxy_flags;
    kine.ForwardKinematics(start_q, startPose, proxy_flags);
    prevJointAngles = start_q;

    // ユークリッド距離計算
    double dx = goalPose[0] - startPose[0];
    double dy = goalPose[1] - startPose[1];
    double dz = goalPose[2] - startPose[2];
    totalDistance = std::sqrt(dx*dx + dy*dy + dz*dz);

    // プロファイル生成
#ifdef USE_TRAPEZOIDAL_PROFILE
    profile = std::make_unique<TrapezoidalProfile>();
    (void)jerk_time_s; // 警告回避
#else
    auto jerkless = std::make_unique<JerklessProfile>();
    jerkless->SetJerkTime(jerk_time_s);
    profile = std::move(jerkless);
#endif

    // 移動量が小さすぎる(0を含む)場合
    if (totalDistance <= 1e-9) {
        // エラーとせず、即座に完了するプロファイル(距離0)を設定して終了
        // LIN動作で距離0の場合、GetPoint内で方向ベクトル計算がスキップされるため安全
        profile->Config(0.0, 0.0, 0.0, 0.0, 0.0);

        std::cout << "[LinMotion] Target is close to Start. Zero motion planned." << std::endl;
        return;
    }

    // 通常設定 (距離 > 0)
    profile->Config(totalDistance, max_vel, acc_time, start_vel, 0.0);

    // プロファイル生成後の健全性チェック
    if (profile->GetDuration() <= 1e-9) {
        throw std::runtime_error("LIN Motion Failed: Invalid Profile Duration generated.");
    }

    // --- [LOG] 軌道計算結果の確認 ---
    std::cout << "[LinMotion] Plan Info:" << std::endl;
    std::cout << "  - Dist    : " << totalDistance << " [m]" << std::endl;
    std::cout << "  - MaxVel  : " << max_vel << " [m/s]" << std::endl;
    std::cout << "  - StartVel: " << start_vel << " [m/s]" << std::endl;
    std::cout << "  - AccTime : " << acc_time << " [s]" << std::endl;
    std::cout << "  => Duration: " << profile->GetDuration() << " [s]" << std::endl;
}

MotionState LinMotionSegment::GetPoint(double t, const MotionState& prev_state, double prev_t) const {
    auto s_state = profile->GetState(t); // s(0~1), v(normalized), a(normalized)
    
    MotionState next_state = prev_state;
    
    // 1. TCP空間のプロファイルからフェーズを判定
    if (s_state.a > 1e-6) {
        next_state.status.primary_phase = MotionPhase::ACCELERATING;
    } else if (s_state.a < -1e-6) {
        next_state.status.primary_phase = MotionPhase::DECELERATING;
    } else {
        next_state.status.primary_phase = MotionPhase::CRUISING;
    }

    // 1. TCP位置補間 (線形)
    TcpPose current_pose;
    for(int i=0; i<3; ++i) {
        current_pose[i] = startPose[i] + (goalPose[i] - startPose[i]) * s_state.s;
    }

    // 2. 姿勢補間 (AxisAngle簡易線形補間)
    auto& conv = Converter::Instance();
    Vector3 rot_start = {startPose[3], startPose[4], startPose[5]};
    Vector3 rot_goal = {goalPose[3], goalPose[4], goalPose[5]};
    Vector3 rot_cur = conv.SlerpAxisAngle(rot_start, rot_goal, s_state.s);
        
    current_pose[3] = rot_cur[0];
    current_pose[4] = rot_cur[1];
    current_pose[5] = rot_cur[2];
    
    next_state.pt.CurrentPose = current_pose;

    // 3. TCP物理速度計算
    double current_speed = s_state.v * totalDistance;
    Vector3 pos_diff = {goalPose[0]-startPose[0], goalPose[1]-startPose[1], goalPose[2]-startPose[2]};
    
    if (totalDistance > 1e-9) {
        next_state.pt.TcpVel[0] = (pos_diff[0] / totalDistance) * current_speed;
        next_state.pt.TcpVel[1] = (pos_diff[1] / totalDistance) * current_speed;
        next_state.pt.TcpVel[2] = (pos_diff[2] / totalDistance) * current_speed;
    } else {
        next_state.pt.TcpVel = {0};
    }

    // 4. IKを解いて関節角度を得る
    auto& kine = Kinematics::Instance();
    JointVector sol_q;
    PoseFlags continuous_flags;
    
    // 近似解探索の初期値として、引数でもらった prev_state.pt.Position を使用
    if (kine.InverseKinematics(current_pose, prev_state.pt.Position, continuous_flags, sol_q)) {
        next_state.pt.Position = sol_q;
        next_state.pt.IsValid = true;

        // ステートレスな数値微分
        double dt_calc = t - prev_t;
        if (dt_calc > 1e-6) {
            for(int i = 0; i < JOINT_NUM_RC; ++i) {
                // 過去の状態(prev_state)と今回の計算結果(sol_q)を使って微分
                next_state.pt.Velocity[i] = (sol_q[i] - prev_state.pt.Position[i]) / dt_calc;
                next_state.pt.Acceleration[i] = (next_state.pt.Velocity[i] - prev_state.pt.Velocity[i]) / dt_calc;
            }
        } else {
            // 初回フレームや、時間差分がゼロ（仮計算の時刻が同じ）場合はゼロクリア
            for(int i = 0; i < JOINT_NUM_RC; ++i) {
                next_state.pt.Velocity[i] = 0.0;
                next_state.pt.Acceleration[i] = 0.0;
            }
        }
    } else {
        // IK失敗時
        next_state.pt.Position = prev_state.pt.Position;
        next_state.pt.Velocity = {0};
        next_state.pt.Acceleration = {0};
        next_state.pt.IsValid = false;
        next_state.status.primary_phase = MotionPhase::ERROR;
    }

    // 時間が全体の所要時間を満たしていれば終了フラグを立てる
    next_state.status.is_finished = (t >= GetTotalDuration());

    return next_state;
}

double LinMotionSegment::GetTotalDuration() const {
    return profile->GetDuration();
}

} // namespace robot_control::app::motion