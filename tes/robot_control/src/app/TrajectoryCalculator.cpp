#include "app/TrajectoryCalculator.hpp"
#include "app/kinematics/Converter.hpp"
#include "app/motion/PtpMotionSegment.hpp"
#include "app/motion/LinMotionSegment.hpp"
#include "app/motion/CpMotionSegment.hpp"
#include <iostream>
#include <iomanip>

namespace robot_control::app {

using namespace motion;

TrajectoryCalculator::TrajectoryCalculator(double control_cycle_ms, const RobotParams& params)
    : dt(control_cycle_ms / 1000.0)
{
    auto& conv = kinematics::Converter::Instance();
    JointVector sp_max_deg;
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        sp_max_deg[i] = params.sp_max[i];
    }
    velLimitRad = conv.DegToRad(sp_max_deg);
}

void TrajectoryCalculator::SetConvergenceThresholds(double angle_th_rad) {
    thresholdAngleRad = angle_th_rad;
}

double TrajectoryCalculator::GetConvergenceThreshold() const { 
    return thresholdAngleRad; 
}

bool TrajectoryCalculator::StartPtp(const JointVector& start_angles, const JointVector& goal_angles, 
                                     double velocity_ratio, double acc_time_s, double jerk_time_s) {    
    // 1. パラメータの妥当性チェック
    if (velocity_ratio <= 1.0e-6) {
        std::cerr << "[Traj] Error: Velocity ratio too small or negative." << std::endl;
        return false;
    }
    if (velocity_ratio > 1.0) {
         // 1.0を超える場合は1.0に丸めるかエラーにする。今回は警告して丸める方針
         // std::cerr << "[Traj] Warning: Velocity ratio > 1.0, clamped." << std::endl;
         velocity_ratio = 1.0;
    }
    if (acc_time_s < 0.0) {
        std::cerr << "[Traj] Error: Acceleration time cannot be negative." << std::endl;
        return false;
    }

    // 初速0のベクトルを作成
    JointVector start_vels = {0};   // 将来的にここを currentVels 等に変更すれば連続動作が可能になる

    // 2. セグメント生成の試行
    try {
        // PtpMotionSegmentのコンストラクタ内で計算エラー（ゼロ除算等）があれば
        // 例外を投げる設計になっていることを想定
        currentSegment = std::make_unique<PtpMotionSegment>(
            start_angles, goal_angles, velocity_ratio, acc_time_s, velLimitRad, start_vels, jerk_time_s
        );
        
        if (!currentSegment) return false; // 万が一nullなら

        currentSegment->SetThreshold(thresholdAngleRad);
        
    } catch (const std::exception& e) {
        std::cerr << "[Traj] PTP Generation Failed: " << e.what() << std::endl;
        return false;
    }
    
    currentTime = 0.0;

    // 状態を一元管理する currentState の初期化
    currentState = MotionState{};
    currentState.pt.Position = start_angles;
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        currentState.pt.Velocity[i] = 0.0;
        currentState.pt.Acceleration[i] = 0.0;
    }
    currentState.pt.IsValid = true;
    currentState.pt.IsSpdErr = false;
    currentState.cp_state.initialized = false;
    currentState.status.is_finished = false;

    return true;
}

bool TrajectoryCalculator::StartLin(const JointVector& current_angles, const TcpPose& goal_pose, 
                                     double max_vel_m_s, double acc_time_s, double jerk_time_s) {   if (max_vel_m_s <= 1.0e-6) {
        std::cerr << "[Traj] Error: Target velocity too small or negative." << std::endl;
        return false;
    }
    if (acc_time_s < 0.0) {
        std::cerr << "[Traj] Error: Acceleration time cannot be negative." << std::endl;
        return false;
    }

    double start_vel = 0.0;

    // 2. セグメント生成の試行
    try {
        currentSegment = std::make_unique<LinMotionSegment>(
            current_angles, goal_pose, max_vel_m_s, acc_time_s, start_vel, jerk_time_s
        );

        if (!currentSegment) return false;

        currentSegment->SetThreshold(thresholdAngleRad);

    } catch (const std::exception& e) {
        std::cerr << "[Traj] LIN Generation Failed: " << e.what() << std::endl;
        return false;
    }
    
    currentTime = 0.0;

    // 状態を一元管理する currentState の初期化
    currentState = MotionState{};
    currentState.pt.Position = current_angles;
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        currentState.pt.Velocity[i] = 0.0;
        currentState.pt.Acceleration[i] = 0.0;
    }
    currentState.pt.IsValid = true;
    currentState.pt.IsSpdErr = false;
    currentState.cp_state.initialized = false;
    currentState.status.is_finished = false;

    return true;
}

bool TrajectoryCalculator::StartCp(const JointVector& start_angles, const std::vector<motion::WayPoint>& waypoints) {
    if (waypoints.empty()) {
        std::cerr << "[Traj] Error: Waypoints list is empty." << std::endl;
        return false;
    }

    try {
        currentSegment = std::make_unique<motion::CpMotionSegment>(
            start_angles, waypoints, velLimitRad
        );
        
        if (!currentSegment) return false;
        
        // 最終到達点の閾値は、これまでのPTP/LINと同じ基準を使う
        currentSegment->SetThreshold(thresholdAngleRad);
        
    } catch (const std::exception& e) {
        std::cerr << "[Traj] CP Generation Failed: " << e.what() << std::endl;
        return false;
    }

    currentTime = 0.0;

    // 状態を一元管理する currentState の初期化
    currentState = MotionState{};
    currentState.pt.Position = start_angles;
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        currentState.pt.Velocity[i] = 0.0;
        currentState.pt.Acceleration[i] = 0.0;
    }
    currentState.pt.IsValid = true;
    currentState.pt.IsSpdErr = false;
    currentState.cp_state.initialized = false;
    currentState.status.is_finished = false;

    return true;
}

std::optional<TrajectoryPoint> TrajectoryCalculator::Tick() {
    if (!currentSegment) return std::nullopt;

    double temp_time = currentTime + dt;

    // 仮計算前に上位が持つ状態配列を丸ごとバックアップ
    MotionState backupState = currentState;
    
    // 軌道上の点を仮計算 (戻り値として「未来の新しい状態」を受け取る)
    MotionState next_state = currentSegment->GetPoint(temp_time, currentState, currentTime);
    
    // 軌道計算結果が不正の場合はエラー終了
    if (!next_state.pt.IsValid) {
        currentState = next_state;
        currentState.status.primary_phase = MotionPhase::ERROR;
        return currentState.pt;
    }

    // 速度判定とスローダウン評価
    VelocityCheckResult vel_check = evaluateVelocity(next_state.pt, dt);

    if (vel_check.action == VelocityCheckAction::ERROR_ABORT) {
        // 異常系：エラー確定して終了
        currentState = next_state;
        currentState.status.primary_phase = MotionPhase::ERROR;
        currentState.pt.IsSpdErr = true;
        return currentState.pt;
    } else if (vel_check.action == VelocityCheckAction::RECALCULATE) {
        // スローダウン系：バックアップから再計算！
        temp_time = currentTime + vel_check.safe_dt;
        std::cout << "[TrajectoryCalc] Velocity Limit Reach and slowdown to " << temp_time << " [s].\n";
        // 再計算（この瞬間、CPの進行フラグなども完全に過去の世界線からやり直される）
        next_state = currentSegment->GetPoint(temp_time, backupState, currentTime);
    } else if (vel_check.action == VelocityCheckAction::PASS) {
        // 正常系：速度OKのためそのまま進む
        // (何もしないことを明示)
    } else {
        // フェールセーフ: 未定義のアクションが返ってきた場合
        std::cerr << "[TrajectoryCalc] Fatal Error: Undefined velocity check action.\n";
        currentState = next_state;
        currentState.status.primary_phase = MotionPhase::ERROR;
        currentState.pt.IsSpdErr = true;
        return currentState.pt;
    }

    // 時間と状態を「確定」させて更新
    currentTime = temp_time;
    currentState = next_state;

    // 事後判定による完了チェック
    if (currentSegment->IsFinished(currentState)) {
        currentSegment.reset(); // モーション完了・破棄
    }

    return currentState.pt;
}

bool TrajectoryCalculator::IsActive() const {
    return (currentSegment != nullptr);
}

void TrajectoryCalculator::Stop() {
    currentSegment.reset();
}

// ==========================================================
// ヘルパー関数
// ==========================================================

double TrajectoryCalculator::calculateMaxVelocityRatio(const motion::TrajectoryPoint& pt, std::string& out_detail) const {
    double max_ratio = 0.0;
    std::ostringstream oss;

    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        if (velLimitRad[i] <= 0.0) continue;
        
        double ratio = std::abs(pt.Velocity[i]) / velLimitRad[i];
        if (ratio > max_ratio) {
            max_ratio = ratio;
        }

        // 速度制限を超過している軸の情報を記録
        if (ratio > 1.0) {
            oss << "J" << (i + 1) 
                << "(Cmd:" << std::fixed << std::setprecision(3) << pt.Velocity[i] 
                << " Lim:" << velLimitRad[i] 
                << " Ratio:" << ratio << ") ";
        }
    }

    out_detail = oss.str();

    // 超過を検知した時点で詳細な警告ログを出力
    // ※注意：スローダウン(引き伸ばし)が効いている間は毎周期出力されます。
    // 　ログが多すぎる場合はこのブロックをコメントアウトしてください。
    if (max_ratio > SPEED_LIMIT_RATIO) {
        std::cerr << "[TrajectoryCalc][Warn] Speed limit exceeded! " << out_detail << std::endl;
    }

    return max_ratio;
}

bool TrajectoryCalculator::isTimeScalingEnabled() const {
    // 現在のセグメントがCP動作(CpMotionSegment)かどうかを判定
    bool is_cp_motion = (dynamic_cast<motion::CpMotionSegment*>(currentSegment.get()) != nullptr);
    return is_cp_motion || enableAutoTimeScalingForSingleMotion;
}

double TrajectoryCalculator::getScaledDeltaTime(double max_ratio, double base_dt) const {
    // 速度超過率から安全なスケール値を算出 (1.01は計算誤差吸収のマージン)
    double scale = 1.0 / (max_ratio * 1.01);
    
    // スケール値が下限を突破した場合は、エラーを表す負の値を返す
    if (scale < minTimeScaleLimit) {
        return -1.0; 
    }
    return base_dt * scale;
}

TrajectoryCalculator::VelocityCheckResult TrajectoryCalculator::evaluateVelocity(const motion::TrajectoryPoint& pt, double current_dt) const {
    std::string detail_info;
    double max_ratio = calculateMaxVelocityRatio(pt, detail_info);
    
    // タイムスケーリング自体が不要な場合
    if (max_ratio <= SPEED_LIMIT_RATIO) {
        return { VelocityCheckAction::PASS, current_dt };
    }

    // タイムスケーリングが無効な場合
    if (!isTimeScalingEnabled()) {
        std::cerr << "[TrajectoryCalc] Error: Velocity limit exceeded in single motion.\n"
                  << "  >> Max Ratio       : " << std::fixed << std::setprecision(3) << max_ratio << std::endl;
        return { VelocityCheckAction::ERROR_ABORT, 0.0 };
    }

    // タイムスケーリングが有効な場合
    double safe_dt = getScaledDeltaTime(max_ratio, current_dt);
    if (safe_dt < 0.0) {
        double calculated_scale = 1.0 / (max_ratio * 1.01);
        std::cerr << "[TrajectoryCalc] Error: Velocity limit severely exceeded. Min scale limit reached.\n"
                  << "  >> Calculated scale: " << std::fixed << std::setprecision(3) << calculated_scale << std::endl;
        return { VelocityCheckAction::ERROR_ABORT, 0.0 };
    }

    // スローダウン可能
    return { VelocityCheckAction::RECALCULATE, safe_dt };
}

} // namespace robot_control::app