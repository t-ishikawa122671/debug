#ifndef APP_TRAJECTORY_CALCULATOR_HPP
#define APP_TRAJECTORY_CALCULATOR_HPP

#include "common_types.hpp"
#include "shared_spec.hpp"
#include "app/motion/IMotionSegment.hpp" 
#include "app/motion/MotionTypes.hpp"
#include <vector>
#include <optional>
#include <memory>

namespace robot_control::app {

class TrajectoryCalculator {
public:
    /**
     * @brief コンストラクタ
     * @param control_cycle_ms 制御周期 [ms]
     * @param params ロボットパラメータ
     */
    TrajectoryCalculator(double control_cycle_ms, const RobotParams& params);

    // 到達判定閾値の設定
    void SetConvergenceThresholds(double angle_th_rad);

    // 到達判定閾値の取得
    double GetConvergenceThreshold() const;

    // PTP軌道開始
    bool StartPtp(const JointVector& start_angles, const JointVector& goal_angles, 
                   double velocity_ratio, double acc_time_s, double jerk_time_s);

    // LIN軌道開始
    bool StartLin(const JointVector& current_angles, const TcpPose& goal_pose, 
                   double max_vel_m_s, double acc_time_s, double jerk_time_s);

    // CP（内回り）軌道開始
    bool StartCp(const JointVector& start_angles, const std::vector<motion::WayPoint>& waypoints);

    // 周期処理
    std::optional<motion::TrajectoryPoint> Tick();

    // 実行中確認
    bool IsActive() const;

    // 強制停止
    void Stop();

    // メンバ変数をそのまま返すGetter
    MotionStatus GetCurrentMotionStatus() const { return currentState.status; }

    // 設定用Setter
    void SetAutoTimeScalingForSingleMotion(bool enable) { enableAutoTimeScalingForSingleMotion = enable; }
    void SetMinTimeScaleLimit(double limit) { minTimeScaleLimit = limit; }

private:
    enum class VelocityCheckAction {
        PASS,           // 速度OK（そのまま進む）
        RECALCULATE,    // スローダウン可能（再計算が必要）
        ERROR_ABORT     // 速度制限オーバー（停止）
    };

    struct VelocityCheckResult {
        VelocityCheckAction action;
        double safe_dt; // スローダウン時の安全なdt
    };

    double dt; // [s]
    JointVector velLimitRad;
    double thresholdAngleRad = 0.001;

    // 現在実行中のモーションセグメント
    std::unique_ptr<motion::IMotionSegment> currentSegment;

    double currentTime = 0.0;

    motion::MotionState currentState;

    // --- タイムスケーリング・フェールセーフ設定 ---
    bool enableAutoTimeScalingForSingleMotion = false; // 単独軌道での引き伸ばしを許可するか
    double minTimeScaleLimit = 0.1; // タイムスケールの下限値 (10%以下になるなら特異点等としてエラー)

    // --- 内部処理用ヘルパー関数 ---
    double calculateMaxVelocityRatio(const motion::TrajectoryPoint& pt, std::string& out_detail) const;
    bool isTimeScalingEnabled() const;
    double getScaledDeltaTime(double max_ratio, double base_dt) const;
    VelocityCheckResult evaluateVelocity(const motion::TrajectoryPoint& pt, double current_dt) const;
};

} // namespace robot_control::app

#endif // APP_TRAJECTORY_CALCULATOR_HPP