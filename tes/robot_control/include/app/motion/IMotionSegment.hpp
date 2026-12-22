#ifndef APP_MOTION_IMOTION_SEGMENT_HPP
#define APP_MOTION_IMOTION_SEGMENT_HPP

#include "common_types.hpp"

namespace robot_control::app::motion {

// 軌道生成の計算結果（1ステップ分）
struct TrajectoryPoint {
    JointVector Position;
    JointVector Velocity;
    JointVector Acceleration;
    TcpPose CurrentPose;
    PoseFlags CurrentPoseFlags;
    Vector3 TcpVel;
    bool IsValid = true;
    bool IsSpdErr = false;
};

// ==========================================================
// CPモーション専用の内部状態（上位層に預けるデータ）
// ==========================================================
struct CpInternalState {
    bool initialized = false;
    size_t current_index = 0;
    std::vector<bool> is_blending;
    std::vector<double> start_t;
    std::vector<TrajectoryPoint> segment_points; // 各セグメント個別の軌道点
};

// ==========================================================
// ロボットの「ある瞬間のすべての状態」を表す不変オブジェクト
// ==========================================================
struct MotionState {
    TrajectoryPoint pt;
    MotionStatus status;
    CpInternalState cp_state; // CP軌道実行時のみ使用される
};

class IMotionSegment {
public:
    virtual ~IMotionSegment() = default;

    // 時刻 t における軌道点を取得
    virtual MotionState GetPoint(double t, const MotionState& prev_state, double prev_t) const = 0;
    
    // 終了時刻を取得
    virtual double GetTotalDuration() const = 0;

    // 終了判定
    virtual bool IsFinished(const MotionState& state) const {
        return state.status.is_finished;
    }
    
    // 到達判定閾値の設定
    void SetThreshold(double th) { thresholdRad = th; }
    double GetThreshold() const { return thresholdRad; }

protected:
    double thresholdRad = 0.001;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_IMOTION_SEGMENT_HPP