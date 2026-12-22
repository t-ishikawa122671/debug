#ifndef APP_MOTION_CP_MOTION_SEGMENT_HPP
#define APP_MOTION_CP_MOTION_SEGMENT_HPP

#include "app/motion/IMotionSegment.hpp"
#include "app/motion/MotionTypes.hpp"
#include <vector>
#include <memory>

namespace robot_control::app::motion {

class CpMotionSegment : public IMotionSegment {
public:
    // コンストラクタ
    CpMotionSegment(const JointVector& start_angles, 
                    const std::vector<WayPoint>& waypoints, 
                    const JointVector& max_vels_rad);
    ~CpMotionSegment() override = default;

    // IMotionSegment オーバーライド
    MotionState GetPoint(double t, const MotionState& prev_state, double prev_t) const override;
    double GetTotalDuration() const override;

private:
    // 各区間の管理情報
    struct SegmentConfig {
        std::unique_ptr<IMotionSegment> segment;
        MotionType type;
        double blend_threshold;
        TcpPose target_pose;
        TrajectoryPoint startPoint; // 基準となる中継点（不変）
    };

    std::vector<SegmentConfig> segments;
    double totalDuration = 0.0;
    JointVector maxVelsRad;     // PTPセグメント生成時に必要な軸ごとの最大速度

    // ヘルパーメソッド
    void buildSegments(const JointVector& start_angles, const std::vector<WayPoint>& waypoints);
    TrajectoryPoint blendJointSpace(const TrajectoryPoint& pt1, const TrajectoryPoint& pt2_disp) const;
    TrajectoryPoint blendTcpSpace(const TrajectoryPoint& pt1, const TrajectoryPoint& pt2_disp) const;
    TrajectoryPoint calculateDisplacement(const TrajectoryPoint& current_pt, const TrajectoryPoint& start_pt) const;
    double calculateJointDistance(const JointVector& cur, const JointVector& tgt) const;
    double calculateTcpDistance(const TcpPose& current_pose, const TcpPose& target_pose) const;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_CP_MOTION_SEGMENT_HPP