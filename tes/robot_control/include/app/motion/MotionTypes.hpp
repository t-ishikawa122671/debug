#ifndef APP_MOTION_MOTION_TYPES_HPP
#define APP_MOTION_MOTION_TYPES_HPP

#include "common_types.hpp"

namespace robot_control::app::motion {

enum class MotionType {
    PTP_JOINT,  // 関節角度指定のPTP
    PTP_POSE,   // TCP姿勢指定のPTP (内部でIKを解いてからPTP)
    LIN         // TCP直線補間
};

struct WayPoint {
    MotionType type;
    
    // 目標値 (PTP_JOINTの場合はanglesを使用、LIN/PTP_POSEの場合はposeを使用)
    JointVector angles = {0}; 
    TcpPose pose = {0};
    PoseFlags pose_flags;

    // 動作パラメータ
    double speed_ratio = 1.0; // PTP用 (0.0 ~ 1.0)
    double max_vel = 0.0;     // LIN用 [m/s]
    double acc_time = 0.0;    // [s]
    double jerk_time = 0.0;   // [s]
    
    // 内回りパラメータ
    double blend_threshold = 0.0; // ブレンドを開始する閾値（関節補間ならrad、直線補間ならm）
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_MOTION_TYPES_HPP