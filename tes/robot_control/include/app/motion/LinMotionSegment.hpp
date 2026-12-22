#ifndef APP_MOTION_LIN_MOTION_SEGMENT_HPP
#define APP_MOTION_LIN_MOTION_SEGMENT_HPP

#include "app/motion/IMotionSegment.hpp"
#include "app/motion/IVelocityProfile.hpp"
#include <memory>

namespace robot_control::app::motion {

class LinMotionSegment : public IMotionSegment {
public:
    LinMotionSegment(const JointVector& start_q, const TcpPose& goal_pose, 
                     double max_vel, double acc_time,
                     double start_vel, double jerk_time_s);

    MotionState GetPoint(double t, const MotionState& prev_state, double prev_t) const override;
    double GetTotalDuration() const override;

private:
    JointVector startAngle;
    JointVector prevJointAngles;
    JointVector prevJointVelocities = {0};
    TcpPose startPose;
    TcpPose goalPose;
    double totalDistance = 0.0;
    
    std::unique_ptr<IVelocityProfile> profile;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_LIN_MOTION_SEGMENT_HPP