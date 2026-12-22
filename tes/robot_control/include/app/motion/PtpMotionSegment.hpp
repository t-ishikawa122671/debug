#ifndef APP_MOTION_PTP_MOTION_SEGMENT_HPP
#define APP_MOTION_PTP_MOTION_SEGMENT_HPP

#include "app/motion/IMotionSegment.hpp"
#include "app/motion/IVelocityProfile.hpp"
#include <memory>

namespace robot_control::app::motion {

class PtpMotionSegment : public IMotionSegment {
public:
    // start_vels: 各軸の初期速度 [rad/s]
    PtpMotionSegment(const JointVector& start, const JointVector& goal, 
                     double speed_ratio, double acc_time, 
                     const JointVector& max_vels_rad,
                     const JointVector& start_vels,
                     double jerk_time_s);

    MotionState GetPoint(double t, const MotionState& prev_state, double prev_t) const override;
    double GetTotalDuration() const override;

private:
    JointVector startAngle;
    JointVector goalAngle;
    std::unique_ptr<IVelocityProfile> profile;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_PTP_MOTION_SEGMENT_HPP