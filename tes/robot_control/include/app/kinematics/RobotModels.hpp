#ifndef APP_KINEMATICS_ROBOT_MODELS_HPP
#define APP_KINEMATICS_ROBOT_MODELS_HPP

#include "common_types.hpp"
#include <array>

namespace robot_control::app::kinematics {

// 運動学(DH)パラメータの構造体
struct KinematicsModelParam {
    std::array<double, JOINT_NUM_RC> dhA;
    std::array<double, JOINT_NUM_RC> dhAlpha;
    std::array<double, JOINT_NUM_RC> dhD;
    std::array<double, JOINT_NUM_RC> dhTheta;
};

// =========================================================
// 各ロボットモデルのパラメータ定義
// =========================================================

// MicroArm のパラメータ (現状の値)
constexpr KinematicsModelParam MICRO_ARM_PARAM = {
    {0.0, 0.0, 110e-3, 48.5e-3, 0.0, 0.0},                  // dhA [m]
    {0.0, -PI/2.0, 0.0, -PI/2.0, PI/2.0, -PI/2.0},          // dhAlpha [rad]
    {175.5e-3, 0.0, 0.0, 137.5e-3, 0.0, 41e-3},               // dhD [m]
    {0.0, -PI/2.0, 0.0, 0.0, 0.0, 0.0}                      // dhTheta offset [rad]
};

// DynamixelArm のパラメータ 
constexpr KinematicsModelParam DYNAMIXEL_ARM_PARAM = {
    {0.0, 0.0, 120e-3, 25.5e-3, 0.0, 0.0},                  
    {0.0, -PI/2.0, 0.0, -PI/2.0, PI/2.0, -PI/2.0},          
    {82e-3, 0.0, 0.0, 76.5e-3, 0.0, 99.5e-3},               
    {0.0, -PI/2.0, 0.0, 0.0, 0.0, 0.0}                      
};

} // namespace robot_control::app::kinematics

#endif // APP_KINEMATICS_ROBOT_MODELS_HPP