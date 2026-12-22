#ifndef APP_KINEMATICS_CONVERTER_HPP
#define APP_KINEMATICS_CONVERTER_HPP

#include "common_types.hpp"
#include <array>

namespace robot_control::app::kinematics {

// 3x3 回転行列
using RotMatrix = std::array<std::array<double, 3>, 3>;
// 3次元ベクトル (位置、軸角度など)
using Vector3 = std::array<double, 3>;

/**
 * @brief 単位変換・座標変換ユーティリティクラス
 * シングルトンパターンで実装
 */
class Converter {
public:
    static Converter& Instance();

    // --- 単位変換 ---
    double DegToRad(double deg) const;
    double RadToDeg(double rad) const;
    double MmToM(double mm) const;
    double MToMm(double m) const;

    JointVector DegToRad(const JointVector& deg) const;
    JointVector RadToDeg(const JointVector& rad) const;
    Vector3 MmToM(const Vector3& mm) const;
    Vector3 MToMm(const Vector3& m) const;

    // --- 角度正規化 ---
    // -PI ~ +PI の範囲に正規化
    double NormalizeAngle(double angle) const;

    // --- 姿勢変換 (回転行列・軸角度・オイラー角) ---
    RotMatrix AxisAngleToRotMatrix(const Vector3& axis_angle) const;
    Vector3 RotMatrixToAxisAngle(const RotMatrix& rmat) const;
    
    RotMatrix EulerAngleToRotMatrix(const Vector3& euler) const; // ZYX Euler
    Vector3 RotMatrixToEulerAngle(const RotMatrix& rmat) const;  // ZYX Euler

    Vector3 EulerAngleToAxisAngle(const Vector3& euler) const;
    Vector3 AxisAngleToEulerAngle(const Vector3& axis_angle) const;

    // --- 姿勢演算 ---
    // 軸角度での加算 (before + d_rot)
    Vector3 AddAxisAngle(const Vector3& before, const Vector3& d_rot) const;
    // 軸角度での減算 (after - before: beforeからafterへの回転量)
    Vector3 SubAxisAngle(const Vector3& before, const Vector3& after) const;

    // --- 座標系変換 ---
    // ベース座標系フランジ位置 -> ツール座標系TCP位置
    TcpPose FlangeToTcp(const TcpPose& flange_pose, const TcpPose& tool_offset) const;
    
    // ツール座標系TCP位置 -> ベース座標系フランジ位置
    TcpPose TcpToFlange(const TcpPose& tcp_pose, const TcpPose& tool_offset) const;

    // --- UI/Controller表現変換 ---
    // GUI表現(mm, deg) -> 内部表現(m, axis_angle_rad)
    TcpPose GuiToInternal(const std::array<double, 6>& gui_pose) const;
    
    // 内部表現(m, axis_angle_rad) -> GUI表現(mm, deg)
    std::array<double, 6> InternalToGui(const TcpPose& internal_pose) const;

    // 軸角度表現同士をSlerp(球面線形補間)して中間姿勢を返す
    Vector3 SlerpAxisAngle(const Vector3& start, const Vector3& end, double t) const;

    // 行列演算ヘルパー
    RotMatrix MatMul(const RotMatrix& A, const RotMatrix& B) const;
    RotMatrix MatTranspose(const RotMatrix& A) const;
    Vector3 MatVecMul(const RotMatrix& A, const Vector3& v) const;

private:
    Converter() = default;
};

} // namespace robot_control::app::kinematics

#endif // APP_KINEMATICS_CONVERTER_HPP