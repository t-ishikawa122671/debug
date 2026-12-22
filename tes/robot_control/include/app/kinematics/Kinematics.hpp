#ifndef APP_KINEMATICS_KINEMATICS_HPP
#define APP_KINEMATICS_KINEMATICS_HPP

#include "common_types.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include "app/kinematics/RobotModels.hpp"
#include <array>
#include <optional>

namespace robot_control::app::kinematics {

// DHパラメータ構造体
struct DHParam {
    double A;
    double Alpha;
    double D;
    double Theta;
};

struct IkDebugInfo {
    TcpPose target_flange_pose;
    JointVector current_q;
    PoseFlags flags;
    
    double p_pos[3];

    bool j1_singular;
    double j1_comp1, j1_comp2, j1_result;

    double j3_comp1, j3_comp2, j3_result;
    double j2_result;

    bool j5_singular;
    double j5_comp1, j5_comp2, j5_result;

    double j4_result, j6_result;

    JointVector final_q; // 正規化・多回転適用後の最終結果

    bool success;
    const char* error_reason_msg; // エラー理由(固定文字列)
    int error_joint_id;           // エラーが発生した軸番号(1-6)
};

class Kinematics {
public:
    static Kinematics& Instance();

    // 初期化 (DHパラメータ等の設定)
    void Initialize(MechanicalModel model, const RobotParams& params);

    // 順運動学: Joint Angles [rad] -> Tcp Pose [m, axis-angle]
    // 戻り値: 成功可否
    bool ForwardKinematics(const JointVector& joint_angles, TcpPose& out_tcp_pose, PoseFlags& out_pose_flags) const;

    // 逆運動学: Tcp Pose [m, axis-angle] -> Joint Angles [rad]
    // current_angles は解の選択（近い解を選ぶ）に使用
    bool InverseKinematics(const TcpPose& tcp_pose, const JointVector& current_angles, const PoseFlags& flags, JointVector& out_joint_angles) const;

    // 可動域チェック
    // 戻り値: {判定結果(OK/NG), NG関節ID(1~6), NG角度(deg), 最小(deg), 最大(deg)}
    struct LimitCheckResult {
        bool IsValid;
        int ErrorJointId; // 0 if valid
        double CurrentValDeg;
        double MinLimitDeg;
        double MaxLimitDeg;
    };
    LimitCheckResult CheckJointLimits(const JointVector& joint_angles) const;

    std::vector<IkDebugInfo> GetIkDebugData() const;

private:
    Kinematics();

    static constexpr double SHOULDER_SING_POSE_THRESH = 0.005; // 5mm
    static constexpr double WRIST_SING_POSE_THRESH = 1.0 * (PI / 180.0); // 1deg

    // DHパラメータ
    std::array<double, JOINT_NUM_RC> dhA;
    std::array<double, JOINT_NUM_RC> dhAlpha;
    std::array<double, JOINT_NUM_RC> dhD;
    std::array<double, JOINT_NUM_RC> dhTheta;

    // 事前計算値
    std::array<double, JOINT_NUM_RC> sinAlpha;
    std::array<double, JOINT_NUM_RC> cosAlpha;
    double a3d4Angle;
    double a3d4Length;

    // 可動域リミット [rad]
    JointVector minLimitsRad;
    JointVector maxLimitsRad;

    // ツールオフセット [m, axis-angle]
    TcpPose toolOffset = {0,0,0,0,0,0};

    // 内部ヘルパー
    // 同次変換行列 (4x4)
    using TransMatrix = std::array<std::array<double, 4>, 4>;
    
    // 各関節間の変換行列計算
    void createRelativeTransferMatrices(const JointVector& q, std::array<TransMatrix, JOINT_NUM_RC>& out_matrices) const;
    
    // 4x4行列積
    TransMatrix mat4Mul(const TransMatrix& A, const TransMatrix& B) const;
    
    // 逆運動学計算コア
    bool calcInverseKineCore(const TcpPose& flange_pose, const JointVector& current_q, const PoseFlags& flags, JointVector& out_q) const;
    
    // 近い解を選択
    double selectNearValue(double val1, double val2, double base) const;
    bool isAngleInRange(double angle, double min_v, double max_v) const;
    double truncateValue(double val) const;

    static constexpr int IK_DBG_MAX = 10; // 直近10回分を保持
    mutable std::array<IkDebugInfo, IK_DBG_MAX> ikDbgBuf;
    mutable std::atomic<int> ikDbgHead{0};
};

} // namespace robot_control::app::kinematics

#endif // APP_KINEMATICS_KINEMATICS_HPP