#include "app/kinematics/Kinematics.hpp"
#include "app/kinematics/Converter.hpp"
#include <cmath>
#include <iostream>
#include <algorithm>

namespace robot_control::app::kinematics {

// 定数
static const double ZERO_THRESH = 1e-8;

Kinematics& Kinematics::Instance() {
    static Kinematics instance;
    return instance;
}

Kinematics::Kinematics() {
}

void Kinematics::Initialize(MechanicalModel model, const RobotParams& params) {
    
    // モデルに応じたDHパラメータの取得 ---
    KinematicsModelParam kp;
    switch (model) {
        case MechanicalModel::DynamixelArm:
            kp = DYNAMIXEL_ARM_PARAM;
            std::cout << "[Kinematics] DH Parameter is DynamixelArm" << std::endl;
            break;
        case MechanicalModel::MicroArm:
        default:
            kp = MICRO_ARM_PARAM;
            std::cout << "[Kinematics] DH Parameter is MicroArm" << std::endl;
            break;
    }

    // クラスメンバへセット
    dhA = kp.dhA;
    dhAlpha = kp.dhAlpha;
    dhD = kp.dhD;
    dhTheta = kp.dhTheta;

    // 事前計算
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        sinAlpha[i] = std::sin(dhAlpha[i]);
        cosAlpha[i] = std::cos(dhAlpha[i]);
    }
    
    a3d4Angle = std::atan2(dhD[3], dhA[3]);
    a3d4Length = std::sqrt(dhD[3]*dhD[3] + dhA[3]*dhA[3]);

    // リミット設定: params から読み込むように変更
    auto& conv = Converter::Instance();
    
    // パラメータ配列をコピーして変換
    JointVector min_deg, max_deg;
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        min_deg[i] = params.rng_min_user[i];
        max_deg[i] = params.rng_max_user[i];
    }

    minLimitsRad = conv.DegToRad(min_deg);
    maxLimitsRad = conv.DegToRad(max_deg);
}

Kinematics::LimitCheckResult Kinematics::CheckJointLimits(const JointVector& joint_angles) const {
    LimitCheckResult res = {true, 0, 0.0, 0.0, 0.0};
    auto& conv = Converter::Instance();

    for(int i=0; i<JOINT_NUM_RC; ++i) {
        if (!isAngleInRange(joint_angles[i], minLimitsRad[i], maxLimitsRad[i])) {
            res.IsValid = false;
            res.ErrorJointId = i + 1;
            res.CurrentValDeg = conv.RadToDeg(joint_angles[i]);
            res.MinLimitDeg = conv.RadToDeg(minLimitsRad[i]);
            res.MaxLimitDeg = conv.RadToDeg(maxLimitsRad[i]);
            return res;
        }
    }
    return res;
}

// --- 行列計算ヘルパー ---
void Kinematics::createRelativeTransferMatrices(const JointVector& q, std::array<TransMatrix, JOINT_NUM_RC>& out) const {
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        double th = q[i] + dhTheta[i];
        double c_th = std::cos(th);
        double s_th = std::sin(th);
        double c_al = cosAlpha[i];
        double s_al = sinAlpha[i];
        double a = dhA[i];
        double d = dhD[i];

        out[i] = {{
            {c_th,           -s_th,           0.0,   a},
            {c_al * s_th,    c_al * c_th,    -s_al, -d * s_al},
            {s_al * s_th,    s_al * c_th,     c_al,  d * c_al},
            {0.0,            0.0,             0.0,   1.0}
        }};
    }
}

Kinematics::TransMatrix Kinematics::mat4Mul(const TransMatrix& A, const TransMatrix& B) const {
    TransMatrix C = {}; // Zero init
    for(int i=0; i<4; ++i)
        for(int j=0; j<4; ++j)
            for(int k=0; k<4; ++k)
                C[i][j] += A[i][k] * B[k][j];
    return C;
}

// --- FK ---
bool Kinematics::ForwardKinematics(const JointVector& joint_angles, TcpPose& out_tcp_pose, PoseFlags& out_pose_flags) const {
    std::array<TransMatrix, JOINT_NUM_RC> rel_mats;
    createRelativeTransferMatrices(joint_angles, rel_mats);

    // Identity
    TransMatrix mic_mat = {{
        {1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}
    }};

    for(int i=0; i<JOINT_NUM_RC; ++i) {
        mic_mat = mat4Mul(mic_mat, rel_mats[i]);
    }

    // 抽出
    TcpPose flange_pose;
    // Pos
    flange_pose[0] = mic_mat[0][3];
    flange_pose[1] = mic_mat[1][3];
    flange_pose[2] = mic_mat[2][3];
    
    // Rot (3x3部分をAxisAngleへ)
    RotMatrix R;
    for(int i=0; i<3; ++i) for(int j=0; j<3; ++j) R[i][j] = mic_mat[i][j];
    
    Vector3 axis = Converter::Instance().RotMatrixToAxisAngle(R);
    flange_pose[3] = axis[0];
    flange_pose[4] = axis[1];
    flange_pose[5] = axis[2];

    // Tool Offset適用
    out_tcp_pose = Converter::Instance().FlangeToTcp(flange_pose, toolOffset);

    // ==========================================
    // 姿勢・多回転フラグの算出 (FK)
    // ==========================================
    
    // 1. 手首中心点 (P点) の算出 (フランジからD6分Z軸を戻る)
    double px = mic_mat[0][3] - mic_mat[0][2] * dhD[5];
    double py = mic_mat[1][3] - mic_mat[1][2] * dhD[5];
    
    // 肩 (Shoulder) 判定: J1の方向ベクトルに対するP点の前後関係
    double j1_rad = joint_angles[0];
    double shoulder_dot = px * std::cos(j1_rad) + py * std::sin(j1_rad);
    out_pose_flags.shoulder = (shoulder_dot >= 0.0) ? 0 : 1; // 0:Front, 1:Back

    // 肘 (Elbow) 判定: 構造的オフセット角度とJ3の比較
    out_pose_flags.elbow = (a3d4Angle >= joint_angles[2]) ? 0 : 1; // 0:Up, 1:Down

    // 手首 (Wrist) 判定: J5の正負
    out_pose_flags.wrist = (joint_angles[4] >= 0.0) ? 0 : 1; // 0:NonFlip, 1:Flip

    // 多回転 (Multi Turn) 判定: 各軸について ±180° (PI) を超えているか
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        if (joint_angles[i] >= PI) {
            out_pose_flags.multi_turn[i] = 1;  // 180deg以上
        } else if (joint_angles[i] < -PI) {
            out_pose_flags.multi_turn[i] = -1; // -180deg未満
        } else {
            out_pose_flags.multi_turn[i] = 0;  // -180deg以上180deg未満
        }
    }

    return true;
}

// --- IK ---
bool Kinematics::InverseKinematics(const TcpPose& tcp_pose, const JointVector& current_angles, const PoseFlags& flags, JointVector& out_joint_angles) const {
    // TCP -> Flange
    TcpPose flange_pose = Converter::Instance().TcpToFlange(tcp_pose, toolOffset);
    return calcInverseKineCore(flange_pose, current_angles, flags, out_joint_angles);
}

bool Kinematics::calcInverseKineCore(const TcpPose& mic_pos, const JointVector& joint_value, const PoseFlags& flags, JointVector& q_sols) const {
    auto& conv = Converter::Instance();
    q_sols = joint_value; // 初期値

    // ==========================================================
    // デバッグ情報の初期化と記録用ヘルパー (正規ロジックから独立)
    // ==========================================================
    IkDebugInfo dbg{};
    dbg.target_flange_pose = mic_pos;
    dbg.current_q = joint_value;
    dbg.flags = flags;
    dbg.success = false;
    dbg.error_reason_msg = "None";
    dbg.error_joint_id = -1;

    auto commit_debug_info = [&]() {
        dbg.final_q = q_sols; // その時点での最終状態を記録
        int idx = ikDbgHead.load(std::memory_order_relaxed);
        ikDbgBuf[idx] = dbg;
        ikDbgHead.store((idx + 1) % IK_DBG_MAX, std::memory_order_relaxed);
    };
    // ==========================================================

    Vector3 axis = {mic_pos[3], mic_pos[4], mic_pos[5]};
    RotMatrix mic_rmat = conv.AxisAngleToRotMatrix(axis);

    // P点 (Wrist Center) 計算
    double p_pos[3];
    p_pos[0] = mic_pos[0] - mic_rmat[0][2] * dhD[5]; 
    p_pos[1] = mic_pos[1] - mic_rmat[1][2] * dhD[5];
    p_pos[2] = mic_pos[2] - mic_rmat[2][2] * dhD[5];

    dbg.p_pos[0] = p_pos[0]; dbg.p_pos[1] = p_pos[1]; dbg.p_pos[2] = p_pos[2];

    // --- J1 (Shoulder) ---
    dbg.j1_singular = false;
    if (std::abs(p_pos[1]) < SHOULDER_SING_POSE_THRESH && std::abs(p_pos[0]) < SHOULDER_SING_POSE_THRESH) {
        q_sols[0] = joint_value[0]; // 特異点
        dbg.j1_singular = true;
    } else {
        double comp1 = std::atan2(p_pos[1], p_pos[0]);
        double comp2 = comp1 + PI;
        
        if (flags.shoulder == 0) {
            q_sols[0] = conv.NormalizeAngle(comp1); // 0: Front
        } else if (flags.shoulder == 1) {
            q_sols[0] = conv.NormalizeAngle(comp2); // 1: Back
        } else {
            q_sols[0] = selectNearValue(conv.NormalizeAngle(comp1), conv.NormalizeAngle(comp2), joint_value[0]); // 2: 未定(近接)
        }
        
        // デバッグ用記録 (正規ルートとは独立)
        dbg.j1_comp1 = conv.NormalizeAngle(comp1);
        dbg.j1_comp2 = conv.NormalizeAngle(comp2);
    }
    dbg.j1_result = q_sols[0];

    if (!isAngleInRange(q_sols[0], minLimitsRad[0], maxLimitsRad[0])) {
        std::cerr << "[Kinematics] IK Failed at J1 limit. Calc: " << conv.RadToDeg(q_sols[0]) 
                  << " deg, Limit: [" << conv.RadToDeg(minLimitsRad[0]) << ", " << conv.RadToDeg(maxLimitsRad[0]) << "]\n";
        dbg.error_reason_msg = "J1 Limit";
        dbg.error_joint_id = 1;
        commit_debug_info();
        return false;
    }

    // --- J3 (Elbow) ---
    double t2_t4_leng_z = p_pos[2] - dhD[0]; 
    double s1 = std::sin(q_sols[0]);
    double c1 = std::cos(q_sols[0]);
    double t2_t4_leng_a = p_pos[1] * s1 + p_pos[0] * c1 - dhA[1]; 

    double cos_val_num = std::pow(dhA[2], 2) + std::pow(a3d4Length, 2) - (std::pow(t2_t4_leng_a, 2) + std::pow(t2_t4_leng_z, 2));
    double cos_val_den = 2.0 * dhA[2] * a3d4Length;
    
    if (std::abs(cos_val_den) < ZERO_THRESH) {
        std::cerr << "[Kinematics] IK Failed at J3 calculation. Division by zero (Target out of reach or singularity).\n";
        dbg.error_reason_msg = "J3 DivByZero (Target out of reach/Singularity)";
        dbg.error_joint_id = 3;
        commit_debug_info();
        return false;
    }

    double cos_val = std::clamp(cos_val_num / cos_val_den, -1.0, 1.0);
    double t3_t2t4_angle = std::acos(cos_val);

    double comp1_j3 = t3_t2t4_angle - PI - a3d4Angle; // Down
    double comp2_j3 = PI - t3_t2t4_angle - a3d4Angle; // Up
    
    if (flags.elbow == 0) {
        q_sols[2] = conv.NormalizeAngle(comp2_j3); // 0: Up
    } else if (flags.elbow == 1) {
        q_sols[2] = conv.NormalizeAngle(comp1_j3); // 1: Down
    } else {
        q_sols[2] = selectNearValue(conv.NormalizeAngle(comp1_j3), conv.NormalizeAngle(comp2_j3), joint_value[2]); // 2: 未定(近接)
    }
    
    // デバッグ用記録
    dbg.j3_comp1 = conv.NormalizeAngle(comp1_j3);
    dbg.j3_comp2 = conv.NormalizeAngle(comp2_j3);
    dbg.j3_result = q_sols[2];

    if (!isAngleInRange(q_sols[2], minLimitsRad[2], maxLimitsRad[2])) {
        std::cerr << "[Kinematics] IK Failed at J3 limit. Calc: " << conv.RadToDeg(q_sols[2]) 
                  << " deg, Limit: [" << conv.RadToDeg(minLimitsRad[2]) << ", " << conv.RadToDeg(maxLimitsRad[2]) << "]\n";
        dbg.error_reason_msg = "J3 Limit";
        dbg.error_joint_id = 3;
        commit_debug_info();
        return false;
    }

    // --- J2 ---
    double s3 = std::sin(q_sols[2]);
    double c3 = std::cos(q_sols[2]);
    double pz = t2_t4_leng_z;
    double temp_a = dhA[2] + dhA[3] * c3 - dhD[3] * s3;
    double temp_b = dhD[3] * c3 + dhA[3] * s3;
    double pa = t2_t4_leng_a;

    if ((temp_a*temp_a + temp_b*temp_b) < ZERO_THRESH) {
        std::cerr << "[Kinematics] IK Failed at J2 calculation. Math domain error (Singularity).\n";
        dbg.error_reason_msg = "J2 Math Error (Singularity)";
        dbg.error_joint_id = 2;
        commit_debug_info();
        return false;
    }
    
    double cos_2 = (temp_b * pz - pa * temp_a) / (temp_a*temp_a + temp_b*temp_b);
    double sin_2 = (pz - temp_b * cos_2) / temp_a;
    
    q_sols[1] = std::atan2(sin_2, cos_2) - PI / 2.0;
    q_sols[1] = conv.NormalizeAngle(q_sols[1]);
    dbg.j2_result = q_sols[1];

    if (!isAngleInRange(q_sols[1], minLimitsRad[1], maxLimitsRad[1])) {
        std::cerr << "[Kinematics] IK Failed at J2 limit. Calc: " << conv.RadToDeg(q_sols[1]) 
                  << " deg, Limit: [" << conv.RadToDeg(minLimitsRad[1]) << ", " << conv.RadToDeg(maxLimitsRad[1]) << "]\n";
        dbg.error_reason_msg = "J2 Limit";
        dbg.error_joint_id = 2;
        commit_debug_info();
        return false;
    }

    // --- J4, J5, J6 事前計算 ---
    double s2 = std::sin(q_sols[1] - PI/2.0);
    double c2 = std::cos(q_sols[1] - PI/2.0);
    
    RotMatrix t3_rmat;
    t3_rmat[0][0] = c1*c2*c3 - c1*s2*s3; 
    t3_rmat[0][1] = -c1*c2*s3 - c1*c3*s2;
    t3_rmat[0][2] = -s1;
    t3_rmat[1][0] = c2*c3*s1 - s1*s2*s3;
    t3_rmat[1][1] = -c2*s1*s3 - c3*s1*s2;
    t3_rmat[1][2] = c1;
    t3_rmat[2][0] = -c2*s3 - c3*s2;
    t3_rmat[2][1] = s2*s3 - c2*c3;
    t3_rmat[2][2] = 0.0;

    RotMatrix t3_trans = conv.MatTranspose(t3_rmat);
    RotMatrix t3t6 = conv.MatMul(t3_trans, mic_rmat);

    // --- J5 (Wrist) ---
    double cos_j5 = std::clamp(t3t6[1][2], -1.0, 1.0);
    double comp1_j5 = -std::acos(cos_j5); // Flip
    double comp2_j5 = std::acos(cos_j5);  // NonFlip
    
    if (flags.wrist == 0) {
        q_sols[4] = conv.NormalizeAngle(comp2_j5); // 0: NonFlip
    } else if (flags.wrist == 1) {
        q_sols[4] = conv.NormalizeAngle(comp1_j5); // 1: Flip
    } else {
        q_sols[4] = selectNearValue(conv.NormalizeAngle(comp1_j5), conv.NormalizeAngle(comp2_j5), joint_value[4]); // 2: 未定(近接)
    }

    // デバッグ用記録
    dbg.j5_comp1 = conv.NormalizeAngle(comp1_j5);
    dbg.j5_comp2 = conv.NormalizeAngle(comp2_j5);
    dbg.j5_result = q_sols[4];

    if (!isAngleInRange(q_sols[4], minLimitsRad[4], maxLimitsRad[4])) {
        std::cerr << "[Kinematics] IK Failed at J5 limit. Calc: " << conv.RadToDeg(q_sols[4]) 
                  << " deg, Limit: [" << conv.RadToDeg(minLimitsRad[4]) << ", " << conv.RadToDeg(maxLimitsRad[4]) << "]\n";
        dbg.error_reason_msg = "J5 Limit";
        dbg.error_joint_id = 5;
        commit_debug_info();
        return false;
    }

    // --- J4, J6 ---
    double s5 = std::sin(q_sols[4]);
    dbg.j5_singular = false;
    if (std::abs(s5) < std::sin(WRIST_SING_POSE_THRESH)) {
        // Singular
        q_sols[3] = joint_value[3];
        q_sols[5] = std::atan2(-t3t6[0][1], t3t6[0][0]) - q_sols[3];
        dbg.j5_singular = true;
    } else {
        double sign = (s5 >= 0) ? 1.0 : -1.0;
        q_sols[3] = std::atan2(t3t6[2][2] * sign, -t3t6[0][2] * sign);
        q_sols[5] = std::atan2(-t3t6[1][1] * sign, t3t6[1][0] * sign);
    }
    
    dbg.j4_result = q_sols[3];
    dbg.j6_result = q_sols[5];

    // Normalize and check
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        
        // 変更: J6 多回転数の反映
        if (i == 5) { // J6
            if (flags.multi_turn[5] == 2) {
                // 2: 未定(近接解) -> 現在の多回転数(周回)をそのまま引き継ぐ
                // 現在の角度からの最小差分を足し合わせることで、数学的に同じ姿勢のまま近い値をとる
                double diff = conv.NormalizeAngle(q_sols[5] - joint_value[5]);
                q_sols[5] = joint_value[5] + diff;
            } else {
                // -1, 0, 1 の指定を反映 (主値 [-PI, PI] に 2π×n を加算)
                q_sols[5] = conv.NormalizeAngle(q_sols[5]) + 2.0 * PI * flags.multi_turn[5];
            }
        } else {
            // J1〜J5 は通常通り主値をとる
            q_sols[i] = conv.NormalizeAngle(q_sols[i]);
        }
        
        q_sols[i] = truncateValue(q_sols[i]);
        if (!isAngleInRange(q_sols[i], minLimitsRad[i], maxLimitsRad[i])) {
            std::cerr << "[Kinematics] IK Failed at final check for J" << (i+1) << ". Calc: " << conv.RadToDeg(q_sols[i]) 
                      << " deg, Limit: [" << conv.RadToDeg(minLimitsRad[i]) << ", " << conv.RadToDeg(maxLimitsRad[i]) << "]\n";
            dbg.error_reason_msg = "Final Limit Check Failed";
            dbg.error_joint_id = i + 1;
            commit_debug_info();
            return false;
        }
    }

    dbg.success = true;
    dbg.error_reason_msg = "Success";
    commit_debug_info();

    return true;
}

// ==================================================
// IKデバッグ情報の取得 (時系列順にソートして返す)
// ==================================================
std::vector<IkDebugInfo> Kinematics::GetIkDebugData() const {
    std::vector<IkDebugInfo> result;
    int head = ikDbgHead.load(std::memory_order_relaxed);
    
    // リングバッファを古い順から新しい順に格納して返す
    for (int i = 0; i < IK_DBG_MAX; ++i) {
        int idx = (head + i) % IK_DBG_MAX;
        // 初期状態の空データは省く（もし target_flange_pose[0] が完全に0で、フラグ等も初期値ならスキップする等）
        // ここでは単純にすべて返す
        result.push_back(ikDbgBuf[idx]);
    }
    return result;
}

double Kinematics::selectNearValue(double v1, double v2, double base) const {
    auto& conv = Converter::Instance();
    double diff1 = std::abs(conv.NormalizeAngle(base - v1));
    double diff2 = std::abs(conv.NormalizeAngle(base - v2));
    return (diff1 >= diff2) ? v2 : v1;
}

bool Kinematics::isAngleInRange(double val, double min_v, double max_v) const {
    return (val >= min_v && val <= max_v);
}

double Kinematics::truncateValue(double val) const {
    if (std::abs(val) < ZERO_THRESH) return 0.0;
    return val;
}

} // namespace robot_control::app::kinematics