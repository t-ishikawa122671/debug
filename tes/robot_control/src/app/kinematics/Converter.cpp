#include "app/kinematics/Converter.hpp"
#include <cmath>
#include <algorithm>

namespace robot_control::app::kinematics {

Converter& Converter::Instance() {
    static Converter instance;
    return instance;
}

// --- 単位変換 ---
double Converter::DegToRad(double deg) const { return deg * DEG_TO_RAD; }
double Converter::RadToDeg(double rad) const { return rad * RAD_TO_DEG; }
double Converter::MmToM(double mm) const { return mm * MM_TO_M; }
double Converter::MToMm(double m) const { return m * M_TO_MM; }

JointVector Converter::DegToRad(const JointVector& deg) const {
    JointVector rad;
    for(size_t i=0; i<JOINT_NUM_RC; ++i) rad[i] = deg[i] * DEG_TO_RAD;
    return rad;
}
JointVector Converter::RadToDeg(const JointVector& rad) const {
    JointVector deg;
    for(size_t i=0; i<JOINT_NUM_RC; ++i) deg[i] = rad[i] * RAD_TO_DEG;
    return deg;
}
Vector3 Converter::MmToM(const Vector3& mm) const {
    return {mm[0]*MM_TO_M, mm[1]*MM_TO_M, mm[2]*MM_TO_M};
}
Vector3 Converter::MToMm(const Vector3& m) const {
    return {m[0]*M_TO_MM, m[1]*M_TO_MM, m[2]*M_TO_MM};
}

double Converter::NormalizeAngle(double angle) const {
    // (angle + PI) % 2PI - PI
    // C++のfmodは負の数を返すことがあるため注意
    double a = std::fmod(angle + PI, 2.0 * PI);
    if (a < 0) a += 2.0 * PI;
    return a - PI;
}

// --- 姿勢変換 ---

RotMatrix Converter::AxisAngleToRotMatrix(const Vector3& axis_angle) const {
    // ロドリゲスの回転公式
    double angle = std::sqrt(axis_angle[0]*axis_angle[0] + axis_angle[1]*axis_angle[1] + axis_angle[2]*axis_angle[2]);
    if (angle < 1e-9) {
        return {{{1,0,0},{0,1,0},{0,0,1}}}; // Identity
    }

    double x = axis_angle[0] / angle;
    double y = axis_angle[1] / angle;
    double z = axis_angle[2] / angle;
    double c = std::cos(angle);
    double s = std::sin(angle);
    double c1 = 1.0 - c;

    RotMatrix R;
    R[0][0] = c + x*x*c1;    R[0][1] = x*y*c1 - z*s;  R[0][2] = x*z*c1 + y*s;
    R[1][0] = y*x*c1 + z*s;  R[1][1] = c + y*y*c1;    R[1][2] = y*z*c1 - x*s;
    R[2][0] = z*x*c1 - y*s;  R[2][1] = z*y*c1 + x*s;  R[2][2] = c + z*z*c1;
    return R;
}

Vector3 Converter::RotMatrixToAxisAngle(const RotMatrix& R) const {
#ifdef USE_ROBUST_AXIS_ANGLE
    // =========================================================
    // 【新ロジック】クォータニオン経由の特異点フリーな堅牢アルゴリズム
    // =========================================================
    double w, x, y, z;
    double trace = R[0][0] + R[1][1] + R[2][2];

    if (trace > 0.0) {
        double s = std::sqrt(trace + 1.0) * 2.0; 
        w = 0.25 * s;
        x = (R[2][1] - R[1][2]) / s;
        y = (R[0][2] - R[2][0]) / s;
        z = (R[1][0] - R[0][1]) / s;
    } else if ((R[0][0] > R[1][1]) && (R[0][0] > R[2][2])) {
        double s = std::sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0; 
        w = (R[2][1] - R[1][2]) / s;
        x = 0.25 * s;
        y = (R[0][1] + R[1][0]) / s;
        z = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] > R[2][2]) {
        double s = std::sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0; 
        w = (R[0][2] - R[2][0]) / s;
        x = (R[0][1] + R[1][0]) / s;
        y = 0.25 * s;
        z = (R[1][2] + R[2][1]) / s;
    } else {
        double s = std::sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0; 
        w = (R[1][0] - R[0][1]) / s;
        x = (R[0][2] + R[2][0]) / s;
        y = (R[1][2] + R[2][1]) / s;
        z = 0.25 * s;
    }

    w = std::max(-1.0, std::min(1.0, w));
    double angle = 2.0 * std::acos(w);
    double sin_half_theta = std::sqrt(1.0 - w * w);

    Vector3 vec = {0.0, 0.0, 0.0};
    if (sin_half_theta > 1e-6) {
        double factor = angle / sin_half_theta;
        vec[0] = x * factor;
        vec[1] = y * factor;
        vec[2] = z * factor;
    }
    return vec;

#else
    // =========================================================
    // 【旧ロジック】ご提示いただいた元のコード
    // =========================================================
    // 回転行列 -> 軸角度
    double trace = R[0][0] + R[1][1] + R[2][2];
    double angle = std::acos(std::max(-1.0, std::min(1.0, (trace - 1.0) / 2.0)));
    
    Vector3 vec = {0.0, 0.0, 0.0};

    // 0度付近 (回転なし)
    if (std::abs(angle) < 1e-9) {
        return vec;
    }

    // 180度付近の特異点対策
    // sin(angle) が非常に小さい場合、割り算で値が爆発するため分岐する
    if (std::abs(angle - M_PI) < 1e-3) {
        // 対角成分から軸の大きさの二乗を計算
        double x2 = (R[0][0] + 1.0) / 2.0;
        double y2 = (R[1][1] + 1.0) / 2.0;
        double z2 = (R[2][2] + 1.0) / 2.0;

        // 最大成分を持つ軸を主軸として符号を決定
        if (x2 >= y2 && x2 >= z2) {
            double x = std::sqrt(std::max(0.0, x2));
            vec[0] = x * angle;
            vec[1] = angle * (R[0][1] + R[1][0]) / (2.0 * x); // x != 0
            vec[2] = angle * (R[0][2] + R[2][0]) / (2.0 * x);
        } else if (y2 >= z2) {
            double y = std::sqrt(std::max(0.0, y2));
            vec[0] = angle * (R[0][1] + R[1][0]) / (2.0 * y);
            vec[1] = y * angle;
            vec[2] = angle * (R[1][2] + R[2][1]) / (2.0 * y);
        } else {
            double z = std::sqrt(std::max(0.0, z2));
            vec[0] = angle * (R[0][2] + R[2][0]) / (2.0 * z);
            vec[1] = angle * (R[1][2] + R[2][1]) / (2.0 * z);
            vec[2] = z * angle;
        }
        
        // 軸の向き（符号）を反対称成分の傾向に合わせて補正（必要な場合）
        // ただし180度ジャストでは反対称成分が0になるため、上記計算が最も安定します。
        // 回転ベクトルとしては 180度 と -180度 は同じ姿勢を表すため、
        // この計算で得られる正の向きのベクトルで幾何学的には問題ありません。
        
        return vec;
    }
    
    // 通常ケース (0 < angle < 180) - 元の処理
    double factor = angle / (2.0 * std::sin(angle));
    vec[0] = (R[2][1] - R[1][2]) * factor;
    vec[1] = (R[0][2] - R[2][0]) * factor;
    vec[2] = (R[1][0] - R[0][1]) * factor;
    return vec;
#endif
}

RotMatrix Converter::EulerAngleToRotMatrix(const Vector3& euler) const {
    // ZYX Euler (A=Z, B=Y, C=X in Python code context, but function says ZYX)
    // Python Code: sx, sy, sz = sin(euler), cx, cy, cz = cos(euler)
    // Matrix constructed seems to be Rz * Ry * Rx order? 
    // Wait, Python code: 
    // [cz*cy, cz*sy*sx - sz*cx, ...] -> This is Rz(sz,cz) * Ry(sy,cy) * Rx(sx,cx) standard ZYX.
    // euler[0]=X(A), euler[1]=Y(B), euler[2]=Z(C) argument order?
    // In kinematics.py: X,Y,Z,A,B,C indices. A,B,C are passed.
    // Assuming euler vector is {A, B, C} corresponds to rotation around X, Y, Z ?
    // No, kinematics.py comment says "A,B,C = 3,4,5".
    // Usually A=Roll(X), B=Pitch(Y), C=Yaw(Z).
    
    // Following Python Implementation:
    // euler_angle argument is passed as [A, B, C]
    double sx = std::sin(euler[0]), cx = std::cos(euler[0]);
    double sy = std::sin(euler[1]), cy = std::cos(euler[1]);
    double sz = std::sin(euler[2]), cz = std::cos(euler[2]);

    RotMatrix R;
    R[0][0] = cz*cy;              R[0][1] = cz*sy*sx - sz*cx;   R[0][2] = cz*sy*cx + sz*sx;
    R[1][0] = sz*cy;              R[1][1] = sz*sy*sx + cz*cx;   R[1][2] = sz*sy*cx - cz*sx;
    R[2][0] = -sy;                R[2][1] = cy*sx;              R[2][2] = cy*cx;
    return R;
}

Vector3 Converter::RotMatrixToEulerAngle(const RotMatrix& R) const {
    Vector3 euler = {0,0,0};
    euler[1] = std::asin(std::max(-1.0, std::min(1.0, -R[2][0])));
    
    if (std::abs(std::abs(euler[1]) - PI/2.0) < 1e-6) {
        // Gimbal lock
        euler[0] = 0.0;
        euler[2] = std::atan2(R[0][1], R[1][1]);
    } else {
        euler[0] = std::atan2(R[2][1], R[2][2]);
        euler[2] = std::atan2(R[1][0], R[0][0]);
    }
    return euler;
}

Vector3 Converter::EulerAngleToAxisAngle(const Vector3& euler) const {
    return RotMatrixToAxisAngle(EulerAngleToRotMatrix(euler));
}

Vector3 Converter::AxisAngleToEulerAngle(const Vector3& axis_angle) const {
    return RotMatrixToEulerAngle(AxisAngleToRotMatrix(axis_angle));
}

Vector3 Converter::AddAxisAngle(const Vector3& before, const Vector3& d_rot) const {
    RotMatrix Rb = AxisAngleToRotMatrix(before);
    RotMatrix Rd = AxisAngleToRotMatrix(d_rot);
    RotMatrix Res = MatMul(Rb, Rd);
    return RotMatrixToAxisAngle(Res);
}

Vector3 Converter::SubAxisAngle(const Vector3& before, const Vector3& after) const {
    RotMatrix Rb = AxisAngleToRotMatrix(before);
    RotMatrix Ra = AxisAngleToRotMatrix(after);
    // R_diff = Rb.T * Ra
    RotMatrix Rb_t = MatTranspose(Rb);
    RotMatrix R_diff = MatMul(Rb_t, Ra);
    return RotMatrixToAxisAngle(R_diff);
}

// --- 座標系変換 ---

TcpPose Converter::FlangeToTcp(const TcpPose& flange_pose, const TcpPose& tool_offset) const {
    // Pos(3) + AxisAngle(3)
    Vector3 f_pos = {flange_pose[0], flange_pose[1], flange_pose[2]};
    Vector3 f_rot = {flange_pose[3], flange_pose[4], flange_pose[5]};
    Vector3 t_pos = {tool_offset[0], tool_offset[1], tool_offset[2]};
    Vector3 t_rot = {tool_offset[3], tool_offset[4], tool_offset[5]};

    RotMatrix R_f = AxisAngleToRotMatrix(f_rot);
    
    // offset_pos_in_base = R_f * t_pos
    Vector3 offset_base = MatVecMul(R_f, t_pos);
    
    TcpPose tcp;
    // Pos = f_pos + offset_base
    tcp[0] = f_pos[0] + offset_base[0];
    tcp[1] = f_pos[1] + offset_base[1];
    tcp[2] = f_pos[2] + offset_base[2];
    
    // Rot = f_rot + t_rot
    Vector3 res_rot = AddAxisAngle(f_rot, t_rot);
    tcp[3] = res_rot[0];
    tcp[4] = res_rot[1];
    tcp[5] = res_rot[2];
    
    return tcp;
}

TcpPose Converter::TcpToFlange(const TcpPose& tcp_pose, const TcpPose& tool_offset) const {
    Vector3 tcp_p = {tcp_pose[0], tcp_pose[1], tcp_pose[2]};
    Vector3 tcp_r = {tcp_pose[3], tcp_pose[4], tcp_pose[5]};
    Vector3 t_pos = {tool_offset[0], tool_offset[1], tool_offset[2]};
    Vector3 t_rot = {tool_offset[3], tool_offset[4], tool_offset[5]};

    // f_rot = tcp_rot - tool_rot
    Vector3 f_rot_vec = SubAxisAngle(t_rot, tcp_r);
    
    RotMatrix R_f = AxisAngleToRotMatrix(f_rot_vec);
    Vector3 offset_base = MatVecMul(R_f, t_pos);

    TcpPose flange;
    flange[0] = tcp_p[0] - offset_base[0];
    flange[1] = tcp_p[1] - offset_base[1];
    flange[2] = tcp_p[2] - offset_base[2];
    flange[3] = f_rot_vec[0];
    flange[4] = f_rot_vec[1];
    flange[5] = f_rot_vec[2];

    return flange;
}

TcpPose Converter::GuiToInternal(const std::array<double, 6>& gui_pose) const {
    TcpPose internal;
    // Pos: mm -> m
    internal[0] = MmToM(gui_pose[0]);
    internal[1] = MmToM(gui_pose[1]);
    internal[2] = MmToM(gui_pose[2]);
    
    // Rot: Euler(deg) -> AxisAngle(rad)
    Vector3 euler_deg = {gui_pose[3], gui_pose[4], gui_pose[5]};
    Vector3 euler_rad = {DegToRad(euler_deg[0]), DegToRad(euler_deg[1]), DegToRad(euler_deg[2])};
    Vector3 axis = EulerAngleToAxisAngle(euler_rad);
    internal[3] = axis[0];
    internal[4] = axis[1];
    internal[5] = axis[2];
    
    return internal;
}

std::array<double, 6> Converter::InternalToGui(const TcpPose& internal_pose) const {
    std::array<double, 6> gui;
    // Pos: m -> mm
    gui[0] = MToMm(internal_pose[0]);
    gui[1] = MToMm(internal_pose[1]);
    gui[2] = MToMm(internal_pose[2]);
    
    // Rot: AxisAngle(rad) -> Euler(deg)
    Vector3 axis = {internal_pose[3], internal_pose[4], internal_pose[5]};
    Vector3 euler_rad = AxisAngleToEulerAngle(axis);
    gui[3] = RadToDeg(euler_rad[0]);
    gui[4] = RadToDeg(euler_rad[1]);
    gui[5] = RadToDeg(euler_rad[2]);
    
    return gui;
}

Vector3 Converter::SlerpAxisAngle(const Vector3& start, const Vector3& end, double t) const {
    // -----------------------------------------------------
    // 1. AxisAngle -> Quaternion (w, x, y, z)
    // -----------------------------------------------------
    auto toQuat = [](const Vector3& v) -> std::array<double, 4> {
        double theta = std::sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
        if (theta < 1e-9) {
            return {1.0, 0.0, 0.0, 0.0}; // Identity
        }
        double half_theta = theta / 2.0;
        double s = std::sin(half_theta);
        // w, x, y, z
        return { std::cos(half_theta), (v[0]/theta)*s, (v[1]/theta)*s, (v[2]/theta)*s };
    };

    std::array<double, 4> q1 = toQuat(start);
    std::array<double, 4> q2 = toQuat(end);

    // -----------------------------------------------------
    // 2. Quaternion Slerp
    // -----------------------------------------------------
    // 内積計算 (cosΩ)
    double dot = q1[0]*q2[0] + q1[1]*q2[1] + q1[2]*q2[2] + q1[3]*q2[3];

    // 最短経路を選択 (内積が負なら片方を反転)
    if (dot < 0.0) {
        for(int i=0; i<4; ++i) q2[i] = -q2[i];
        dot = -dot;
    }

    // 補間結果用クォータニオン
    std::array<double, 4> q_res;

    // 角度が非常に小さい場合 (dotが1に近い) は線形補間で近似 (ゼロ除算防止)
    if (dot > 0.9995) {
        for(int i=0; i<4; ++i) {
            q_res[i] = q1[i] + t * (q2[i] - q1[i]);
        }
        // 正規化
        double n = 0.0;
        for(double val : q_res) n += val*val;
        n = std::sqrt(n);
        for(int i=0; i<4; ++i) q_res[i] /= n;
    } 
    else {
        // 通常のSlerp
        // q(t) = (sin((1-t)Ω) / sinΩ) * q1 + (sin(tΩ) / sinΩ) * q2
        double theta_0 = std::acos(dot);        // Ω
        double sin_theta_0 = std::sin(theta_0); // sinΩ
        
        double s0 = std::sin((1.0 - t) * theta_0) / sin_theta_0;
        double s1 = std::sin(t * theta_0) / sin_theta_0;

        for(int i=0; i<4; ++i) {
            q_res[i] = s0 * q1[i] + s1 * q2[i];
        }
    }

    // -----------------------------------------------------
    // 3. Quaternion -> AxisAngle
    // -----------------------------------------------------
    // q_res = [w, x, y, z]
    // angle = 2 * acos(w)
    // axis = [x, y, z] / sin(angle/2)
    
    // w成分を -1~1 にクランプ (数値誤差対策)
    double w = std::max(-1.0, std::min(1.0, q_res[0]));
    double angle = 2.0 * std::acos(w);
    
    double sin_half_theta = std::sqrt(1.0 - w*w); // sin(angle/2)

    if (sin_half_theta < 1e-9) {
        return {0.0, 0.0, 0.0};
    }

    Vector3 res_vec;
    res_vec[0] = (q_res[1] / sin_half_theta) * angle;
    res_vec[1] = (q_res[2] / sin_half_theta) * angle;
    res_vec[2] = (q_res[3] / sin_half_theta) * angle;

    return res_vec;
}

// --- Helpers ---
RotMatrix Converter::MatMul(const RotMatrix& A, const RotMatrix& B) const {
    RotMatrix C = {};
    for(int i=0; i<3; ++i) {
        for(int j=0; j<3; ++j) {
            for(int k=0; k<3; ++k) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    return C;
}

RotMatrix Converter::MatTranspose(const RotMatrix& A) const {
    RotMatrix T;
    for(int i=0; i<3; ++i)
        for(int j=0; j<3; ++j)
            T[i][j] = A[j][i];
    return T;
}

Vector3 Converter::MatVecMul(const RotMatrix& A, const Vector3& v) const {
    Vector3 res = {0,0,0};
    for(int i=0; i<3; ++i)
        for(int j=0; j<3; ++j)
            res[i] += A[i][j] * v[j];
    return res;
}

} // namespace robot_control::app::kinematics