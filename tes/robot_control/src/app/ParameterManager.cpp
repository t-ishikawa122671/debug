#include "app/ParameterManager.hpp"
#include "app/ParameterDefaults.hpp"
#include <iostream>

namespace robot_control::app {

ParameterManager& ParameterManager::Instance() {
    static ParameterManager instance;
    return instance;
}

// --- デフォルト値ロード ---
void ParameterManager::LoadDefaultParams(TargetModule target_module) {
    std::lock_guard<std::mutex> lock(paramMutex);

    // RobotParams の初期化
    if(target_module == TargetModule::MicroArm)
    {
        LoadDefaultRobotParamsMicroArm(robotParams);
    }
    else
    {
        LoadDefaultRobotParamsDynamixel(robotParams);
    }

    // SystemParams の初期化
    LoadDefaultSystemParams(sysParams);
}

// --- 全体アクセス (Getterはconst参照返し) ---

const RobotParams& ParameterManager::GetRobotParams() const {
    // ロックは本来必要だが、RobotParamsの更新頻度と読み出し頻度(毎周期)を考慮し
    // パフォーマンス優先で参照を直接返す設計とする。
    // 厳密なスレッドセーフが必要な場合は呼び出し側でコピーするか、
    // ここでロックしてコピーを返す必要があるが、今回は「読み取りオーバーヘッド低減」を優先。
    // (書き込み中に読み出すと不整合が起きる可能性はあるが、パラメータ変更は非同期イベントと想定)
    return robotParams;
}

const SystemParams& ParameterManager::GetSystemParams() const {
    return sysParams;
}

void ParameterManager::SetRobotParams(const RobotParams& params) {
    std::lock_guard<std::mutex> lock(paramMutex);
    robotParams = params;
}

void ParameterManager::SetSystemParams(const SystemParams& params) {
    std::lock_guard<std::mutex> lock(paramMutex);
    sysParams = params;
}

// --- 個別アクセス (Double) ---

bool ParameterManager::WriteDouble(ParamKey key, double value, int index) {
    std::lock_guard<std::mutex> lock(paramMutex);
    auto& r = robotParams;
    auto& s = sysParams;
    bool idx_ok = (index >= 0 && index < 6); // 基本的にJOINT_NUM

    switch(key) {
        // RobotParams Scalars
        case ParamKey::JspOvrr: r.jsp_ovrr = value; break;
        case ParamKey::JJerkt: r.j_jerkt = value; break;
        case ParamKey::JAcct: r.j_acct = value; break;
        case ParamKey::JSpRatio: r.j_sp_ratio = value; break;
        case ParamKey::TcpJerkt: r.tcp_jerkt = value; break;
        case ParamKey::TcpAcct: r.tcp_acct = value; break;
        case ParamKey::TcpSp: r.tcp_sp = value; break;
        case ParamKey::TcpOriSp: r.tcp_ori_sp = value; break;
        case ParamKey::ReachThLv: r.reach_th_lv = value; break;
        case ParamKey::AglTh: r.agl_th = value; break;
        case ParamKey::TcpPoseTh: r.tcp_pose_th = value; break;
        case ParamKey::ColDet: r.col_det = (int32_t)value; break; // Cast
        case ParamKey::ColLevel: r.col_level = (int32_t)value; break;
        case ParamKey::ColVelLmt: r.col_vel_lmt = value; break;
        case ParamKey::JDect: r.j_dect = value; break;
        case ParamKey::JDob: r.j_dob = (int32_t)value; break;
        case ParamKey::DobLevel: r.dob_level = value; break;
        case ParamKey::TcpSpLmt: r.tcp_sp_lmt = value; break;
        case ParamKey::CpRngTh: r.cp_rng_th = value; break;

        // RobotParams Arrays
        case ParamKey::ColTime: 
            if(index >= 0 && index < 2) r.col_time[index] = (int32_t)value; 
            else return false; 
            break;
        case ParamKey::RngMinUser: if(idx_ok) r.rng_min_user[index] = value; else return false; break;
        case ParamKey::RngMaxUser: if(idx_ok) r.rng_max_user[index] = value; else return false; break;
        case ParamKey::SpMax: if(idx_ok) r.sp_max[index] = value; else return false; break;
        case ParamKey::CurLm: if(idx_ok) r.cur_lm[index] = value; else return false; break;
        case ParamKey::TrqCurFac: if(idx_ok) r.trq_cur_fac[index] = value; else return false; break;
        case ParamKey::GerRat: if(idx_ok) r.ger_rat[index] = value; else return false; break;
        case ParamKey::EncCnt1rev: if(idx_ok) r.enc_cnt_1rev[index] = value; else return false; break;
        
        // SystemParams Scalars
        case ParamKey::ServoCurLim: s.servo_cur_lim = (int32_t)value; break;
        case ParamKey::BrakeLimCnt: s.brake_lim_cnt = (int32_t)value; break;
        case ParamKey::BrakeJspdLim: s.brake_jspd_lim = value; break;

        default: return false; // Not found or Type mismatch
    }
    return true;
}

double ParameterManager::ReadDouble(ParamKey key, int index) const {
    std::lock_guard<std::mutex> lock(paramMutex);
    const auto& r = robotParams;
    const auto& s = sysParams;
    bool idx_ok = (index >= 0 && index < 6);

    switch(key) {
        case ParamKey::JspOvrr: return r.jsp_ovrr;
        case ParamKey::JJerkt: return r.j_jerkt;
        case ParamKey::JAcct: return r.j_acct;
        case ParamKey::JSpRatio: return r.j_sp_ratio;
        case ParamKey::TcpJerkt: return r.tcp_jerkt;
        case ParamKey::TcpAcct: return r.tcp_acct;
        case ParamKey::TcpSp: return r.tcp_sp;
        case ParamKey::TcpOriSp: return r.tcp_ori_sp;
        case ParamKey::ReachThLv: return r.reach_th_lv;
        case ParamKey::AglTh: return r.agl_th;
        case ParamKey::TcpPoseTh: return r.tcp_pose_th;
        case ParamKey::ColDet: return (double)r.col_det;
        case ParamKey::ColLevel: return (double)r.col_level;
        case ParamKey::ColVelLmt: return r.col_vel_lmt;
        case ParamKey::JDect: return r.j_dect;
        case ParamKey::JDob: return (double)r.j_dob;
        case ParamKey::DobLevel: return r.dob_level;
        case ParamKey::TcpSpLmt: return r.tcp_sp_lmt;
        case ParamKey::CpRngTh: return r.cp_rng_th;

        case ParamKey::ColTime: return (index >= 0 && index < 2) ? (double)r.col_time[index] : 0.0;
        case ParamKey::RngMinUser: return idx_ok ? r.rng_min_user[index] : 0.0;
        case ParamKey::RngMaxUser: return idx_ok ? r.rng_max_user[index] : 0.0;
        case ParamKey::SpMax: return idx_ok ? r.sp_max[index] : 0.0;
        case ParamKey::CurLm: return idx_ok ? r.cur_lm[index] : 0.0;
        case ParamKey::TrqCurFac: return idx_ok ? r.trq_cur_fac[index] : 0.0;
        case ParamKey::GerRat: return idx_ok ? r.ger_rat[index] : 0.0;
        case ParamKey::EncCnt1rev: return idx_ok ? r.enc_cnt_1rev[index] : 0.0;

        case ParamKey::ServoCurLim: return (double)s.servo_cur_lim;
        case ParamKey::BrakeLimCnt: return (double)s.brake_lim_cnt;
        case ParamKey::BrakeJspdLim: return s.brake_jspd_lim;
        
        default: return 0.0;
    }
}

// --- 個別アクセス (Int) ---

bool ParameterManager::WriteInt(ParamKey key, int32_t value, int index) {
    std::lock_guard<std::mutex> lock(paramMutex);
    bool idx_ok = (index >= 0 && index < 6);
    
    switch(key) {
        case ParamKey::JInv:
            if(idx_ok) { robotParams.j_inv[index] = (uint32_t)value; return true; }
            break;
        default:
            break;
    }
    return false;
}

int32_t ParameterManager::ReadInt(ParamKey key, int index) const {
    std::lock_guard<std::mutex> lock(paramMutex);
    bool idx_ok = (index >= 0 && index < 6);

    switch(key) {
        case ParamKey::JInv: return idx_ok ? (int32_t)robotParams.j_inv[index] : 0;
        default: return 0;
    }
}

} // namespace robot_control::app