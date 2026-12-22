#ifndef APP_PARAMETER_DEFAULTS_HPP
#define APP_PARAMETER_DEFAULTS_HPP

#include "shared_spec.hpp"
#include <algorithm> // for std::copy

namespace robot_control::app {

// パラメータ仕様書に基づくデフォルト値設定関数（Dynamixelアーム用）
inline void LoadDefaultRobotParamsDynamixel(RobotParams& p) {
    p.jsp_ovrr       = 100.0;  // JspOvrr -> jsp_ovrr
    p.j_jerkt        = 0.075;  // JJerkt -> j_jerkt
    p.j_acct         = 0.25;   // JAcct -> j_acct
    p.j_sp_ratio     = 100.0;  // JSpRatio -> j_sp_ratio
    p.tcp_jerkt      = 0.075;  // TcpJerkt -> tcp_jerkt
    p.tcp_acct       = 0.25;   // TcpAcct -> tcp_acct
    p.tcp_sp         = 150.0;  // TcpSp -> tcp_sp
    p.tcp_ori_sp     = 40.0;   // TcpOriSp -> tcp_ori_sp
    p.reach_th_lv    = 1.0;    // ReachThLv -> reach_th_lv
    p.agl_th         = 3.0;  // AglTh -> agl_th        //Dynamixel向けに一時的に緩和
    p.tcp_pose_th    = 0.2;    // TcpPoseTh -> tcp_pose_th  //Dynamixel向けに一時的に緩和
    
    p.col_det        = 1;      // ColDet -> col_det
    p.col_level      = 5;      // ColLevel -> col_level
    p.col_time[0]    = 40;     // ColTime -> col_time
    p.col_time[1]    = 40;
    p.col_vel_lmt    = 20;     // ColVelLmt -> col_vel_lmt

    double rng_min[] = {-165.1, -55.1, -90.1, -160.1, -120.1, -360.1};
    double rng_max[] = { 165.1,  135.1,  70.1,  160.1,  120.1,  360.1};
    for(int i=0; i<6; ++i) {
        p.rng_min_user[i] = rng_min[i];
        p.rng_max_user[i] = rng_max[i];
    }

    p.j_dect = 0.1;

    double sp_max[] = {360.0, 220.0, 280.0, 720.0, 720.0, 720.0};
    double cur_lm[] = {2.5, 2.83, 2.12, 1.27, 1.27, 0.99};
    double trq_fac[] = {0.2777778, 0.2777778, 0.2773925, 0.1533272, 0.1533272, 0.1533272};
    double ger_rat[] = {45.0, 81.0, 45.0, 25.0, 25.0, 25.0};
    double enc_cnt[] = {15000.0, 15000.0, 16000.0, 16000.0, 16000.0, 16000.0};
    // 仕様書の JINV デフォルト値: 1, 1, 0, 1, 0, 1
    uint32_t j_inv[] = {0, 1, 0, 0, 0, 1};       //DynamixelArm向けに一時的に変更

    for(int i=0; i<6; ++i) {
        p.sp_max[i]       = sp_max[i];      // SpMax -> sp_max
        p.cur_lm[i]       = cur_lm[i];      // CurLm -> cur_lm
        p.trq_cur_fac[i]  = trq_fac[i];     // TrqCurFac -> trq_cur_fac
        p.ger_rat[i]      = ger_rat[i];     // GerRat -> ger_rat
        p.enc_cnt_1rev[i] = enc_cnt[i];     // EncCnt1rev -> enc_cnt_1rev
        p.j_inv[i]        = j_inv[i];       // JInv -> j_inv
    }

    p.j_dob       = 0;     // JDob -> j_dob
    p.dob_level   = 80;    // DobLevel -> dob_level
    p.tcp_sp_lmt  = 250.0; // TcpSpLmt -> tcp_sp_lmt
    p.cp_rng_th   = 0.0;   // CpRngTh -> cp_rng_th

    // DBUG params init to 0 or spec defaults
    double dbug1[] = {1,0,0,0,0,0};
    for(int i=0; i<6; ++i) {
        p.dbug_1[i] = dbug1[i];
        p.dbug_2[i] = 0;
        p.dbug_3[i] = 0;
        p.dbug_4[i] = 0;
        p.dbug_5[i] = 0;
    }
}

// パラメータ仕様書に基づくデフォルト値設定関数（マイクロアーム用）
inline void LoadDefaultRobotParamsMicroArm(RobotParams& p) {
    p.jsp_ovrr       = 100.0;  // JspOvrr -> jsp_ovrr
    p.j_jerkt        = 0.075;  // JJerkt -> j_jerkt
    p.j_acct         = 0.25;   // JAcct -> j_acct
    p.j_sp_ratio     = 100.0;  // JSpRatio -> j_sp_ratio
    p.tcp_jerkt      = 0.075;  // TcpJerkt -> tcp_jerkt
    p.tcp_acct       = 0.25;   // TcpAcct -> tcp_acct
    p.tcp_sp         = 150.0;  // TcpSp -> tcp_sp
    p.tcp_ori_sp     = 40.0;   // TcpOriSp -> tcp_ori_sp
    p.reach_th_lv    = 1.0;    // ReachThLv -> reach_th_lv
    p.agl_th         = 1.0;    // AglTh -> agl_th
    p.tcp_pose_th    = 0.2;    // TcpPoseTh -> tcp_pose_th  //値は保留
    
    p.col_det        = 1;      // ColDet -> col_det
    p.col_level      = 5;      // ColLevel -> col_level
    p.col_time[0]    = 40;     // ColTime -> col_time
    p.col_time[1]    = 40;
    p.col_vel_lmt    = 20;     // ColVelLmt -> col_vel_lmt

    // Aligned to the micro_arm_description URDF limits (+0.1 deg margin).
    // Previous robot_control defaults, kept for reference:
    // double rng_min[] = {-165.1, -100.1, -90.1, -165.1, -120.1, -360.1};
    // double rng_max[] = { 165.1,  110.1,  65.1,  165.1,  120.1,  360.1};
    double rng_min[] = {-165.1, -50.1, -95.1, -165.1, -120.1, -360.1};
    double rng_max[] = { 165.1, 110.1,  40.1,  165.1,  120.1,  360.1};
    for(int i=0; i<6; ++i) {
        p.rng_min_user[i] = rng_min[i];
        p.rng_max_user[i] = rng_max[i];
    }

    p.j_dect = 0.1;

    double sp_max[] = {215.0, 41.0, 125.0, 340.0, 380.0, 410.0};
    double cur_lm[] = {2.5, 2.83, 2.12, 1.27, 1.27, 0.99};
    double trq_fac[] = {0.2777778, 0.2777778, 0.2773925, 0.1533272, 0.1533272, 0.1533272};
    double ger_rat[] = {45.0, 81.0, 45.0, 25.0, 25.0, 25.0};
    double enc_cnt[] = {15000.0, 15000.0, 16000.0, 16000.0, 16000.0, 16000.0};
    // 仕様書の JINV デフォルト値: 1, 1, 0, 1, 0, 1
    uint32_t j_inv[] = {1, 1, 0, 1, 0, 1};

    for(int i=0; i<6; ++i) {
        p.sp_max[i]       = sp_max[i];      // SpMax -> sp_max
        p.cur_lm[i]       = cur_lm[i];      // CurLm -> cur_lm
        p.trq_cur_fac[i]  = trq_fac[i];     // TrqCurFac -> trq_cur_fac
        p.ger_rat[i]      = ger_rat[i];     // GerRat -> ger_rat
        p.enc_cnt_1rev[i] = enc_cnt[i];     // EncCnt1rev -> enc_cnt_1rev
        p.j_inv[i]        = j_inv[i];       // JInv -> j_inv
    }

    p.j_dob       = 0;     // JDob -> j_dob
    p.dob_level   = 80;    // DobLevel -> dob_level
    p.tcp_sp_lmt  = 250.0; // TcpSpLmt -> tcp_sp_lmt
    p.cp_rng_th   = 0.0;   // CpRngTh -> cp_rng_th

    // DBUG params init to 0 or spec defaults
    double dbug1[] = {1,0,0,0,0,0};
    for(int i=0; i<6; ++i) {
        p.dbug_1[i] = dbug1[i];
        p.dbug_2[i] = 0;
        p.dbug_3[i] = 0;
        p.dbug_4[i] = 0;
        p.dbug_5[i] = 0;
    }
}

inline void LoadDefaultSystemParams(SystemParams& p) {
    // 必要なものだけ抜粋して設定、他は0埋めされている前提
    // 必要なら仕様書に基づき追記
    p.gpio_in_num    = 16;       // GpioInNum -> gpio_in_num
    p.gpio_out_num   = 16;       // GpioOutNum -> gpio_out_num
    p.servo_cur_lim  = 54000001; // ServoCurLim -> servo_cur_lim
    p.brake_lim_cnt  = 340;      // BrakeLimCnt -> brake_lim_cnt
    p.brake_jspd_lim = 3.8;      // BrakeJspdLim -> brake_jspd_lim
}

} // namespace robot_control::app

#endif // APP_PARAMETER_DEFAULTS_HPP