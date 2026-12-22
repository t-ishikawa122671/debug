#include "app/Executor.hpp"
#include "app/kinematics/Converter.hpp"
#include "app/ParameterManager.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include "CommandDef.hpp"
#include "CommandStruct.hpp"
#include <iostream>

namespace robot_control::app {

using namespace kinematics;
using namespace command;

// ハンドラ実装: 関節角指令 (PTP)
CommandAcceptance Executor::handleJointAngleCmd(const Command& cmd, const RobotCurrentState& current_state) {
    std::cout << "[Executor] handleJointAngleCmd (PTP Joint)\n";

    // 0. 最新パラメータの取得 (ParameterManager利用)
    const auto& currentParams = ParameterManager::Instance().GetRobotParams();

    // 1. 引数解析
    const auto* req = reinterpret_cast<const grp_2xxx::JointAngleCmd*>(cmd.payload);
    JointVector goal_deg;
    std::cout << "  Goal(deg): ";
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        goal_deg[i] = req->angles[i];
        std::cout << goal_deg[i] << " ";
    }
    std::cout << "\n";
    
    // 到達閾値緩和フラグ
    bool relax_threshold = req->relax_threshold;

    auto& conv = Converter::Instance();
    auto& kine = Kinematics::Instance();
    JointVector goal_rad = conv.DegToRad(goal_deg);

    // 2. 可動域チェック
    auto check = kine.CheckJointLimits(goal_rad);
    if (!check.IsValid) {
        lastErrorMsg = "Joint Limit Error: J" + std::to_string(check.ErrorJointId);
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Joint Limit Error");
    }

    // 3. 動作パラメータ決定 (最新パラメータ使用)
    // 速度: (%) -> Ratio (0.0 - 1.0) に変換
    double speed_ratio = currentParams.jsp_ovrr / 100.0;

    // 加速時間: パラメータ設定値 No.3 j_acct
    double acc_time = currentParams.j_acct;

    // ジャーク時間: j_jerkt (PTP用)
    double jerk_time = currentParams.j_jerkt;

    // 4. 到達判定閾値の決定
    // パラメータ設定値 No.10 agl_th [deg]
    double angle_th_deg = currentParams.agl_th; 
    if (relax_threshold) {
        // 緩和時はパラメータの係数倍にする (例: 10倍)
        angle_th_deg *= 10.0; 
    }
    double angle_th_rad = conv.DegToRad(angle_th_deg);

    std::cout << "  Speed ratio:" << speed_ratio << " Acc:" << acc_time << "s JerkT:" << jerk_time << "s\n";

    // 5. 高精度移動フラグの確認
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        intent.HighPrecisionTarget[i] = req->high_precision_target[i];
        intent.TogglePrecisionControl[i] = 0;
    }

    // 6. 軌道生成設定 & 開始
    trajCalc.SetConvergenceThresholds(angle_th_rad);

    if (trajCalc.StartPtp(this->setpoint.Angles, goal_rad, speed_ratio, acc_time, jerk_time)) {
        this->state = ExecutorState::MOVING_PTP;
        activeAsyncTransactionId = cmd.transaction_id;
        activeAsyncType = cmd.type;
        isAsyncExecuting = true;
        std::cout << "  -> Trajectory Started (MOVING_PTP)\n";
        return CommandAcceptance::Async();
    } else {
        lastErrorMsg = "Trajectory Generation Failed";
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Trajectory Generation Failed");
    }
}

// ハンドラ実装: 手先位置指令 (LIN)
CommandAcceptance Executor::handleTcpPoseCmd(const Command& cmd, const RobotCurrentState& current_state) {
    std::cout << "[Executor] handleTcpPoseCmd (PTP/LIN Pose)\n";

    const auto& currentParams = ParameterManager::Instance().GetRobotParams();
    const auto* req = reinterpret_cast<const grp_2xxx::TcpPoseCmd*>(cmd.payload);

    std::array<double, 6> goal_pose_gui = {
        req->x, req->y, req->z, req->a, req->b, req->c
    };

    std::cout << "  Goal Pose: ";
    for(auto v : goal_pose_gui) std::cout << v << " ";
    std::cout << "\n";
    
    bool relax_threshold = req->relax_threshold;
    
    // 姿勢指定詳細の読み出し
    uint8_t shoulder_state = req->shoulder_state;
    uint8_t elbow_state = req->elbow_state;
    uint8_t wrist_state = req->wrist_state;
    std::array<int8_t, JOINT_NUM_RC> multi_turn;
    for(int i=0; i<JOINT_NUM_RC; ++i) multi_turn[i] = req->multi_turn[i];
    
    // 姿勢フラグの構築
    PoseFlags target_flags;
    target_flags.shoulder = shoulder_state;
    target_flags.elbow = elbow_state;
    target_flags.wrist = wrist_state;
    target_flags.multi_turn = multi_turn;

    auto& conv = Converter::Instance();
    auto& kine = Kinematics::Instance();
    TcpPose goal_internal = conv.GuiToInternal(goal_pose_gui);

    double angle_th_deg = currentParams.agl_th;
    if (relax_threshold) angle_th_deg *= 10.0;
    double angle_th_rad = conv.DegToRad(angle_th_deg);

    for(int i=0; i<JOINT_NUM_RC; ++i) {
        intent.HighPrecisionTarget[i] = req->high_precision_target[i];
        intent.TogglePrecisionControl[i] = 0;
    }
    trajCalc.SetConvergenceThresholds(angle_th_rad);

    std::cout << "  [Target Info] TCP Pose (GUI) : X:" << goal_pose_gui[0] << " Y:" << goal_pose_gui[1] 
              << " Z:" << goal_pose_gui[2] << " Rx:" << goal_pose_gui[3] 
              << " Ry:" << goal_pose_gui[4] << " Rz:" << goal_pose_gui[5] << "\n";
    std::cout << "  [Target Info] Posture Flags  : Shoulder:" << (int)target_flags.shoulder 
              << " Elbow:" << (int)target_flags.elbow 
              << " Wrist:" << (int)target_flags.wrist << " MT:[";
    for(int i=0; i<JOINT_NUM_RC; ++i) std::cout << (int)target_flags.multi_turn[i] << (i==JOINT_NUM_RC-1 ? "" : ",");
    std::cout << "]\n";

    if (req->interp_mode == 0) {
        // --- PTP動作 (関節補間) ---
        JointVector goal_joint_rad;
        if (!kine.InverseKinematics(goal_internal, this->setpoint.Angles, target_flags, goal_joint_rad)) {
            lastErrorMsg = "IK Failed (Target out of reach)";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "IK Failed");
        }

        auto check = kine.CheckJointLimits(goal_joint_rad);
        if (!check.IsValid) {
            lastErrorMsg = "Joint Limit Error: J" + std::to_string(check.ErrorJointId);
            std::cerr << "  -> REJECT: " << lastErrorMsg << "\n"
                      << "     Calculated Target: " << check.CurrentValDeg << " [deg] is OUT of range [" 
                      << check.MinLimitDeg << " to " << check.MaxLimitDeg << "]\n";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Joint Limit Error");
        }

        double speed_ratio = currentParams.jsp_ovrr / 100.0;
        double acc_time = currentParams.j_acct;
        double jerk_time = currentParams.j_jerkt;
        std::cout << "  [PTP] Speed ratio:" << speed_ratio << " Acc:" << acc_time << "s JerkT:" << jerk_time << "s\n";

        if (trajCalc.StartPtp(this->setpoint.Angles, goal_joint_rad, speed_ratio, acc_time, jerk_time)) {
            this->state = ExecutorState::MOVING_PTP;
            activeAsyncTransactionId = cmd.transaction_id;
            activeAsyncType = cmd.type;
            isAsyncExecuting = true;
            std::cout << "  -> Trajectory Started (MOVING_PTP)\n";
            return CommandAcceptance::Async();
        } else {
            lastErrorMsg = "PTP Trajectory Generation Failed";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "PTP Traj Failed");
        }

    } else if (req->interp_mode == 1) {
        // --- LIN動作 (直線補間) ---
        double max_vel_m_s = conv.MmToM(currentParams.tcp_sp);
        double acc_time = currentParams.tcp_acct;
        double jerk_time = currentParams.tcp_jerkt;
        std::cout << "  [LIN] MaxVel:" << max_vel_m_s << "m/s Acc:" << acc_time << "s JerkT:" << jerk_time << "s\n";

        if (trajCalc.StartLin(this->setpoint.Angles, goal_internal, max_vel_m_s, acc_time, jerk_time)) {
            this->state = ExecutorState::MOVING_LIN;
            activeAsyncTransactionId = cmd.transaction_id;
            activeAsyncType = cmd.type;
            isAsyncExecuting = true;
            std::cout << "  -> Trajectory Started (MOVING_LIN)\n";
            return CommandAcceptance::Async();
        } else {
            lastErrorMsg = "LIN Trajectory Generation Failed";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "LIN Traj Failed");
        }
    } else {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Invalid Interp Mode");
    }
}

// =========================================================================
// JOGインチング操作関連ハンドラ
// =========================================================================
CommandAcceptance Executor::handleJogInchingCmd(const Command& cmd, const RobotCurrentState& current_state) {
    std::cout << "\n[Executor] handleJogInchingCmd (JOG Inching)\n";

    const auto* req = reinterpret_cast<const grp_2xxx::JogInchingCmd*>(cmd.payload);
    auto& conv = Converter::Instance();
    auto& kine = Kinematics::Instance();

    // ログ強化: 受信内容のダンプ
    std::cout << "  Coord Select : " << (int)req->coord_select << "\n";
    std::cout << "  Step Select  : " << (int)req->step_select << "\n";
    std::cout << "  Motion Set   : ";
    for (int i = 0; i < 6; ++i) std::cout << (int)req->motion_settings[i] << " ";
    std::cout << "\n";

    // 1. 座標系チェック
    if (req->coord_select == 0) {
        lastErrorMsg = "Tool coordinate jog not supported yet";
        std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_NOT_IMPLEMENTED, "Tool coord not supported");
    } else if (req->coord_select > 2) {
        lastErrorMsg = "Invalid coord select";
        std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Invalid coord select");
    }

    // 2. ステップ量の決定 (暫定値および仕様値)
    double step_val = 0.0;
    switch (req->step_select) {
        // --- 暫定追加値 ---
        case 1:   step_val = 10.0; break;
        case 2:   step_val = 5.0;  break;
        case 3:   step_val = 2.0;  break;
        case 4:   step_val = 1.0;  break;
        
        // --- 通信仕様値 ---
        case 101: step_val = 0.1;  break;
        case 102: step_val = 0.01; break;
        
        default:
            lastErrorMsg = "Invalid step select (" + std::to_string(req->step_select) + ")";
            std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Invalid step select");
    }

    std::cout << "  Step Value   : " << step_val << " [mm/deg]\n";

    // 3. 目標値の計算
    JointVector goal_rad = this->setpoint.Angles; 

    if (req->coord_select == 2) {
        // --- 関節角度系 (Joint) ---
        std::cout << "  Mode         : JOINT\n";
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            if (req->motion_settings[i] != 0) {
                // 動かす軸だけは「実位置(current_state)」を基準に加算し、上書きする
                double step_rad = conv.DegToRad(step_val) * req->motion_settings[i];
                goal_rad[i] = current_state.Angles[i] + step_rad;
                
                std::cout << "    J" << (i+1) << " change: " 
                          << (step_rad >= 0 ? "+" : "") << conv.RadToDeg(step_rad) << " [deg] (Based on Actual)\n";
            }
        }
        
        // 可動域確認
        auto check = kine.CheckJointLimits(goal_rad);
        if (!check.IsValid) {
            lastErrorMsg = "Joint Limit Error in Inching: J" + std::to_string(check.ErrorJointId);
            std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Joint Limit Error");
        }

    } else if (req->coord_select == 1) {
        // --- ベース座標系 (Base) ---
        std::cout << "  Mode         : BASE\n";
        
        // 実位置(TcpPos)ではなく、完全に「現在の目標姿勢(NextTcpPos)」をベースにする
        TcpPose target_pose = current_state.NextTcpPos;
        bool position_changed = false;
        bool rotation_changed = false;

        // 並進成分 (X, Y, Z) の加算
        for (int i = 0; i < 3; ++i) { 
            if (req->motion_settings[i] != 0) {
                // step_val をミリメートルからメートルに変換して加算する
                double diff = conv.MmToM(step_val) * req->motion_settings[i];
                // 目標姿勢に対して加算する
                target_pose[i] += diff; 
                position_changed = true;
                std::cout << "    Axis " << i << " change: " << (diff >= 0 ? "+" : "") << diff << " [mm] (Based on Setpoint)\n";
            }
        }
        
        // 回転成分 (Rx, Ry, Rz) の加算
        double step_rad = conv.DegToRad(step_val);
        double dx = step_rad * req->motion_settings[3];
        double dy = step_rad * req->motion_settings[4];
        double dz = step_rad * req->motion_settings[5];

        if (dx != 0.0 || dy != 0.0 || dz != 0.0) {
            // 目標姿勢(NextTcpPos)を基準に微小回転ベクトルを合成
            Vector3 r_cur = {current_state.NextTcpPos[3], current_state.NextTcpPos[4], current_state.NextTcpPos[5]};
            Vector3 r_disp = {dx, dy, dz};
            Vector3 r_new = conv.AddAxisAngle(r_cur, r_disp);
            
            target_pose[3] = r_new[0];
            target_pose[4] = r_new[1];
            target_pose[5] = r_new[2];
            rotation_changed = true;
            std::cout << "    Rotation added (AxisAngle dx,dy,dz): " 
                      << dx << ", " << dy << ", " << dz << " [rad] (Based on Setpoint)\n";
        }

        if (!position_changed && !rotation_changed) {
            std::cout << "  -> No movement specified. (All motion_settings are 0)\n";
        }

        // IKを解く (姿勢フラグは「2: 未定」を指定して近接解を追従させる)
        PoseFlags near_flags;
        near_flags.shoulder = 2; 
        near_flags.elbow = 2; 
        near_flags.wrist = 2;
        near_flags.multi_turn.fill(2);
        
        std::cout << "  Solving IK for Base Inching...\n";
        
        // target_pose が目標位置ベースになったため、シード値に setpoint.Angles を渡すことで滑らかに解が繋がる
        if (!kine.InverseKinematics(target_pose, this->setpoint.Angles, near_flags, goal_rad)) {
            lastErrorMsg = "IK Failed in Base Inching (Singularity or Out of reach)";
            std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "IK Failed in Inching");
        }
        std::cout << "  IK Solved Successfully. Target angles calculated.\n";
    }

    // 4. PTPとして実行開始 (既存処理流用)
    const auto& currentParams = ParameterManager::Instance().GetRobotParams();
    double speed_ratio = currentParams.jsp_ovrr / 100.0;
    double acc_time = currentParams.j_acct;
    double jerk_time = currentParams.j_jerkt; // JOGインチングはクイックに動かすためS字は無効化(台形)
    // ステップ数が小さい場合にインチング専用の短い加減速時間を適用
    if( step_val < 1.0) {
        speed_ratio = 100.0;
        acc_time = JOG_INCHING_ACC_TIME_S; 
        jerk_time = 0.0; // JOGインチングはクイックに動かすためS字は無効化(台形)
    }

    std::cout << "  [JOG_INCHING] Speed ratio:" << speed_ratio 
              << " Acc:" << acc_time << "s JerkT:" << jerk_time << "s\n";

    // インチング中は高精度位置合わせは無効にする（キビキビ動かすため）
    for(int i = 0; i < JOINT_NUM_RC; ++i) {
        intent.HighPrecisionTarget[i] = false;
        intent.TogglePrecisionControl[i] = 0;
    }

    trajCalc.SetConvergenceThresholds(conv.DegToRad(currentParams.agl_th));

    if (trajCalc.StartPtp(this->setpoint.Angles, goal_rad, speed_ratio, acc_time, jerk_time)) {
        this->state = ExecutorState::MOVING_PTP;
        activeAsyncTransactionId = cmd.transaction_id;
        activeAsyncType = cmd.type;
        isAsyncExecuting = true;
        std::cout << "  -> Trajectory Started (MOVING_PTP for Inching)\n";
        return CommandAcceptance::Async();
    } else {
        lastErrorMsg = "PTP Generation Failed for Inching";
        std::cerr << "  -> REJECT: " << lastErrorMsg << "\n";
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "PTP Gen Failed");
    }
}

// =========================================================================
// CP動作関連ハンドラ
// =========================================================================

CommandAcceptance Executor::handleCpAddWaypointCmd(const Command& cmd) {
    std::cout << "[Executor] handleCpAddWaypointCmd\n";

    const auto& currentParams = ParameterManager::Instance().GetRobotParams();
    auto& conv = Converter::Instance();
    const auto* req = reinterpret_cast<const grp_2xxx::CpAddWaypointCmd*>(cmd.payload);

    motion::WayPoint wp;
    double threshold_ratio = (req->blend_ratio > 0.0) ? req->blend_ratio : 1.0;

    // 姿勢指定詳細の読み出し
    uint8_t shoulder_state = req->shoulder_state;
    uint8_t elbow_state = req->elbow_state;
    uint8_t wrist_state = req->wrist_state;
    std::array<int8_t, JOINT_NUM_RC> multi_turn;
    for(int i=0; i<JOINT_NUM_RC; ++i) multi_turn[i] = req->multi_turn[i];

    PoseFlags target_flags;
    target_flags.shoulder = shoulder_state;
    target_flags.elbow = elbow_state;
    target_flags.wrist = wrist_state;
    target_flags.multi_turn = multi_turn;

    if (req->motion_type == 0) { 
        // 関節角指令
        wp.type = motion::MotionType::PTP_JOINT;
        JointVector goal_deg;
        for(int i=0; i<JOINT_NUM_RC; ++i) goal_deg[i] = req->target[i];
        wp.angles = conv.DegToRad(goal_deg);

        wp.speed_ratio = currentParams.jsp_ovrr / 100.0;
        wp.acc_time = currentParams.j_acct;
        wp.jerk_time = currentParams.j_jerkt;
        wp.blend_threshold = conv.MmToM(currentParams.cp_rng_th) * threshold_ratio;

    } else if (req->motion_type == 1) { 
        // 手先位置指令 (補間方式で分岐)
        wp.type = (req->interp_mode == 1) ? motion::MotionType::LIN : motion::MotionType::PTP_POSE;
        std::array<double, 6> goal_gui;
        for(int i=0; i<6; ++i) goal_gui[i] = req->target[i];
        wp.pose = conv.GuiToInternal(goal_gui);
        wp.pose_flags = target_flags;

        if (wp.type == motion::MotionType::PTP_POSE) {
            wp.speed_ratio = currentParams.jsp_ovrr / 100.0;
            wp.acc_time = currentParams.j_acct;
            wp.jerk_time = currentParams.j_jerkt;
        } else {
            wp.max_vel = conv.MmToM(currentParams.tcp_sp);
            wp.acc_time = currentParams.tcp_acct;
            wp.jerk_time = currentParams.tcp_jerkt;
        }
        wp.blend_threshold = conv.MmToM(currentParams.cp_rng_th) * threshold_ratio;
    } else {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Invalid Motion Type");
    }

    cpWaypoints.push_back(wp);
    std::cout << "  -> Added WayPoint (Total: " << cpWaypoints.size() << ")\n";

    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleCpExecuteCmd(const Command& cmd, const RobotCurrentState& current_state) {
    std::cout << "[Executor] handleCpExecuteCmd\n";

    if (cpWaypoints.empty()) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Waypoint List is Empty");
    }

    const auto* req = reinterpret_cast<const grp_2xxx::CpExecuteCmd*>(cmd.payload);

    const auto& currentParams = ParameterManager::Instance().GetRobotParams();
    double final_th_rad = Converter::Instance().DegToRad(currentParams.agl_th);
    trajCalc.SetConvergenceThresholds(final_th_rad);

    // 高精度移動フラグの確認
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        intent.HighPrecisionTarget[i] = req->high_precision_target[i];
        intent.TogglePrecisionControl[i] = 0;
    }

    // CP軌道生成
    if (trajCalc.StartCp(this->setpoint.Angles, cpWaypoints)) {
        this->state = ExecutorState::MOVING_CP;
        activeAsyncTransactionId = cmd.transaction_id;
        activeAsyncType = cmd.type;
        isAsyncExecuting = true;
        
        // 実行開始したらリストはクリアする（再実行させたい場合はクリアしない設計もあり）
        cpWaypoints.clear();
        
        std::cout << "  -> Trajectory Started (MOVING_CP)\n";
        return CommandAcceptance::Async();
    } else {
        lastErrorMsg = "CP Trajectory Generation Failed";
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "CP Traj Failed");
    }
}

CommandAcceptance Executor::handleCpClearWaypointCmd(const Command& cmd) {
    const auto* req = reinterpret_cast<const grp_2xxx::CpClearWaypointCmd*>(cmd.payload);

    if (req->clear_mode == 0) {
        cpWaypoints.clear();
        std::cout << "[Executor] Cleared All Waypoints\n";
    } else if (req->clear_mode == 1) {
        if (!cpWaypoints.empty()) {
            cpWaypoints.pop_back();
            std::cout << "[Executor] Removed Last Waypoint (Remaining: " << cpWaypoints.size() << ")\n";
        }
    }
    return CommandAcceptance::Sync();
}

// ハンドラ実装: サーボON/OFF
CommandAcceptance Executor::handleServoOnOff(const Command& cmd) {
    // 状態チェック: 手動ブレーキ解除中は通常のサーボ操作を弾く
    if (state == ExecutorState::MANUAL_BRAKE_RELEASE) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_PERMISSION_DENIED, "Cannot change servo state during Manual Brake Release");
    }

    const auto* req = reinterpret_cast<const grp_2xxx::ServoOnOff*>(cmd.payload);
    bool req_on = req->on_off;

    std::cout << "[Executor] handleServoOnOff: Request " << (req_on ? "ON" : "OFF") << "\n";
    std::cout << "  Current State: " << (int)state << "\n";

    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        intent.ServoOnStates[i] = req_on;
    }

    if (req_on) {
        // ON要求: 現在OFFならIDLEへ (位置保持開始)
        if (state == ExecutorState::SERVO_OFF) {
            state = ExecutorState::WAIT_SERVO_ON;
            servoOnTimer = 0.0;
            activeAsyncTransactionId = cmd.transaction_id;
            activeAsyncType = cmd.type;
            isAsyncExecuting = true;
            std::cout << "  -> Transition to WAIT_SERVO_ON\n";
            return CommandAcceptance::Async();
        } else {
            std::cout << "  -> Already ON (State maintained)\n";
            return CommandAcceptance::Sync();
        }
    } else {
        // OFF要求: どんな状態からでもSERVO_OFFへ (動作中は急停止になるため注意)
        // ※本来はStopMotionを経由すべきだが、ここでは即OFFとする
        state = ExecutorState::SERVO_OFF;
        std::cout << "  -> Transition to SERVO_OFF\n";
        return CommandAcceptance::Sync();
    }
}

CommandAcceptance Executor::handleManualBrakeCmd(const Command& cmd, const RobotCurrentState& current_state) {
    // SERVO_OFF または 既に解除状態 からでしか受け付けない
    if (state != ExecutorState::SERVO_OFF && state != ExecutorState::MANUAL_BRAKE_RELEASE) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_PERMISSION_DENIED, "Must be SERVO_OFF to release manual brake");
    }

    const auto* req = reinterpret_cast<const grp_2xxx::BrakeCtrlCmd*>(cmd.payload);
    bool any_released = false;

    for(int i=0; i<JOINT_NUM_RC; ++i) {
        // 仕様: TRUE=作動(ロック), FALSE=解除(フリー)
        bool release = !req->brake_on_off[i]; 
        
        intent.ManualBrakeControls[i] = release ? 1 : 0;
        
        if (release) {
            intent.ServoOnStates[i] = false;
            any_released = true;
        }
    }

    // 状態遷移の決定
    if (any_released) {
        // 1軸でも手動ブレーキが解除されていれば状態移行
        state = ExecutorState::MANUAL_BRAKE_RELEASE;
    } else {
        // 解除終了（全軸0）命令が来た場合、安全のため全軸サーボOFFを維持してSERVO_OFF状態に戻る
        for(int i = 0; i < JOINT_NUM_RC; ++i) {
            intent.ServoOnStates[i] = false;
        }
        state = ExecutorState::SERVO_OFF;
    }

    return CommandAcceptance::Sync();
}

// ハンドラ実装: エラーリセット
CommandAcceptance Executor::handleErrorReset(const Command& cmd, const RobotCurrentState& current_state) {
    // エラー状態からの復帰処理
    if (state == ExecutorState::ERROR) {
        state = ExecutorState::IDLE;
        this->setpoint.Angles = current_state.Angles;
        this->setpoint.Vels = {0};
        this->setpoint.Accs = {0};
    }
    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleStopCmd(const Command& cmd) {
    std::cout << "[Executor] STOP Command Received.\n";
    if (IsInMotion()) {
        state = ExecutorState::STOPPING;
        std::cout << "  -> Transition to STOPPING\n";
    }
    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleRegSyncReadCmd(const Command& cmd) {
    const auto* req = reinterpret_cast<const grp_2xxx::RegSyncReadReq*>(cmd.payload);
    //通信仕様より読み出し4Byte以上は未対応
    if (req->word_count > 4) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Reading above 4 bytes is not allowed.");
    }
    intent.PendingRegReq = ExecutionResult::RegAccessStruct{};
    intent.PendingRegReq.IsRequest = true;
    intent.PendingRegReq.IsRead = true;
    intent.PendingRegReq.IsSync = true;
    intent.PendingRegReq.Address = req->address;
    intent.PendingRegReq.Length  = req->word_count;
    
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        intent.PendingRegReq.TargetIds.push_back(MOTOR_IDS[i]);
    }
    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleRegSyncWriteCmd(const Command& cmd) {
    const auto* req = reinterpret_cast<const grp_2xxx::RegSyncWriteReq*>(cmd.payload);
    //通信仕様より書き込み4Byte以上は未対応
    if (req->word_count > 4) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Writing above 4 bytes is not allowed.");
    }
    intent.PendingRegReq = ExecutionResult::RegAccessStruct{};
    intent.PendingRegReq.IsRequest = true;
    intent.PendingRegReq.IsRead = false;
    intent.PendingRegReq.IsSync = true;
    intent.PendingRegReq.Address = req->address;
    intent.PendingRegReq.Length  = req->word_count;
    
    int32_t val = req->write_data;
    for(int i=0; i<JOINT_NUM_RC; ++i) {
        intent.PendingRegReq.WriteData[MOTOR_IDS[i]] = val;
    }
    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleRegReadCmd(const Command& cmd) {
    const auto* req = reinterpret_cast<const grp_2xxx::RegReadReq*>(cmd.payload);
    //通信仕様より読み出し4Byte以上は未対応
    if (req->word_count > 4) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Reading above 4 bytes is not allowed.");
    }
    intent.PendingRegReq = ExecutionResult::RegAccessStruct{};
    intent.PendingRegReq.IsRequest = true;
    intent.PendingRegReq.IsRead = true;
    intent.PendingRegReq.IsSync = false;
    intent.PendingRegReq.TargetId = req->target_id;
    intent.PendingRegReq.Address  = req->address;
    intent.PendingRegReq.Length   = req->word_count;
    return CommandAcceptance::Sync();
}

CommandAcceptance Executor::handleRegWriteCmd(const Command& cmd) {
    const auto* req = reinterpret_cast<const grp_2xxx::RegWriteReq*>(cmd.payload);
    //通信仕様より書き込み4Byte以上は未対応
    if (req->word_count > 4) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_PARAM, "Writing above 4 bytes is not allowed.");
    }
    intent.PendingRegReq = ExecutionResult::RegAccessStruct{};
    intent.PendingRegReq.IsRequest = true;
    intent.PendingRegReq.IsRead = false;
    intent.PendingRegReq.IsSync = false;
    intent.PendingRegReq.TargetId = req->target_id;
    intent.PendingRegReq.Address  = req->address;
    intent.PendingRegReq.Length   = req->word_count;
    intent.PendingRegReq.SingleData = req->write_data;
    return CommandAcceptance::Sync();
}

}