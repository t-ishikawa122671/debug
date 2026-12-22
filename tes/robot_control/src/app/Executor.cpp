#include "app/Executor.hpp"
#include "CommandDef.hpp"
#include <iostream>

namespace robot_control::app {

using namespace kinematics;
using namespace command;

Executor::Executor(double control_cycle_ms, const RobotParams& robot_params, const SystemParams& sys_params, TargetModule target_module)
    : trajCalc(control_cycle_ms, robot_params),
        targetModule(target_module)
{
    state = ExecutorState::SERVO_OFF;
    currentExitStatus = ExecutionResult::ExitStatus::NONE;
    activeAsyncTransactionId = 0; // 初期化
    activeAsyncType = 0;
    isAsyncExecuting = false;
    this->dt = control_cycle_ms / 1000.0;
    (void)sys_params;
}

CommandAcceptance Executor::ProcessCommand(
    const Command& cmd,
    const RobotCurrentState& current_state
) {
    // 1. コマンド属性チェック
    auto attr_opt = GetCommandAttribute(static_cast<uint16_t>(cmd.cmd_id));
    if (!attr_opt) {
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_INVALID_MSG, "Unknown Command ID");
    }
    const auto& attr = attr_opt.value();

    // 2. 条件チェック
    if (current_state.IsAutoMode && !attr.AllowInAuto) { 
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_PERMISSION_DENIED, "Not allowed in AUTO");
    }
    if (!current_state.ServoOn && !attr.AllowInServoOff) { 
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_BUSY, "Servo ON required");
    }
    if (IsInMotion() && !attr.AllowInMotion) { 
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_BUSY, "System In Motion");
    }
    if (current_state.IsErrorActive && !attr.AllowInError) { 
        return CommandAcceptance::Reject((int32_t)ResultCode::ERR_BUSY, "Error Active");
    }

    // 3. コマンド別処理への分岐
    auto cmd_id = static_cast<CommandId>(cmd.cmd_id);

    switch (cmd_id) {
        case CommandId::ARM_SERVO_CMD:        return handleServoOnOff(cmd);
        case CommandId::JOINT_ANGLE_CMD:      return handleJointAngleCmd(cmd, current_state);
        case CommandId::TCP_POSE_CMD:         return handleTcpPoseCmd(cmd, current_state);
        case CommandId::JOG_INCHING_CMD:      return handleJogInchingCmd(cmd, current_state);
        case CommandId::CP_ADD_WAYPOINT_CMD:  return handleCpAddWaypointCmd(cmd);
        case CommandId::CP_EXECUTE_CMD:       return handleCpExecuteCmd(cmd, current_state);
        case CommandId::CP_CLEAR_WAYPOINT_CMD:return handleCpClearWaypointCmd(cmd);
        case CommandId::ERROR_RESET_CMD:      return handleErrorReset(cmd, current_state);
        case CommandId::STOP_CMD:             return handleStopCmd(cmd);
        case CommandId::REG_READ_REQ:         return handleRegReadCmd(cmd);
        case CommandId::REG_WRITE_REQ:        return handleRegWriteCmd(cmd);
        case CommandId::REG_SYNC_READ_REQ:    return handleRegSyncReadCmd(cmd);
        case CommandId::REG_SYNC_WRITE_REQ:   return handleRegSyncWriteCmd(cmd);
        case CommandId::BRAKE_CTRL_CMD:       return handleManualBrakeCmd(cmd, current_state);

        case CommandId::JOG_CMD:
        case CommandId::ALIGN_REQ:
        case CommandId::RETURN_TO_RANGE_CMD:
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_NOT_IMPLEMENTED, "Command Not Implemented Yet");
        
        default:
            return CommandAcceptance::Reject((int32_t)ResultCode::ERR_NOT_IMPLEMENTED, "Command Logic Not Implemented");
    }
}

ExecutionResult Executor::Tick(const RobotCurrentState& current_state) {
    ExecutionResult res;
    res.Type = ExecutionResult::CommandType::MOTION_CONTROL;

    // --- Phase 1: Safety Guard (安全監視) ---
    // 非常停止や重大エラーをチェックし、必要なら強制的にステートを書き換える
    checkSafety(current_state);

    // Phase 2: Dispatch
    // 現在のStateに応じて Setpoint を計算する
    switch (state) {
        case ExecutorState::SERVO_OFF:  tickServoOff(current_state); break;
        case ExecutorState::WAIT_SERVO_ON:        tickWaitServoOn(current_state); break;
        case ExecutorState::IDLE:       tickIdle(); break;
        case ExecutorState::MOVING_PTP:
        case ExecutorState::MOVING_LIN: 
        case ExecutorState::MOVING_CP:
            tickMoving(); break;
        case ExecutorState::WAIT_ARRIVAL: tickWaitArrival(current_state); break;
        case ExecutorState::WAIT_HIGH_PRECISION:  tickWaitHighPrecision(current_state); break;
        case ExecutorState::MANUAL_BRAKE_RELEASE: tickManualBrakeRelease(current_state); break;
        case ExecutorState::STOPPING:   tickStopping(); break;
        case ExecutorState::ERROR:      tickError(current_state); break;
    }

    // Phase 3: Act
    // Setpoint と Intent を ExecutionResult に反映
    updateResult(res);
    return res;
}

void Executor::StopMotion() {
    if (IsInMotion()) {
        state = ExecutorState::STOPPING;
    }
}

ExecutorState Executor::GetState() const {
    return state;
}

bool Executor::IsInMotion() const {
    // 実際にアームが動いている、または減速中のステートを列挙
    return (state == ExecutorState::MOVING_PTP ||
            state == ExecutorState::MOVING_LIN ||
            state == ExecutorState::MOVING_CP ||
            state == ExecutorState::STOPPING);
    // Note: WAIT_ARRIVAL は速度0指令での待機中なので Motion には含めない
    //       SERVO_OFF, IDLE, ERROR も False
}

std::string Executor::GetLastError() const {
    return lastErrorMsg;
}

void Executor::checkSafety(const RobotCurrentState& current_state) {
    bool estop = mid::SharedMemoryWrapper::Instance().IsEmergencyStopActive();
    bool hw_error = current_state.IsErrorActive;
    bool param_error = current_state.IsParamError;
    bool partial_servo_error = current_state.PartialServoOn && 
                               (state != ExecutorState::MANUAL_BRAKE_RELEASE) && 
                               (state != ExecutorState::WAIT_SERVO_ON);

    //if (estop || hw_error || param_error || partial_servo_error) {        //暫定対応
    if (estop || hw_error || param_error) { 
        if (state != ExecutorState::ERROR) {
            state = ExecutorState::ERROR;
            
            // ログ詳細化のための文字列ビルダ
            std::ostringstream oss;
            
            if (estop) {
                oss << "Emergency Stop Activated";
            } else if (param_error) {
                oss << "Parameter Load Error";
            //} else if (partial_servo_error) {
            //    oss << "Partial Servo ON/OFF Detected (Safety Guard)";
            } else if (hw_error) {
                // HWエラーの場合は各軸のエラーコードを抽出して付与
                oss << "Hardware Error Active [";
                bool first = true;
                for (int i = 0; i < JOINT_NUM_RC; ++i) {
                    if (current_state.Actuator.AxisErrors[i] != 0) {
                        if (!first) oss << ", ";
                        // エラーコードを見やすいようにHEXで出力
                        oss << "J" << i << ": 0x" << std::hex << std::uppercase 
                            << current_state.Actuator.AxisErrors[i] << std::dec;
                        first = false;
                    }
                }
                oss << "]";
            }
            
            lastErrorMsg = oss.str();
            
            // ログ（標準エラー出力）への即時出力
            std::cerr << "[Executor] SAFETY ERROR TRIGGERED: " << lastErrorMsg << std::endl;
            
            if (isAsyncExecuting) {
                currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
            }
        }
#ifdef KEEP_SERVO_ON_IN_ERROR
        // 【デバッグ用】エラー時もサーボONを維持し、位置を保持する
#else
        // 【通常】安全のため全軸サーボOFFにする
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            intent.ServoOnStates[i] = false;
        }
#endif
    }
}

void Executor::updateResult(ExecutionResult& res) {
    // --- 1. 基本指令値 (Setpoint) の反映 ---
    res.NextAngles        = setpoint.Angles;
    res.NextVels          = setpoint.Vels;
    res.NextAccelerations = setpoint.Accs;
    
    // FF速度は現状の指令速度(Vels)をそのまま流用する (二重掛け)
    res.FeedForwardVels = setpoint.Vels;

    // 電流目標値は現状の運動学ベースでは算出しないため 0.0 固定
    res.NextCurrents = {0};
    res.FeedForwardCurrents = {0};

    // --- 2. ユーザー要求・デバイスフラグ (Intent) の反映 ---
    // ※全体の res.ServoOn は廃止され、個別軸の配列へ変更
    res.ServoOnStates       = intent.ServoOnStates;
    res.ManualBrakeControls = intent.ManualBrakeControls;
    res.TogglePrecisionControl    = intent.TogglePrecisionControl;

    // --- 3. ステータスとトランザクションの反映 ---
    res.Status = currentExitStatus;
    
    // 完了/中断/エラーとなったIDを通知し、状態をリセット
    if (currentExitStatus != ExecutionResult::ExitStatus::NONE && 
        currentExitStatus != ExecutionResult::ExitStatus::CONTINUE) {
        
        res.FinishedTransactionId = activeAsyncTransactionId;
        res.FinishedType = activeAsyncType;
        
        // 次周期のためにリセット
        isAsyncExecuting = false;
        activeAsyncTransactionId = 0;
        activeAsyncType = 0;
        currentExitStatus = ExecutionResult::ExitStatus::NONE; 
    } else {
        res.FinishedTransactionId = 0;
        res.FinishedType = 0;
    }

    // --- 4. レジスタ要求 (1ショット送信) の反映 ---
    if (intent.PendingRegReq.IsRequest) {
        res.RegRequest = intent.PendingRegReq;
        
        // 載せたらクリアする (次回Tickで再送しないように)
        intent.PendingRegReq = ExecutionResult::RegAccessStruct{}; 
    } else {
        res.RegRequest.IsRequest = false;
    }

    // --- 5. 軌道生成ステータスの反映 ---
    res.CurrentMotionStatus = trajCalc.GetCurrentMotionStatus();
}

} // namespace robot_control::app