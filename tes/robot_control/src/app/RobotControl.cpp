#include "app/RobotControl.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include "mid/dynamixel/microarm/MicroArmComm.hpp"
#include "mid/dynamixel/xm430/Xm430Comm.hpp"
#include "mid/gazebo/GazeboComm.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "app/kinematics/Converter.hpp"
#include "app/dbg/DebugFunc.hpp"
#include "app/ParameterManager.hpp"
#include "CommandDef.hpp"

#include <iostream>
#include <chrono>
#include <string>
#include <thread>

namespace robot_control::app {

using namespace mid;
using namespace kinematics;
using namespace command;

RobotControl::RobotControl(const AppConfig& config) 
    : realIds(config.RealIds),
      targetModule(config.Module),
      mechModel(config.MechModel),
      controlCycleMs(config.ControlCycleMs),
      autoSyncRead(config.AutoSyncRead),
      autoSyncWrite(config.AutoSyncWrite),
      dbgDelayUs(0),
      cmdTypeDbg(CmdTransmitType::NORMAL)
{
    // 全IDリストの作成 (common_types.hpp の MOTOR_IDS を vector化)
    std::vector<int> all_ids;
    for (int id : MOTOR_IDS) {
        all_ids.push_back(id);
    }

    // --- 引数によるインスタンスの動的切り替え ---
    if (config.Backend == CommBackend::Gazebo) {
        std::cout << "[RobotControl] Comm Backend: Gazebo (shared memory)" << std::endl;
        comm = std::make_unique<gazebo::GazeboComm>(all_ids);
    } else if (targetModule == TargetModule::MicroArm) {
        std::cout << "[RobotControl] Target Module: MicroArm" << std::endl;
        comm = std::make_unique<dynamixel::microarm::MicroArmComm>(all_ids, realIds);
    } else {
        std::cout << "[RobotControl] Target Module: XM430" << std::endl;
        comm = std::make_unique<dynamixel::xm430::Xm430Comm>(all_ids, realIds);
    }
}

RobotControl::~RobotControl() {
    RequestShutdown();
    DebugFunc::Instance().Stop();
    SharedMemoryWrapper::Instance().Finalize();
}

bool RobotControl::Initialize(bool use_default_params) {
    std::cout << "[RobotControl] Initializing..." << std::endl;

    currentState.IsParamError = false; // 初期化

    if (!realIds.empty() &&
        mid::GpioManager::Instance().Initialize() != MmioGpio::Result::SUCCESS) {
        std::cerr << " [Error] Failed to initialize GpioManager.\n";
        return false;
    }

    // メンバ変数に保存
    useDefaultParams = use_default_params;

    // 1. 共有メモリ初期化 (REQ-AC-001)
    if (!SharedMemoryWrapper::Instance().Initialize()) {
        std::cerr << "[RobotControl] Shared Memory Init Failed." << std::endl;
        return false;
    }

    // 2. パラメータロード処理
    if (use_default_params) {
        std::cout << "[RobotControl] Loading DEFAULT parameters to Shared Memory." << std::endl;
        
        // ParameterManagerにデフォルト値を生成させる
        ParameterManager::Instance().LoadDefaultParams(targetModule);
        
        // 生成されたデフォルト値を共有メモリに書き込み、初期化完了フラグをセット
        SharedMemoryWrapper::Instance().SetParamsToShm(
            ParameterManager::Instance().GetRobotParams(),
            ParameterManager::Instance().GetSystemParams()
        );
        
    } else {
        std::cout << "[RobotControl] Waiting for parameters from Shared Memory..." << std::endl;
        
        // パラメータロード待機ロジック (Timeout: 3.0s)
        auto start_time = std::chrono::steady_clock::now();
        bool params_ready = false;
        
        // ラッパーから直接レイアウトへアクセスしてフラグを確認
        auto* layout = SharedMemoryWrapper::Instance().GetLayout();

        while (true) {
            // フラグチェック
            if (layout->System().is_params_initialized.load()) {
                params_ready = true;
                break;
            }

            // タイムアウトチェック
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - start_time).count();
            if (elapsed > 3000) {
                break;
            }

            // 少し待機 (100ms)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if (!params_ready) {
            std::cerr << "[RobotControl] Error: Parameter load TIMEOUT (3s)." << std::endl;
            currentState.IsParamError = true;

            // タイムアウト時も、デフォルト値を共有メモリに展開してリカバリする
            ParameterManager::Instance().LoadDefaultParams(targetModule);
            SharedMemoryWrapper::Instance().SetParamsToShm(
                ParameterManager::Instance().GetRobotParams(),
                ParameterManager::Instance().GetSystemParams()
            );
        } else {
            // ロード成功: パラメータをコピー
            std::cout << "[RobotControl] Parameters ready. Loading..." << std::endl;
            ParameterManager::Instance().SetRobotParams(SharedMemoryWrapper::Instance().GetRobotParams());
            ParameterManager::Instance().SetSystemParams(SharedMemoryWrapper::Instance().GetSystemParams());
        }
    }
    
    // 3. 通信ポートオープン (REQ-AC-002)
    // デバイス名やボーレートはパラメータから取得するのが理想
    if (!comm->OpenPort()) {
        std::cerr << "[RobotControl] Comm Port Open Failed." << std::endl;
        return false;
    }

    // 初期チェック & サーボ状態取得 ---
    bool any_servo_on = false;
    // 戻り値(全軸通信OKか)は無視して続行するが、
    // any_servo_on には「1つでもONならtrue」が入ってくる
    comm->InitializeModules(any_servo_on);
    currentState.ServoOn = any_servo_on;

    // 4. ロジッククラス初期化
    // ParameterManagerから const参照 でパラメータ取得
    const auto& current_rp = ParameterManager::Instance().GetRobotParams();
    const auto& current_sp = ParameterManager::Instance().GetSystemParams();

    // Executor/Kinematics初期化: 構造体をそのまま渡す
    executor = std::make_unique<Executor>(controlCycleMs, current_rp, current_sp, targetModule);
    Kinematics::Instance().Initialize(mechModel, current_rp);

    // 5. デバッグコンソール起動
    DebugFunc::Instance().Start(autoSyncRead,autoSyncWrite,dbgDelayUs);

    isInitialized = true;
    std::cout << "[RobotControl] Initialization Complete." << std::endl;
    return true;
}

void RobotControl::RequestShutdown() {
    shutdownRequested = true;
}

void RobotControl::Run() {
    if (!isInitialized) {
        std::cerr << "[RobotControl] Not initialized." << std::endl;
        return;
    }

    std::cout << "[RobotControl] Starting Real-time Loop (5ms)..." << std::endl;

    // パラメータエラーがある場合はログ出力
    if (currentState.IsParamError) {
        std::cerr << "[RobotControl] Init Warning: Started with Parameter Error state.\n";
    }

    // 周期管理用
    using clock = std::chrono::steady_clock;
    auto next_wake = clock::now();
    auto interval = std::chrono::microseconds(static_cast<int>(controlCycleMs * 1000));

    while (!shutdownRequested) {
        // [DBG]DebugFuncからquitコマンドが来ているかチェック
        if (DebugFunc::Instance().IsExitRequested()) {
            RequestShutdown();
        }

        // --- 1. Wakeup Management (Grid Calculation) ---
        // 次の起床目標時刻を算出（グリッドを1つ進める）
        // ※ここでだけ加算することで、絶対時刻ベースの周期精度を維持します
        next_wake += interval;
        auto now = clock::now();

        // [DBG][Point 0] ループ開始 (絶対時刻基準点)
        // システム起動からの絶対時間(us)を取得して渡す
        auto timestamp_us = std::chrono::duration_cast<std::chrono::microseconds>(
            now.time_since_epoch()).count();
        DebugFunc::Instance().DlogSetTimestamp(static_cast<uint64_t>(timestamp_us));
        DebugFunc::Instance().MarkTime(0);

        // --- 2. Read Phase (Input Sync) ---
        SharedMemoryWrapper::Instance().ReadSync();
        
        // ここでパラメータ更新の分岐を行う
        syncParameters();

        // 安全監視信号など取得
        bool estop = SharedMemoryWrapper::Instance().IsEmergencyStopActive();
        if (estop) {
            executor->StopMotion();
            // TODO: エラー状態への遷移
        }

        // [DBG][Point 1] SHM読み込み & パラメータ同期完了
        DebugFunc::Instance().MarkTime(1);

        // HWからの状態取得 (Sync Read)
        updateInputs(currentState);

        // [DBG][Point 2] HW入力完了
        DebugFunc::Instance().MarkTime(2);

        // FK計算 (現在位置フィードバック用)
        Kinematics::Instance().ForwardKinematics(currentState.Angles, currentState.TcpPos, currentState.CurrentPoseFlags);

        // [DBG][Point 3] 順運動学計算完了
        DebugFunc::Instance().MarkTime(3);

        // [DBG]Data Log: 現在状態 & 指令値 & 状態セット
        for(int i=0; i<JOINT_NUM_RC; ++i) {
            DebugFunc::Instance().DlogSetCurrentAngle(i, currentState.Angles[i]);
            DebugFunc::Instance().DlogSetCurrentVelocity(i, currentState.Vels[i]);
            DebugFunc::Instance().DlogSetCurrentCurrent(i, currentState.Currents[i]);
        }
        DebugFunc::Instance().DlogSetCurrentTcp(currentState.TcpPos);
        for(int i=0; i<JOINT_NUM_RC; ++i) {
            DebugFunc::Instance().DlogSetCommandAngle(i, currentState.NextAngles[i]);
            DebugFunc::Instance().DlogSetCommandVelocity(i, currentState.NextVels[i]); 
        }
        DebugFunc::Instance().DlogSetActuatorStatus(currentState.Actuator);

        // --- 3. Calculation Phase ---
        // コマンド取得
        bool new_cmd_accepted = processRecvCommand(currentState);

        // 軌道生成・制御計算
        ExecutionResult exec_res = executor->Tick(currentState);

        // FK計算 (目標TCP位置計算)
        Kinematics::Instance().ForwardKinematics(currentState.NextAngles, currentState.NextTcpPos, currentState.NextPoseFlags);

        // [DBG][Point 4] Executor計算完了 (FK直前)
        DebugFunc::Instance().MarkTime(4);

        // [DBG]Data Log: Executer状態、軌道生成状態、TCP目標位置
        DebugFunc::Instance().DlogSetExecutorState((int)executor->GetState());
        DebugFunc::Instance().DlogSetMotionStatus(exec_res.CurrentMotionStatus);
        DebugFunc::Instance().DlogSetCommandTcp(currentState.NextTcpPos);
        DebugFunc::Instance().DlogSetPoseFlags(currentState.NextPoseFlags, currentState.CurrentPoseFlags);

        // [DBG]HW出力前のWait（デフォルトは0us）
        spinWaitMicroseconds(dbgDelayUs);

        // --- 4. Write Phase (Output Sync) ---
        // HW出力 (Sync Write)
        updateOutputs(exec_res, currentState);

        // --- 5. Result Notification Phase ---
        
        // 5-1. 同期コマンド(即時完了系)の判定と応答
        if (new_cmd_accepted) {
            checkAndReplySyncCommands(exec_res);
        }
        // 5-2. 非同期コマンド(Motion系)の状態遷移監視と応答
        checkAndReplyAsyncCommands(exec_res);

        // 共有メモリ更新
        SharedMemoryWrapper::Instance().SetCurrentState(
            currentState.Angles, 
            currentState.Vels, 
            currentState.Currents, 
            currentState.TcpPos,
            currentState.CurrentPoseFlags,
            currentState.Actuator.ServoOnStates // ← 追加
        );
        SharedMemoryWrapper::Instance().WriteSync();

        // [DBG][Point 5] 書き込み完了 (ループ処理終了)
        DebugFunc::Instance().MarkTime(5);
        DebugFunc::Instance().NextLoop();

        // [DBG]Data Log: バッファ登録 (Push)
        DebugFunc::Instance().DlogPushData();

        // [DBG]状態更新: DebugFuncへ現在の状態をプッシュ
        DebugFunc::Instance().UpdateStatus(currentState, (int)executor->GetState(), executor->IsInMotion(),
                                            autoSyncRead,autoSyncWrite,dbgDelayUs,cmdTypeDbg);

        // --- 6. Sleep Control (Frame Skip Strategy) ---
        auto now_end = clock::now();

        // 期限内に処理が終わったかを判定し、ヘルスモニターを更新
        bool deadline_met = (now_end <= next_wake);
        frameSkipMonitor.Update(deadline_met);

        // 処理終了時刻が、目標の起床時刻(next_wake)を過ぎてしまっているかチェック
        if (!deadline_met) {
            // オーバーラン発生: 
            // 「現在時刻より未来」になるまで next_wake を interval 刻みで進める（フレームスキップ）
            // これにより、遅れを取り戻そうとして短縮ループになるのを防ぎ、次の正規のグリッドに再同期する
            while (now_end > next_wake) {
                next_wake += interval;
            }
        }

        // 次のグリッドまで寝る
        std::this_thread::sleep_until(next_wake);
    }

    std::cout << "[RobotControl] Real-time Loop Stopped." << std::endl;
    // 終了時の安全処理 (トルクオフなど)
    std::map<int, bool> all_off;
    for (int id : MOTOR_IDS) all_off[id] = false;
    comm->SyncWriteTorque(all_off);
    comm->ClosePort();
}

void RobotControl::updateInputs(RobotCurrentState& state) {
    std::vector<mid::MotorState> motor_states;

    // 1. 通信実行（AutoSyncReadがOFFなら通信をスキップして即成功扱いにする）
    bool success = true;
    if (autoSyncRead) {
        success = comm->ReadCurrentState(motor_states);
    } else {
        // スキップ時: motor_states は前回の current_state から引き継ぐ(現状維持)よう構築
        motor_states.resize(JOINT_NUM_RC);
        for(int i=0; i<JOINT_NUM_RC; ++i) {
            motor_states[i].PositionRad = state.Angles[i];
            motor_states[i].VelocityRadS = state.Vels[i];
            motor_states[i].CurrentA = state.Currents[i];
            motor_states[i].TorqueEnable = state.ServoOn; // 便宜上の引き継ぎ
            motor_states[i].HardwareError = state.Actuator.AxisErrors[i];

            // 詳細ステータスの引き継ぎ
            motor_states[i].InPosition = state.Actuator.InPosition[i];
            motor_states[i].ProfileOngoing = state.Actuator.ProfileOngoings[i];
            motor_states[i].IsFollowingError = state.Actuator.FollowingErrors[i];
            motor_states[i].VelocityProfile = state.Actuator.VelocityProfiles[i];
            motor_states[i].IsPositionCorrecting = state.Actuator.PositionCorrectings[i];
            motor_states[i].IsBrakeReleased = state.Actuator.BrakeReleasedStates[i];
            motor_states[i].MovingStatus = state.Actuator.MovingStatuses[i];
        }
    }

    // 2. 状態監視モニタへ結果を通知 (ログ・統計用)
    commMonitor.Update(success);

    // 3. 通信成功時の処理
    if (success) {
        bool all_on = true;
        bool any_on = false;
        bool any_hw_error = false;

        // JOINT_NUM_RC（上位定義の関節数）分ループ
        for(int i = 0; i < JOINT_NUM_RC && i < static_cast<int>(motor_states.size()); ++i) {
            const auto& m = motor_states[i];

            // 基本センサデータ
            state.Angles[i]   = m.PositionRad;
            state.Vels[i]     = m.VelocityRadS;
            state.Currents[i] = m.CurrentA;
            
            // アクチュエータ詳細データ (state.Actuator配下)
            state.Actuator.ServoOnStates[i]    = m.TorqueEnable;
            state.Actuator.IsMoving[i]         = m.IsMoving;
            state.Actuator.InPosition[i]       = m.InPosition;
            state.Actuator.MovingStatuses[i]   = m.MovingStatus;

            state.Actuator.ProfileOngoings[i]       = m.ProfileOngoing;
            state.Actuator.FollowingErrors[i]       = m.IsFollowingError;
            state.Actuator.VelocityProfiles[i]      = m.VelocityProfile;
            state.Actuator.PositionCorrectings[i]   = m.IsPositionCorrecting;
            state.Actuator.BrakeReleasedStates[i]   = m.IsBrakeReleased;

            state.Actuator.InputVoltages[i]    = m.InputVoltage;
            state.Actuator.Temperatures[i]     = m.Temperature;
            state.Actuator.CpuTemperatures[i]  = m.CpuTemperature;
            state.Actuator.TrajectoryAngles[i] = m.TrajectoryPositionRad;
            state.Actuator.TrajectoryVels[i]   = m.TrajectoryVelocityRadS;
            state.Actuator.AxisErrors[i]       = m.HardwareError;
            state.Actuator.PwmDuties[i]        = m.PwmDuty;
            state.Actuator.TorqueDetections[i] = m.TorqueDetection;

            // 全体状態の集約用
            if (m.TorqueEnable) {
                any_on = true;
            } else {
                all_on = false;
            }

            if (m.HardwareError != 0) {
                any_hw_error = true;
            }
        }
        
        // --- サーボON状態の排他制御 ---
        if (all_on && JOINT_NUM_RC > 0) {
            state.ServoOn = true;
            state.PartialServoOn = false; // 全軸ONなら「部分ON」はfalse
        } else {
            state.ServoOn = false;
            state.PartialServoOn = any_on; // 一部のみONの場合にtrue
        }
        
        // --- ログのサプレッション (HealthMonitorの利用) ---
        // 部分サーボONではない (!state.PartialServoOn) 状態を「正常(true)」とする
        bool is_healthy = !state.PartialServoOn;

        // 正常から異常（部分ON検知）に切り替わった「瞬間」だけ詳細を出力する
        if (partialServoMonitor.IsHealthy() && !is_healthy) {
            std::cerr << "[Motor] Partial Servo ON Detected. State: ";
            for (int i = 0; i < JOINT_NUM_RC; ++i) {
                // IDとON/OFF状態を出力 (MOTOR_IDSが使用できる前提)
                std::cerr << "ID" << MOTOR_IDS[i] << ":" 
                          << (state.Actuator.ServoOnStates[i] ? "ON " : "OFF ");
            }
            std::cerr << std::endl;
        }

        // モニターの更新 (内部でエラー発生時・復帰時の汎用ログがそれぞれ1回だけ出ます)
        partialServoMonitor.Update(is_healthy);

        // ハードウェアエラー検知時のみフラグを更新
        if (any_hw_error) {
            state.IsErrorActive = true; 
        }
        else{
            state.IsErrorActive = false; 
        }
    }
    if (!realIds.empty()) {
        DebugFunc::Instance().SetGpio20(!success); // 通信デバッグ用
    }
}

void RobotControl::updateOutputs(const ExecutionResult& exec_res, RobotCurrentState& current_state) {
    // 1. 指令種別で分岐
    switch (exec_res.Type) {
        case ExecutionResult::CommandType::MOTION_CONTROL:
            if (autoSyncWrite) {
                handleMotionControl(exec_res);
            }
            break;
        default:    //他の指令も追加可能性あり
            break;
    }

    // 2. レジスタアクセス要求があれば実行 (Type分岐ではなくフラグ判定)
    // ExecutionResultに追加した RegRequest 構造体を見る
    if (exec_res.RegRequest.IsRequest) {
        if (exec_res.RegRequest.IsSync) {
            handleSyncRegAccess(exec_res);
        } else {
            handleSingleRegAccess(exec_res);
        }
    }
    
    // 3. 現在の目標値をデータ構造体でも更新
    for(int i=0; i<JOINT_NUM_RC; ++i) {
            current_state.NextAngles[i] = exec_res.NextAngles[i];
            current_state.NextVels[i] = exec_res.NextVels[i];
    }
}

// パラメータ同期ヘルパー
void RobotControl::syncParameters() {
    // 有メモリから最新値をParameterManagerへ反映
    ParameterManager::Instance().SetRobotParams(SharedMemoryWrapper::Instance().GetRobotParams());
    ParameterManager::Instance().SetSystemParams(SharedMemoryWrapper::Instance().GetSystemParams());
}

// Motion Control (Sync Write: Position, Velocity, TorqueEnable...)
void RobotControl::handleMotionControl(const ExecutionResult& res) {
    const auto& currentParams = ParameterManager::Instance().GetRobotParams();
    auto& conv = Converter::Instance();

    std::map<int, mid::MotorProfile> profiles;
    std::map<int, bool> torque_enables;
    
    // 指令値変換
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        int id = MOTOR_IDS[i];
        mid::MotorProfile prof;
        
        // 基本プロファイル
        prof.PositionRad = res.NextAngles[i];
        prof.VelocityRadS = res.NextVels[i];
        prof.AccelerationRadS2 = res.NextAccelerations[i];

        // MicroArm用拡張プロファイル
        prof.GoalCurrentA = res.NextCurrents[i];
        prof.FeedForwardCurrentA = res.FeedForwardCurrents[i];
        prof.FeedForwardVelocityRadS = res.FeedForwardVels[i];
        prof.ManualBrakeControl = res.ManualBrakeControls[i];
        prof.BacklashControl = res.TogglePrecisionControl[i];

        // --- 速度・加速度制限値
        prof.MaxVelocityRadS = conv.DegToRad(currentParams.sp_max[i]);
        if (currentParams.j_acct > 0.0) {
            prof.MaxAccelerationRadS2 = prof.MaxVelocityRadS / currentParams.j_acct;
        } else {
            // 加速時間が0（またはマイナス）に設定されている場合のフォールバック
            prof.MaxAccelerationRadS2 = 0.0; 
        }

        // Indirect Addressingによりトルク指令も同時に送る
        prof.TorqueEnable = res.ServoOnStates[i];

        profiles[id] = prof;

        torque_enables[id] = res.ServoOnStates[i];
    }

    if(this->targetModule == TargetModule::Dynamixel)
    {
        // --- Dynamixelモジュール向けにトルクイネーブル通信 ---
        comm->SyncWriteTorque(torque_enables);
    }

    if(cmdTypeDbg == CmdTransmitType::NORMAL)
    {
        // 1回の通信で送信 (MicroArm時は25バイト通信、XM430時は12バイト通信)
        comm->SyncWriteControlCommands(profiles);
    }
    else
    {
        comm->SyncWriteGoalPosition(profiles);
    }
}

// Single Register Access
void RobotControl::handleSingleRegAccess(const ExecutionResult& res) {
    const auto& req = res.RegRequest;
    
    CommandResultLog log_entry;
    log_entry.Id = req.TargetId;
    log_entry.Address = req.Address;
    log_entry.IsRead = req.IsRead;

    // 現在処理中のコマンドコンテキストを取得し、ペイロードを初期化
    if (contextQueue.empty()) return;
    auto& ctx = contextQueue.back();
    ctx.Payload.clear();

    if (req.IsRead) {
        // --- Read ---
        auto val_opt = comm->ReadRegister(req.TargetId, req.Address, req.Length);
        
        // 応答構造体の構築 (2041h: RegReadRes)
        command::grp_2xxx::RegReadRes res_data{};

        if (val_opt.has_value()) {
            log_entry.Success = true;
            log_entry.Value = val_opt.value();
            
            res_data.result = static_cast<uint32_t>(command::ResultCode::SUCCESS);
            res_data.read_data = static_cast<uint32_t>(val_opt.value());
            
            // [Log] 読み出し成功
            std::cout << "[Reg] Read ID:" << req.TargetId 
                      << " Addr:" << req.Address 
                      << " Val:" << log_entry.Value 
                      << " (Success)" << std::endl;
        } else {
            log_entry.Success = false;
            log_entry.Value = 0;
            
            res_data.result = static_cast<uint32_t>(command::ResultCode::ERR_BUSY);
            res_data.read_data = 0;
            
            // [Log] 読み出し失敗
            std::cout << "[Reg] Read ID:" << req.TargetId 
                      << " Addr:" << req.Address 
                      << " (Failed)" << std::endl;
        }
        
        // ペイロードバッファへコピー
        auto* p = reinterpret_cast<uint8_t*>(&res_data);
        ctx.Payload.assign(p, p + sizeof(res_data));

    } else {
        // --- Write ---
        int32_t val_to_write = req.SingleData;
        
        bool result = comm->WriteRegister(req.TargetId, req.Address, req.Length, val_to_write);
        
        // 応答構造体の構築 (2043h: RegWriteRes)
        command::grp_2xxx::RegWriteRes res_data{};
        res_data.result = result ? static_cast<uint32_t>(command::ResultCode::SUCCESS) 
                                 : static_cast<uint32_t>(command::ResultCode::ERR_BUSY);

        log_entry.Success = result;
        log_entry.Value = val_to_write; 
        
        // [Log] 書き込み結果
        std::cout << "[Reg] Write ID:" << req.TargetId 
                  << " Addr:" << req.Address 
                  << " Val:" << val_to_write 
                  << " -> " << (result ? "Success" : "Failed") << std::endl;

        // ペイロードバッファへコピー
        auto* p = reinterpret_cast<uint8_t*>(&res_data);
        ctx.Payload.assign(p, p + sizeof(res_data));
    }

    // 結果保存
    commandLogs.push_back(log_entry);
}

void RobotControl::handleSyncRegAccess(const ExecutionResult& res) {
    const auto& req = res.RegRequest;

    // 現在処理中のコマンドコンテキストを取得し、ペイロードを初期化
    if (contextQueue.empty()) return;
    auto& ctx = contextQueue.back();
    ctx.Payload.clear();

    if (req.IsRead) {
        // --- Sync Read ---
        auto results = comm->SyncReadRegister(req.TargetIds, req.Address, req.Length);
        
        // 応答構造体の構築 (2045h: RegSyncReadRes)
        command::grp_2xxx::RegSyncReadRes res_data{};
        res_data.result = static_cast<uint32_t>(command::ResultCode::SUCCESS);
        std::memset(res_data.read_data, 0, sizeof(res_data.read_data));
        
        std::cout << "[Reg] SyncRead Addr:" << req.Address << " Len:" << req.Length << "\n";

        // 要求したIDについてログ作成
        for (int id : req.TargetIds) {
            CommandResultLog log_entry;
            log_entry.Id = id;
            log_entry.Address = req.Address;
            log_entry.IsRead = true;

            int idx = id - 1; // ID(1~6) -> 配列インデックス(0~5)

            if (results.count(id)) {
                log_entry.Success = true;
                log_entry.Value = results.at(id);
                
                if (idx >= 0 && idx < command::JOINT_NUM) {
                    res_data.read_data[idx] = static_cast<uint32_t>(log_entry.Value);
                }
                std::cout << "  ID:" << id << " Val:" << results.at(id) << "\n";
            } else {
                log_entry.Success = false;
                log_entry.Value = 0;
                res_data.result = static_cast<uint32_t>(command::ResultCode::ERR_BUSY); // 1つでも失敗でエラー扱い
                std::cout << "  ID:" << id << " (Fail)\n";
            }
            commandLogs.push_back(log_entry);
        }

        // ペイロードバッファへコピー
        auto* p = reinterpret_cast<uint8_t*>(&res_data);
        ctx.Payload.assign(p, p + sizeof(res_data));

    } else {
        // --- Sync Write ---
        bool tx_result = comm->SyncWriteRegister(req.Address, req.Length, req.WriteData);
        
        // 応答構造体の構築 (2047h: RegSyncWriteRes)
        command::grp_2xxx::RegSyncWriteRes res_data{};
        res_data.result = tx_result ? static_cast<uint32_t>(command::ResultCode::SUCCESS) 
                                    : static_cast<uint32_t>(command::ResultCode::ERR_BUSY);

        std::cout << "[Reg] SyncWrite Addr:" << req.Address << " (Count: " << req.WriteData.size() << ")\n";

        for (const auto& [id, val] : req.WriteData) {
            CommandResultLog log_entry;
            log_entry.Id = id;
            log_entry.Address = req.Address;
            log_entry.IsRead = false;
            log_entry.Success = tx_result;
            log_entry.Value = val;
            
            commandLogs.push_back(log_entry);
        }

        // ペイロードバッファへコピー
        auto* p = reinterpret_cast<uint8_t*>(&res_data);
        ctx.Payload.assign(p, p + sizeof(res_data));
    }
}

bool RobotControl::processRecvCommand(const RobotCurrentState& current_state) {
    auto cmd_opt = SharedMemoryWrapper::Instance().GetNextCommand();
    if (!cmd_opt) {
        return false;
    }

    std::cout << "========================================\n";
    std::cout << "[RobotControl] Command Received\n";
    std::cout << "  ID     : 0x" << std::hex << cmd_opt->cmd_id << std::dec << "\n";
    std::cout << "  Type   : " << cmd_opt->type << "\n";
    std::cout << "  Params : ";
    for(int i=0; i<8; ++i) std::cout << cmd_opt->params[i] << " ";
    std::cout << "\n";

    // Executorへ委譲
    auto acceptance = executor->ProcessCommand(*cmd_opt, current_state);

    if (acceptance.type == CommandAcceptance::REJECTED) {
        // 即時エラー返信
        std::cout << "  -> REJECTED: " << acceptance.message << "\n";
        SharedMemoryWrapper::Instance().SetCommandResult(
            cmd_opt->cmd_id, cmd_opt->transaction_id, cmd_opt->type, acceptance.errorCode, acceptance.message
        );
        std::cout << "========================================\n";
        return false;
    }

    // 受理 (SYNC or ASYNC)
    std::cout << "  -> " << acceptance.message << "\n";

    CommandContext ctx;
    ctx.CmdId = cmd_opt->cmd_id;
    ctx.TransactionId = cmd_opt->transaction_id;
    ctx.Type = cmd_opt->type;
    ctx.IsAsync = (acceptance.type == CommandAcceptance::ACCEPTED_ASYNC);

    // キューに積む
    contextQueue.push_back(ctx);
    
    std::cout << "========================================\n";
    return true; // 受理されたことを通知
}

void RobotControl::checkAndReplySyncCommands(const ExecutionResult& exec_res) {
    if (contextQueue.empty()) return;

    // 末尾にあるのが今回追加されたコマンド
    auto& ctx = contextQueue.back();

    // ASYNC(移動完了待ち)ならここでは何もしない
    if (ctx.IsAsync) return;

    // ここに来るのは ACCEPTED_SYNC のコマンド
    int32_t result_code = static_cast<int32_t>(ResultCode::SUCCESS);
    std::string msg = "Success";

    // HW通信結果チェック (RegRequestがあった場合)
    if (exec_res.RegRequest.IsRequest) {
        // 構造体ペイロードが生成されていれば、その中のresultを参照して判定する
        if (!ctx.Payload.empty()) {
            // ※応答構造体の先頭4バイトは必ず result (uint32_t) である仕様を利用
            uint32_t payload_result = *reinterpret_cast<const uint32_t*>(ctx.Payload.data());
            result_code = static_cast<int32_t>(payload_result);
            // ペイロードの内容を文字列化 (16進数表示)
            std::stringstream ss;
            ss << "[Payload: " << ctx.Payload.size() << " bytes] Data: ";
            for (size_t i = 0; i < ctx.Payload.size(); ++i) {
                ss << std::hex << std::setw(2) << std::setfill('0') 
                   << static_cast<int>(ctx.Payload[i]) << " ";
            }
            msg = ss.str();
        } else if (!commandLogs.empty()) {
            const auto& log = commandLogs.back();
            if (!log.Success) {
                result_code = static_cast<int32_t>(ResultCode::ERR_BUSY);
                msg = "Hardware Communication Failed";
            }
        }
    }

    std::cout << "[CmdReply][SYNC ] CmdID: 0x" << std::hex << ctx.CmdId << std::dec
              << " | TransID: " << ctx.TransactionId
              << " | Type: " << ctx.Type
              << " | Result: " << result_code
              << " | Msg: " << msg << std::endl;

    // 返信
    SharedMemoryWrapper::Instance().SetCommandResult(
        ctx.CmdId, 
        ctx.TransactionId, 
        ctx.Type,
        result_code, 
        msg,            // Payloadが空でない場合、内部でこの文字列は破棄・無視される
        ctx.Payload
    );
    
    // 完了につき削除
    contextQueue.pop_back();
}

void RobotControl::checkAndReplyAsyncCommands(const ExecutionResult& exec_res) {
    // Executorからのステータス通知がないなら何もしない
    if (exec_res.Status == ExecutionResult::ExitStatus::NONE || 
        exec_res.Status == ExecutionResult::ExitStatus::CONTINUE) {
        return;
    }

    // キューの中から、Executorが完了報告してきたIDと一致するものを探す (ID検索)
    // 通常は1つしかないはずだが、ロバスト性のために走査する
    for (auto it = contextQueue.begin(); it != contextQueue.end(); ++it) {
        
        // IDが一致するか？
        if (it->TransactionId == exec_res.FinishedTransactionId && it->Type == exec_res.FinishedType) {
            
            // Syncコマンドが誤って検索に引っかからないように（通常ありえないが念のため）
            if (!it->IsAsync) {
                // Async完了通知なのにSyncコマンドとIDが被る異常事態 -> 無視して次へ
                continue;
            }

            int32_t code = static_cast<int32_t>(ResultCode::SUCCESS);
            std::string msg = "";

            switch (exec_res.Status) {
                case ExecutionResult::ExitStatus::FINISHED_SUCCESS:
                    code = static_cast<int32_t>(ResultCode::SUCCESS);
                    msg = "Finished";
                    break;
                
                case ExecutionResult::ExitStatus::FINISHED_INTERRUPTED:
                    code = static_cast<int32_t>(ResultCode::RESULT_INTERRUPTED);
                    msg = "Interrupted";
                    break;

                case ExecutionResult::ExitStatus::FINISHED_ERROR:
                    code = static_cast<int32_t>(ResultCode::ERR_BUSY);
                    msg = executor->GetLastError();
                    break;

                default:
                    break;
            }

            std::cout << "[CmdReply][ASYNC] CmdID: 0x" << std::hex << it->CmdId << std::dec
                      << " | TransID: " << it->TransactionId
                      << " | Type: " << it->Type
                      << " | Result: " << code
                      << " | Msg: " << msg << std::endl;
            
            // 返信
            SharedMemoryWrapper::Instance().SetCommandResult(
                it->CmdId, 
                it->TransactionId, 
                it->Type,
                code, 
                msg
            );

            // キューから削除してループを抜ける
            contextQueue.erase(it);
            return; // 1回のTickで1つの完了通知しか来ない前提
        }
    }

    // もしIDが見つからなかった場合
    // (例: 既にタイムアウト等で削除された、あるいは起動直後の不定状態など)
    // ログを出してスルーする
    std::cerr << "[RobotControl] Warn: Completed ID " << exec_res.FinishedTransactionId 
              << " not found in queue.\n";
}

void RobotControl::spinWaitMicroseconds(int microseconds) {
    if (microseconds <= 0) return;

    auto start = std::chrono::steady_clock::now();
    auto end = start + std::chrono::microseconds(microseconds);

    // 指定時間になるまでスピンして待つ
    while (std::chrono::steady_clock::now() < end) {
        // CPUを100%使い切るのを少しでも防ぐため、アーキテクチャによっては
        // _mm_pause() (x86) や asm volatile("yield") (ARM) を入れることもあります。
        // ここでは汎用性のため、ごく短い std::this_thread::yield() を使用します。
        // ※ OSによっては yield のオーバーヘッドが大きすぎる場合があるため、
        //   厳密さを求めるなら中身を完全に空（ volatile int a=0; など ）にしてください。
        std::this_thread::yield(); 
    }
}

} // namespace robot_control::app