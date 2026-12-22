#ifndef APP_EXECUTOR_HPP
#define APP_EXECUTOR_HPP

#include "common_types.hpp"
#include "mid/IDynamixelComm.hpp"
#include "shared_spec.hpp" // Command構造体用
#include "app/TrajectoryCalculator.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "CommandDef.hpp"
#include "CommandStruct.hpp"
#include <optional>
#include <vector>
#include <string>
#include <map>
#include <array>

namespace robot_control::app {

// 実行状態
enum class ExecutorState {
    SERVO_OFF,            // サーボOFF (フリー状態・位置追従)
    WAIT_SERVO_ON,        // 追加: サーボON待機 (実機のON完了を待つ)
    IDLE,                 // サーボON待機 (位置保持)
    MOVING_PTP,           // PTP移動中
    MOVING_LIN,           // 直線移動中
    MOVING_CP,            // 連続軌道移動中
    WAIT_ARRIVAL,         // 目標到達待機 (通常精度)
    WAIT_HIGH_PRECISION,  // 目標到達待機 (高精度・バックラッシュ制御ON)
    MANUAL_BRAKE_RELEASE, // 手動ブレーキ解除状態 (サーボOFF)
    STOPPING,             // 停止処理中
    ERROR                 // エラー状態
};

// コマンド受理結果定義
struct CommandAcceptance {
    enum Type {
        REJECTED,       // 拒否 (即時エラー返信)
        ACCEPTED_SYNC,  // 受理 (同一周期内のHW通信後に返信)
        ACCEPTED_ASYNC  // 受理 (動作完了/中断/エラー発生時に返信)
    } type;
    
    int32_t errorCode;      // REJECTED時のエラーコード (またはSUCCESS)
    std::string message;    // メッセージ

    // ヘルパー: 成功(Sync)
    static CommandAcceptance Sync() { return {ACCEPTED_SYNC, 0, "Accepted"}; }
    // ヘルパー: 成功(Async)
    static CommandAcceptance Async() { return {ACCEPTED_ASYNC, 0, "Accepted (Async)"}; }
    // ヘルパー: 拒否
    static CommandAcceptance Reject(int32_t code, const std::string& msg) { return {REJECTED, code, msg}; }
};

// 指令の実行結果と、次のサイクルへの要求
struct ExecutionResult {
    enum class CommandType {
        MOTION_CONTROL
    } Type = CommandType::MOTION_CONTROL; // Public変数: Type

    // --- MOTION_CONTROL 用 (基本) ---
    JointVector NextAngles = {0};          // 目標位置 [rad]
    JointVector NextVels = {0};            // 目標速度 [rad/s]
    JointVector NextAccelerations = {0};   // 目標加速度 [rad/s^2]

    // --- MOTION_CONTROL 用 (MicroArm拡張) ---
    JointVector NextCurrents = {0};        // 目標電流 [A]
    JointVector FeedForwardCurrents = {0}; // FF電流 [A]
    JointVector FeedForwardVels = {0};     // FF速度 [rad/s]
    std::array<uint8_t, JOINT_NUM_RC> ManualBrakeControls = {0}; // 手動ブレーキ制御
    std::array<uint8_t, JOINT_NUM_RC> TogglePrecisionControl = {0};    // 高精度位置合わせ制御

    // --- サーボ指令 ---
    bool ServoOn = false;                                   // 全体(代表)のサーボ状態
    std::array<bool, JOINT_NUM_RC> ServoOnStates = {false}; // 個別軸のサーボ状態

    enum class ExitStatus {
        NONE,               // 実行中の非同期コマンドなし (初期値)
        CONTINUE,           // 継続中
        FINISHED_SUCCESS,   // 正常完了 (到達)
        FINISHED_INTERRUPTED, // 中断完了 (STOPPING経由の停止)
        FINISHED_ERROR      // エラー停止
    } Status = ExitStatus::NONE;
    uint32_t FinishedTransactionId = 0;
    uint32_t FinishedType = 0;


    // --- レジスタアクセス用 ---
    struct RegAccessStruct {
        bool IsRequest = false;
        bool IsRead = false;
        bool IsSync = false;      // 制御分岐用フラグ
        int Address = 0;
        int Length = 0;

        // Single用
        int TargetId = 0;
        int32_t SingleData = 0;

        // Sync用 (拡張)
        std::vector<int> TargetIds;       // Sync Read用 (任意のIDリスト)
        std::map<int, int32_t> WriteData; // Sync Write用 (ID -> Data のマップ)
    } RegRequest;

    MotionStatus CurrentMotionStatus;
};

class Executor {
public:
    /**
     * @brief コンストラクタ
     * @param control_cycle_ms 制御周期[ms]
     * @param robot_params ロボットパラメータ構造体
     * @param sys_params システムパラメータ構造体
     */
    // 変更: 構造体を受け取るように修正
    Executor(double control_cycle_ms, const RobotParams& robot_params, const SystemParams& sys_params, TargetModule target_module);
    
    /**
     * @brief コマンド処理
     * @param cmd 受信コマンド
     * @param current_state 現在のロボット状態 (構造体)
     * @return CommandAcceptance構造体
     */
    CommandAcceptance ProcessCommand(
        const Command& cmd,
        const RobotCurrentState& current_state
    );

    /**
     * @brief 周期実行（1ステップ進める）
     * @return 次の周期の目標値
     */
    ExecutionResult Tick(const RobotCurrentState& current_state);

    /**
     * @brief 緊急停止要求
     */
    void StopMotion();

    /**
     * @brief 現在の状態取得
     */
    ExecutorState GetState() const;

    bool IsInMotion() const;
    
    /**
     * @brief 直近のエラーメッセージ取得
     */
    std::string GetLastError() const;

private:
    TargetModule targetModule;
    ExecutorState state = ExecutorState::SERVO_OFF;
    TrajectoryCalculator trajCalc;
    std::vector<motion::WayPoint> cpWaypoints;
    
    std::string lastErrorMsg;
    double dt; // [s]
    double arrivalTimer = 0.0;
    static constexpr double ARRIVAL_TIMEOUT = 1.0; // 1秒

    // 高精度位置合わせ用タイマー・タイムアウト
    double highPrecisionTimer = 0.0;
    static constexpr double HIGH_PRECISION_TIMEOUT = 2.0; // 高精度到達判定用タイムアウト

    double servoOnTimer = 0.0;
    static constexpr double SERVO_ON_TIMEOUT = 3.0; // サーボON完了待ちタイムアウト[s]

    static constexpr double HIGH_PRECISION_THRES_RAD = 0.00174533; // 約0.1deg（将来的にパラメータへ移行）

    ExecutionResult::ExitStatus currentExitStatus = ExecutionResult::ExitStatus::CONTINUE;
    uint32_t activeAsyncTransactionId = 0;
    uint32_t activeAsyncType = 0;
    bool isAsyncExecuting = false;

    // --- 変数構造化: データの流れを明確にする ---

    // 1. UserIntent: ユーザーからの要求 (ProcessCommandで更新)
    struct UserIntent {
        std::array<bool, JOINT_NUM_RC> ServoOnStates = {false};
        std::array<uint8_t, JOINT_NUM_RC> ManualBrakeControls = {0};
        std::array<uint8_t, JOINT_NUM_RC> HighPrecisionTarget = {0};
        std::array<uint8_t, JOINT_NUM_RC> TogglePrecisionControl = {0};
        ExecutionResult::RegAccessStruct PendingRegReq;
    } intent;

    // 2. CurrentSetpoint: 現在の制御目標値 (Tickで更新・維持)
    struct CurrentSetpoint {
        JointVector Angles = {0}; // 角度指令
        JointVector Vels = {0};   // 速度指令
        JointVector Accs = {0};   // 加速度指令 (ログ用)
    } setpoint;

    // Tick内部ロジック (3層構造)
    void checkSafety(const RobotCurrentState& current_state);
    void tickServoOff(const RobotCurrentState& current_state);
    void tickWaitServoOn(const RobotCurrentState& current_state);
    void tickIdle();                    // Phase 2: Dispatch (Idle)
    void tickMoving();                  // Phase 2: Dispatch (Moving)
    void tickWaitArrival(const RobotCurrentState& current_state);
    void tickWaitHighPrecision(const RobotCurrentState& current_state);
    void tickManualBrakeRelease(const RobotCurrentState& current_state);
    void tickStopping();                // Phase 2: Dispatch (Stopping)
    void tickError(const RobotCurrentState& current_state);                   // Phase 2: Dispatch (Error)
    void updateResult(ExecutionResult& res); // Phase 3: Act

    // コマンドハンドラ
    CommandAcceptance handleJointAngleCmd(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleTcpPoseCmd(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleJogInchingCmd(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleCpAddWaypointCmd(const Command& cmd);
    CommandAcceptance handleCpExecuteCmd(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleCpClearWaypointCmd(const Command& cmd);
    CommandAcceptance handleServoOnOff(const Command& cmd);
    CommandAcceptance handlePartialServoOnOff(const Command& cmd);
    CommandAcceptance handleManualBrakeCmd(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleErrorReset(const Command& cmd, const RobotCurrentState& current_state);
    CommandAcceptance handleStopCmd(const Command& cmd);
    CommandAcceptance handleRegReadCmd(const Command& cmd);
    CommandAcceptance handleRegWriteCmd(const Command& cmd);
    CommandAcceptance handleRegSyncReadCmd(const Command& cmd);
    CommandAcceptance handleRegSyncWriteCmd(const Command& cmd);
};

} // namespace robot_control::app

#endif // APP_EXECUTOR_HPP