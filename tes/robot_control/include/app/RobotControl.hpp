#ifndef APP_ROBOT_CONTROL_HPP
#define APP_ROBOT_CONTROL_HPP

#include "common_types.hpp"
#include "app/AppConfig.hpp"
#include "app/Executor.hpp"
#include "mid/IDynamixelComm.hpp"
#include <atomic>
#include <memory>
#include <thread>
#include <deque>
#include "app/ParameterManager.hpp"

namespace robot_control::app {

class RobotControl {
public:
    explicit RobotControl(const AppConfig& config);
    ~RobotControl();

    // R/W実行結果ログ構造体
    struct CommandResultLog {
        int Id;             // 対象ID
        int Address;        // アドレス
        bool IsRead;        // Readコマンドだったか
        bool Success;       // 通信成功可否
        int32_t Value;      // Read時の値 (Write時は書き込んだ値などを入れても良い)
        // タイムスタンプを入れるなら uint64_t timestamp_us;
    };

    /**
     * @brief 初期化処理
     * @param use_default_params trueの場合、共有メモリ待機をスキップしデフォルト値をロード
     * @return 成功なら true
     */
    bool Initialize(bool use_default_params = false);

    /**
     * @brief リアルタイム制御ループの開始
     * この関数は呼び出し元スレッドをブロックし、シャットダウン要求があるまで戻らない
     */
    void Run();

    /**
     * @brief 終了要求
     */
    void RequestShutdown();

    // 結果取得用アクセサ (デバッグや共有メモリへの転送用)
    const std::vector<CommandResultLog>& GetCommandLogs() const { return commandLogs; }

    // バッファクリア用
    void ClearCommandLogs() { commandLogs.clear(); }

private:    
    // コマンドコンテキスト管理
    struct CommandContext {
        uint32_t CmdId;
        uint32_t TransactionId;
        uint32_t Type;
        bool IsAsync;           // ACCEPTED_ASYNCのコマンドか
        std::vector<uint8_t> Payload;
    };

    // 制御周期
    double controlCycleMs;  //動作中の変更は不可

    // モジュールタイプを保持する内部変数
    TargetModule targetModule;

    // メカニカルモデルを保持する内部変数
    MechanicalModel mechModel;

    // 実行中・待機中のコマンドを管理するキュー
    std::deque<CommandContext> contextQueue;

    // 通信インターフェース (ポリモーフィズムでDummy/Real切り替え)
    std::unique_ptr<mid::IDynamixelComm> comm;
    
    // 実行管理
    std::unique_ptr<Executor> executor;

    // --- 制御用状態変数 ---
    std::atomic<bool> shutdownRequested{false};
    bool isInitialized = false;

    // --- パラメータ管理
    bool useDefaultParams = false; // デバッグモードフラグ
    
    // 現在のロボット状態 (メインループ内で保持)
    RobotCurrentState currentState;

    // 結果保持用バッファ
    std::vector<CommandResultLog> commandLogs;

    // [DEBUG]デバッグ用の変数
    std::vector<int> realIds;
    bool autoSyncRead;
    bool autoSyncWrite;
    int dbgDelayUs;
    CmdTransmitType cmdTypeDbg;

    HealthMonitor commMonitor{"Comm", "ReadCurrentState"};
    HealthMonitor frameSkipMonitor{"System", "Real-time Loop Deadline"};
    HealthMonitor partialServoMonitor{"Motor", "PartialServoStatus"};

    // --- 内部ヘルパー ---
    void updateInputs(RobotCurrentState& state);
    void updateOutputs(const ExecutionResult& exec_res, RobotCurrentState& current_state);
    void syncParameters();
    void handleMotionControl(const ExecutionResult& res);
    void handleSingleRegAccess(const ExecutionResult& res);
    void handleSyncRegAccess(const ExecutionResult& res);
    bool processRecvCommand(const RobotCurrentState& current_state);
    void checkAndReplySyncCommands(const ExecutionResult& exec_res);
    void checkAndReplyAsyncCommands(const ExecutionResult& exec_res);
    void spinWaitMicroseconds(int microseconds);
};

} // namespace robot_control::app

#endif // APP_ROBOT_CONTROL_HPP