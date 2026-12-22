#ifndef DEBUG_CMD_IF_HPP
#define DEBUG_CMD_IF_HPP

#include <vector>
#include <string>
#include <cstdint>
#include "CommandDef.hpp"
#include "CommandStruct.hpp"
#include "shared_spec.hpp"
#include <functional>
#include <memory>

namespace robot_control::app {

namespace dbg {
    class SequenceExecutor;
}

class DebugCmdIf {
public:
    DebugCmdIf();
    ~DebugCmdIf();

    using LogStartFunc = std::function<void()>;
    using LogActionFunc = std::function<void()>;
    void SetLogStartCallback(LogStartFunc func) { logStartCallback_ = func; }
    void SetLogStopCallback(LogActionFunc func) { logStopCallback_ = func; } 
    void SetLogDumpCallback(LogActionFunc func) { logDumpCallback_ = func; }

    // 各コマンドの実行関数 (対話形式で入力を受け付け、実行する)
    void ExecuteServoOnOff();
    void ExecuteJointMove();              // PTP (Joint)
    void ExecuteTcpMove(bool is_linear);  // PTP (Pose) or LIN (Linear)
    void ExecuteJogInching();
    void ExecuteCpAddWaypoint();
    void ExecuteCpExecute();
    void ExecuteCpClearWaypoint();
    void ExecuteErrorReset();
    void ExecuteBrakeControl();

    void ShowCommandResults();

    // アクチュエータ向けコマンドの実行関数
    void ExecuteRegisterAccess();      // 単体 Read/Write
    void ExecuteSyncRegisterAccess();  // Sync Read/Write
    void ExecuteReadFirmwareVersion();
    void ExecuteFlashSave();
    void ExecuteSetZeroPosition();
    void ExecuteReadGains();
    void ExecuteGainTuning();
    void ExecuteDumpRegisters();
    void ExecuteProfileControl();
    void ExecuteDebugCommandDispatcher();

    // シーケンス制御 (DebugFuncから呼ばれる) ---
    // seq <filename> [loop]
    void CmdSeq(const std::string& filename, bool loop = false, bool ignore_errors = false);
    // abort
    void CmdAbort();
    // 実行中かどうか
    bool IsSequenceRunning() const;
    // 結果キューのクリア (読み捨て)
    void ClearCommandResults();

    // --- パラメータ設定 (DebugFunc / SequenceExecutor 共通) ---
    void SetVelocity(double val);
    void SetSpeed(double val);
    void SetAccTime(double val);
    void SetTcpAccTime(double val);
    void SetCpRange(double val);

    // --- スクリプト実行用インターフェース (SequenceExecutorから呼ばれる) ---
    /**
     * @brief CSVの1行を実行する
     * @param tokens コマンドと引数のリスト
     * @param out_cmd_id 発行されたコマンドID (Wait用) ※TransIDから変更
     * @param out_needs_wait 完了待ちが必要か
     * @return true: 受付成功
     */
    bool ExecuteFromScript(const std::vector<std::string>& tokens, uint32_t& out_cmd_id, bool& out_needs_wait);

    /**
     * @brief 結果待ち合わせ (CmdIdを見てArrivedになるまでブロック)
     * @param target_cmd_id 待ち合わせ対象のコマンドID
     * @param abort_check 中断判定関数
     * @param out_code [出力] 結果コード (0: 成功, それ以外: エラー)
     * @param out_msg  [出力] 結果メッセージや読み出し値の文字列
     * @param out_payload [出力オプション] 構造体の生データ（ペイロード）が必要な場合に指定
     * @return true: 完了, false: 中断/エラー
     */
    bool WaitForResult(uint32_t target_cmd_id, 
                       std::function<bool()> abort_check, 
                       int32_t& out_code, 
                       std::string& out_msg,
                       std::vector<uint8_t>* out_payload = nullptr);

private:
    // --- ヘルパー ---
    void showCurrentStatus();
    bool sendCommand(uint32_t cmd_id, const void* payload_data, size_t payload_size, uint32_t* out_trans_id = nullptr);
    bool sendCommand(uint32_t cmd_id, uint32_t* out_trans_id = nullptr);
    void askAndStartLog();

    // --- アクチュエータレジスタ専用ヘルパー ---
    bool HelperRegRead(int id, int addr, int len, uint32_t& out_val);
    bool HelperRegWrite(int id, int addr, int len, uint32_t data);
    bool HelperRegSyncRead(int addr, int len, std::vector<uint32_t>& out_vals);
    bool HelperRegSyncWrite(int addr, int len, uint32_t data);

    // パラメータ書き換え (要件A)
    void updateRobotParamDouble(int param_key_id, double value, int index = 0);

    // 入力補助
    bool getUserInputDouble(const std::string& prompt, double& out_val);
    bool getUserInputVector(const std::string& prompt, int count, std::vector<double>& out_vec);
    bool getUserInputInt(const std::string& prompt, int& out_val);
    bool getUserInputAxisList(const std::string& prompt, std::vector<double>& out_flags);
    
    // 単位変換定数
    static constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;
    static constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;
    static constexpr double MM2M    = 0.001;
    static constexpr double M2MM    = 1000.0;

    // シーケンス実行クラス
    std::unique_ptr<dbg::SequenceExecutor> seqExecutor_;

    LogStartFunc logStartCallback_;
    LogActionFunc logStopCallback_;
    LogActionFunc logDumpCallback_;

    // トランザクションID管理
    uint32_t transactionIdCounter_ = 0;
    uint32_t getNextTransactionId(); // トランザクションID取得・更新ヘルパー
};

} // namespace robot_control::app

#endif // DEBUG_CMD_IF_HPP