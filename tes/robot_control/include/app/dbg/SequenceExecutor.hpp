#ifndef SEQUENCE_EXECUTOR_HPP
#define SEQUENCE_EXECUTOR_HPP

#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <mutex>
#include "app/dbg/CsvParser.hpp"

namespace robot_control::app {
    class DebugCmdIf;
}

namespace robot_control::app::dbg {

/**
 * @brief CSVシーケンスを実行するクラス
 * - 別スレッドで動作
 * - WAITコマンドの処理
 * - DebugCmdIfへのコマンド委譲と完了待ち合わせ
 */
class SequenceExecutor {
public:
    // DebugCmdIfの参照を受け取って初期化
    explicit SequenceExecutor(DebugCmdIf& cmd_if);
    ~SequenceExecutor();

    /**
     * @brief シーケンス実行を開始する (別スレッド起動)
     * @param filename ファイル名 (../seq/ 以下の相対パスを想定)
     * @param loop trueならAbortされるまで無限ループ
     * @return true: 起動成功, false: ファイルなし/実行中など
     */
    bool Start(const std::string& filename, bool loop = false, bool ignore_errors = false);
    /**
     * @brief 実行中のシーケンスを中断する
     * ロボットへの停止命令は行わず、スクリプトの進行のみを止める
     */
    void Abort();

    /**
     * @brief 現在実行中かどうか
     */
    bool IsRunning() const;

private:
    void threadLoop(std::string filepath, bool loop, bool ignore_errors);
    bool processRow(const std::vector<std::string>& tokens);
    
    // WAITコマンド処理 (Abort割り込み可能なスリープ)
    bool waitMs(int ms);

    DebugCmdIf& cmdIf_;
    CsvParser parser_;

    std::thread workerThread_;
    std::atomic<bool> isRunning_{false};
    std::atomic<bool> abortRequested_{false};
    
    // スレッド排他用 (Start/Abortの競合防止)
    std::mutex mtx_;
};

} // namespace robot_control::app::dbg

#endif // SEQUENCE_EXECUTOR_HPP