#include "app/dbg/SequenceExecutor.hpp"
#include "app/dbg/DebugCmdIf.hpp" // DebugCmdIfの完全な定義が必要
#include <iostream>
#include <filesystem>
#include <chrono>
#include <unistd.h>
#include <sys/types.h>
#include <pwd.h>
#include <cstdlib> // getenv

namespace robot_control::app::dbg {

SequenceExecutor::SequenceExecutor(DebugCmdIf& cmd_if)
    : cmdIf_(cmd_if)
{
}

SequenceExecutor::~SequenceExecutor() {
    Abort();
    if (workerThread_.joinable()) {
        workerThread_.join();
    }
}

bool SequenceExecutor::Start(const std::string& filename, bool loop, bool ignore_errors) {
    std::lock_guard<std::mutex> lock(mtx_);

    if (isRunning_) {
        std::cerr << "[Seq] Already running. Please abort first." << std::endl;
        return false;
    }

    // --- ホームディレクトリ検出ロジック (DebugFunc::cmdLogDump準拠) ---
    std::string seq_dir_str = "seq"; // フォールバック
    
    const char* sudo_user = std::getenv("SUDO_USER");
    if (sudo_user) {
        // sudo実行時はSUDO_USERのホームディレクトリを取得
        struct passwd* pw = getpwnam(sudo_user);
        if (pw) {
            seq_dir_str = std::string(pw->pw_dir) + "/seq";
        }
    } else {
        // 通常実行時はHOME環境変数
        const char* home_env = std::getenv("HOME");
        if (home_env) {
            seq_dir_str = std::string(home_env) + "/seq";
        }
    }
    
    // パス結合: ~/seq/filename
    namespace fs = std::filesystem;
    fs::path target_path = fs::path(seq_dir_str) / filename;
    
    // ファイル存在チェック
    if (!fs::exists(target_path)) {
        std::cerr << "[Seq] File not found: " << target_path << std::endl;
        return false;
    }

    // 以前のスレッドがあればjoinしておく
    if (workerThread_.joinable()) {
        workerThread_.join();
    }

    // フラグ初期化
    abortRequested_ = false;
    isRunning_ = true;

    // スレッド起動 (パスは文字列化して渡す)
    workerThread_ = std::thread(&SequenceExecutor::threadLoop, this, target_path.string(), loop, ignore_errors);

    return true;
}

void SequenceExecutor::Abort() {
    if (isRunning_) {
        abortRequested_ = true;
        std::cout << "[Seq] Abort requested..." << std::endl;
    }
}

bool SequenceExecutor::IsRunning() const {
    return isRunning_;
}

void SequenceExecutor::threadLoop(std::string filepath, bool loop, bool ignore_errors) {
    std::cout << "[Seq] Thread Started. Target: " << filepath 
              << (loop ? " (LOOP)" : " (ONCE)") 
              << (ignore_errors ? " [FORCE]" : "") << std::endl;

    // 1. CSVロード
    if (!parser_.Load(filepath)) {
        isRunning_ = false;
        return;
    }

    size_t row_count = parser_.GetRowCount();
    if (row_count == 0) {
        std::cerr << "[Seq] Empty sequence file." << std::endl;
        isRunning_ = false;
        return;
    }

    // 2. 実行ループ
    do {
        for (size_t i = 0; i < row_count; ++i) {
            // 中断チェック
            if (abortRequested_) break;

            // 1行取得して実行
            auto tokens = parser_.GetRow(i);
            if (!processRow(tokens)) {
                // エラー無視オプションが有効な場合はスキップして続行
                if (ignore_errors) {
                    std::cerr << "[Seq] Error at line " << (i + 1) << " (Ignored due to 'force' option). Continuing..." << std::endl;
                    continue; // 次の行へ
                } else {
                    std::cerr << "[Seq] Error at line " << (i + 1) << ". Stopping sequence." << std::endl;
                    abortRequested_ = true;
                    break;
                }
            }
        }
    } while (loop && !abortRequested_);

    std::cout << "[Seq] Thread Finished." << std::endl;
    isRunning_ = false;
}

bool SequenceExecutor::processRow(const std::vector<std::string>& tokens) {
    if (tokens.empty()) return true; // 空行はスルー

    std::string cmd = tokens[0];

    // --- A. WAITコマンド ---
    if (cmd == "WAIT") {
        if (tokens.size() < 2) {
            std::cerr << "[Seq] WAIT missing args." << std::endl;
            return false;
        }
        try {
            int ms = std::stoi(tokens[1]);
            std::cout << "[Seq] WAIT " << ms << "ms..." << std::endl;
            return waitMs(ms);
        } catch (...) {
            std::cerr << "[Seq] Invalid WAIT time." << std::endl;
            return false;
        }
    }

    // --- B. その他のコマンド (DebugCmdIfへ委譲) ---
    // 結果待ち合わせのため、TransIDを受け取る
    uint32_t trans_id = 0;
    bool needs_wait = false;

    // DebugCmdIfに「スクリプトからの実行」を依頼
    bool accepted = cmdIf_.ExecuteFromScript(tokens, trans_id, needs_wait);

    if (!accepted) {
        std::cerr << "[Seq] Command rejected: " << cmd << std::endl;
        return false;
    }

    // 必要であれば完了待ち (ブロッキング)
    // MVJなどの移動コマンドは needs_wait = true で返ってくる想定
    if (needs_wait) {
        // 結果待ち (Abortで中断可能にするため、内部でポーリング待機などを想定)
        int32_t res_code = 0;
        std::string res_msg;
        bool result = cmdIf_.WaitForResult(trans_id, [this](){ return (bool)abortRequested_; }, res_code, res_msg); // [変更]
        
        if (!result) {
            if (abortRequested_) {
                std::cout << "[Seq] Wait aborted." << std::endl;
            } else {
                // [変更] エラーコードとメッセージを出力するように修正
                std::cerr << "[Seq] Command execution failed (Result Error Code: " << res_code << ", Msg: " << res_msg << ")." << std::endl;
            }
            return false;
        }
    }

    return true;
}

bool SequenceExecutor::waitMs(int ms) {
    // 10ms刻みでスリープし、Abort要求を素早く検知できるようにする
    int elapsed = 0;
    while (elapsed < ms) {
        if (abortRequested_) return false;
        
        int chunk = 10;
        if (ms - elapsed < chunk) chunk = ms - elapsed;
        
        std::this_thread::sleep_for(std::chrono::milliseconds(chunk));
        elapsed += chunk;
    }
    return true;
}

} // namespace robot_control::app::dbg