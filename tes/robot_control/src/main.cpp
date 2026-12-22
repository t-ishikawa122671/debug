#include "app/RobotControl.hpp"
#include "app/AppConfig.hpp" // [追加]
#include <iostream>
#include <csignal>
#include <sched.h>
#include <unistd.h>
#include <sys/mman.h>

// グローバルインスタンスへのポインタ（シグナルハンドラ用）
robot_control::app::RobotControl* gApp = nullptr;

void signalHandler(int signum) {
    if (gApp) {
        std::cout << "\n[Main] Signal " << signum << " received. Requesting shutdown..." << std::endl;
        gApp->RequestShutdown();
    }
}

// リアルタイム設定 (REQ-AC-003)
bool setupRealtime() {
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        // 開発中はエラーログを抑制しても良い
    }
    struct sched_param param;
    param.sched_priority = 40; 
    if (sched_setscheduler(0, SCHED_FIFO, &param) == -1) {
        return false; 
    }
    return true;
}

int main(int argc, char** argv) {
    // 1. 引数解析と設定生成
    auto config = robot_control::app::AppConfig::Parse(argc, argv);

    // CPU Affinity 設定 ---
    if (config.TargetCore >= 0) {
        cpu_set_t cpuset;
        CPU_ZERO(&cpuset);
        CPU_SET(config.TargetCore, &cpuset);

        // 現在のプロセス(PID=0)を 指定コア にバインド
        if (sched_setaffinity(0, sizeof(cpu_set_t), &cpuset) == 0) {
            std::cout << "[System] CPU Affinity set to Core " << config.TargetCore << std::endl;
        } else {
            perror("[System] Failed to set CPU affinity");
            // 失敗しても続行するか、returnするかはポリシー次第ですが、
            // ここでは警告を出して続行します。
        }
    }

    // 2. バナー表示
    config.PrintBanner();

    // 3. シグナル登録
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    // 4. アプリケーション生成 (設定からRealIdsを渡す)
    robot_control::app::RobotControl app(config);
    gApp = &app;

    // 5. 初期化 (設定からパラメータフラグを渡す)
    if (!app.Initialize(config.UseDefaultParams)) {
        std::cerr << "[Main] Initialization failed. Exiting." << std::endl;
        return 1;
    }

    // 6. リアルタイム設定 & 実行
    if (setupRealtime()) {
        std::cout << "[Main] Real-time mode enabled." << std::endl;
    } else {
        std::cout << "[Main] Running in normal scheduling mode." << std::endl;
    }

    app.Run();

    std::cout << "[Main] Process finished." << std::endl;
    return 0;
}