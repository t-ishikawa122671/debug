#include "app/dbg/DebugFunc.hpp"
#include "app/kinematics/Converter.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "common_types.hpp"
#include "app/dbg/DebugCmdIf.hpp"
#include "app/ParameterManager.hpp"

#include <iostream>
#include <string>
#include <iomanip>
#include <chrono>
#include <fstream>
#include <filesystem>
#include <cstdlib>
#include <algorithm>

#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <pwd.h>

namespace robot_control::app {

DebugFunc& DebugFunc::Instance() {
    static DebugFunc instance;
    return instance;
}

DebugFunc::DebugFunc() {
    // Time Log初期化
    timeBuffer.resize(MAX_LOG_LOOPS);
    for(auto& rec : timeBuffer) {
        rec.fill(TIME_INVALID);
    }
    // Data Log初期化
    dataLogBuffer.resize(MAX_DLOG_LOOPS);
    // staging初期化
    stagingData = DataLogRecord{};
}

DebugFunc::~DebugFunc() {
    Stop();
}

void DebugFunc::Start(bool auto_sr,bool auto_sw,int dbg_delay_us) {
    if (consoleThread.joinable()) return;
    stopThreadRequested = false;
    exitProcessRequested = false;
    autoSyncReadDbg = auto_sr;
    autoSyncWriteDbg = auto_sw;
    oneShotSyncReadDbg = false;
    oneShotSyncWriteDbg = false;
    dbgDelayUsDbg = dbg_delay_us;

    // GPIOのモード設定 (Initialize自体はRobotControlで行う前提)
    if (mid::GpioManager::Instance().IsInitialized()) {
        auto& gpio = mid::GpioManager::Instance().Driver();
        std::lock_guard<std::mutex> lock(mid::GpioManager::Instance().Mutex());
        gpio.SetMode(GPIO_PIN_20, MmioGpio::PinMode::Output);
        gpio.SetMode(GPIO_PIN_21, MmioGpio::PinMode::Output);
        
        gpio.Write(GPIO_PIN_20, MmioGpio::PinLevel::Low);
        gpio.Write(GPIO_PIN_21, MmioGpio::PinLevel::Low);
    } else {
        std::cerr << " [Warning] GpioManager is not initialized. Debug GPIO disabled.\n";
    }

    consoleThread = std::thread(&DebugFunc::consoleLoop, this);
}

void DebugFunc::Stop() {
    stopThreadRequested = true;
    if (consoleThread.joinable()) {
        consoleThread.detach();
    }
}

// --- 状態更新 (RobotControl -> DebugFunc) ---
void DebugFunc::UpdateStatus(const RobotCurrentState& state, int executor_state, bool is_in_motion,
                        bool& auto_sr, bool& auto_sw, int& dbg_delay_us, CmdTransmitType& cmd_type) {
    std::lock_guard<std::mutex> lock(statusMutex);
    currentStatus = state;
    currentExecutorState = executor_state;
    currentIsInMotion = is_in_motion;

    //デバッグ用変数を書き換える
    auto_sr = autoSyncReadDbg;
    auto_sw = autoSyncWriteDbg;
    dbg_delay_us = dbgDelayUsDbg;
    cmd_type = cmdTypeDbg;
    //ワンショットフラグありなら次の周期でfalseにする
    if(oneShotSyncReadDbg){
        oneShotSyncWriteDbg = false;
        auto_sr = false;
    };
    if(oneShotSyncWriteDbg){
        oneShotSyncWriteDbg = false;
        auto_sw = false;
    };
}

// --- 終了要求確認 ---
bool DebugFunc::IsExitRequested() const {
    return exitProcessRequested.load();
}

void DebugFunc::MarkTime(int point_index) {
    // 記録中でなければ即リターン
    if (!isRecording.load(std::memory_order_relaxed)) return;

    // インデックス範囲チェック
    if (point_index < 0 || point_index >= static_cast<int>(NUM_POINTS)) return;

    size_t current_loop = recordCount.load(std::memory_order_relaxed);
    
    // バッファオーバーチェック (ワンショットなのでMAXに達していたら書き込まない)
    if (current_loop >= MAX_LOG_LOOPS) return;

    // 現在時刻取得
    auto now = std::chrono::steady_clock::now();

    // 最初の行(current_loop == 0)の 先頭(point_index == 0) が来たタイミングで
    // 基準時刻(Origin)を設定する。
    if (current_loop == 0 && point_index == 0) {
        startTimeOrigin = now;
        timeBuffer[0][0] = 0; // 基準なので0
        return;
    }

    // Originが設定されていない（=まだ最初のmark_time(0)が来ていない）場合は無視する
    // 判断基準: record_count_が0なのに buffer[0][0] が INVALID のままなら未設定
    if (timeBuffer[0][0] == TIME_INVALID) {
        return;
    }

    // 基準時刻からの経過時間を記録
    auto diff_us = std::chrono::duration_cast<std::chrono::microseconds>(now - startTimeOrigin).count();
    
    timeBuffer[current_loop][point_index] = static_cast<uint64_t>(diff_us);
}

void DebugFunc::NextLoop() {
    if (!isRecording.load(std::memory_order_relaxed)) return;

    size_t current = recordCount.load(std::memory_order_relaxed);
    
    // MAXに達しているなら何もしない（停止済み扱い）
    if (current >= MAX_LOG_LOOPS) return;

    // カウントアップ
    size_t next = current + 1;
    recordCount.store(next, std::memory_order_relaxed);

    // 規定数に達したら自動停止
    if (next >= MAX_LOG_LOOPS) {
        isRecording.store(false, std::memory_order_relaxed);
        std::cout << "[Debug] Log buffer full. Stopped automatically.\n> " << std::flush;
    }
}

void DebugFunc::DlogSetTimestamp(uint64_t timestamp_us) {
    stagingData.TimestampUs = timestamp_us;
}

void DebugFunc::DlogSetCommandAngle(int joint_idx, double val) {
    if(joint_idx >= 0 && joint_idx < JOINT_NUM_RC) stagingData.CmdAngles[joint_idx] = val;
}

void DebugFunc::DlogSetCurrentAngle(int joint_idx, double val) {
    if(joint_idx >= 0 && joint_idx < JOINT_NUM_RC) stagingData.CurrAngles[joint_idx] = val;
}

void DebugFunc::DlogSetCommandVelocity(int joint_idx, double val) {
    if(joint_idx >= 0 && joint_idx < JOINT_NUM_RC) stagingData.CmdVels[joint_idx] = val;
}

void DebugFunc::DlogSetCurrentVelocity(int joint_idx, double val) {
    if(joint_idx >= 0 && joint_idx < JOINT_NUM_RC) stagingData.CurrVels[joint_idx] = val;
}

void DebugFunc::DlogSetCurrentCurrent(int joint_idx, double val) {
    if(joint_idx >= 0 && joint_idx < JOINT_NUM_RC) stagingData.CurrCurrents[joint_idx] = val;
}

void DebugFunc::DlogSetCurrentTcp(const TcpPose& tcp) {
    stagingData.CurrentTcp = tcp;
}

void DebugFunc::DlogSetCommandTcp(const TcpPose& tcp) {
    stagingData.CmdTcp = tcp;
}

void DebugFunc::DlogSetPoseFlags(const PoseFlags& cmd_flags, const PoseFlags& current_flags) {
    stagingData.CmdPoseFlags = cmd_flags;
    stagingData.CurrentPoseFlags = current_flags;
}

void DebugFunc::DlogSetExecutorState(int state) {
    stagingData.ExecutorState = state;
}

void DebugFunc::DlogSetMotionStatus(const MotionStatus& status) {
    stagingData.PrimaryPhase = static_cast<int>(status.primary_phase);
    stagingData.IsBlending = status.is_blending;
    stagingData.CurrentSegmentIndex = status.current_segment_index;
    stagingData.SecondaryPhase = static_cast<int>(status.secondary_phase);
}

void DebugFunc::DlogSetActuatorStatus(const ActuatorStatus& act) {
    stagingData.Actuator = act;
}

void DebugFunc::DlogPushData() {
    if (!isDlogRecording.load(std::memory_order_relaxed)) return;

    size_t current = dlogCount.load(std::memory_order_relaxed);
    if (current >= MAX_DLOG_LOOPS) return;

    // 初回記録時に基準時刻を設定
    if (current == 0) {
        // 渡されたタイムスタンプを基準とする
        dlogStartTimeUs = stagingData.TimestampUs;
    }

    // バッファへコピー
    DataLogRecord& dest = dataLogBuffer[current];
    dest = stagingData; // 丸ごとコピー

    // タイムスタンプを相対化 (保存データのTimestampUsを書き換える)
    if (dest.TimestampUs >= dlogStartTimeUs) {
        dest.TimestampUs -= dlogStartTimeUs;
    } else {
        dest.TimestampUs = 0;
    }

    // カウントアップ
    size_t next = current + 1;
    dlogCount.store(next, std::memory_order_relaxed);

    if (next >= MAX_DLOG_LOOPS) {
        isDlogRecording.store(false, std::memory_order_relaxed);
        std::cout << "[Debug] Data Log buffer full. Stopped.\n> " << std::flush;
    }
}

void DebugFunc::SetGpio20(bool is_high) { setGpioValue(GPIO_PIN_20, is_high); }

void DebugFunc::SetGpio21(bool is_high) { setGpioValue(GPIO_PIN_21, is_high); }

void DebugFunc::consoleLoop() {
    std::string line;
    std::cout << "\n[Debug] Console Started. Type 'help' or 'a-help' for commands.\n> " << std::flush;

    // ヘルパー用の変数
    std::string cmd;
    std::vector<std::string> args;

    DebugCmdIf cmdIf;

    cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
    cmdIf.SetLogStopCallback([this](){ this->cmdDlogStop(); });
    cmdIf.SetLogDumpCallback([this](){ this->cmdDlogDump(); });
    
    while (!stopThreadRequested) {
        if (!std::getline(std::cin, line)) break;
        if (line.empty()) { std::cout << "> " << std::flush; continue; }

        // ヘルパーで解析
        parseCommandLine(line, cmd, args);

        if (cmd.empty()) { std::cout << "> " << std::flush; continue; }

        // --- コマンド分岐 ---

        // 引数なし系 (厳密一致または前方一致で判定)
        if (cmd == "help") { printHelp(); }
        else if (cmd == "a-help") { printHelpActuator(); }
        else if (cmd == "ver" || cmd == "version") { printVersion(); }
        else if (cmd == "stat" || cmd == "status") { printStatus(); }
        else if (cmd == "astat") { printActuatorStatus(); }
        else if (cmd == "autosron") { autoSyncReadDbg = true;}
        else if (cmd == "autosroff") { autoSyncReadDbg = false;}
        else if (cmd == "autoswon") { autoSyncWriteDbg = true;}
        else if (cmd == "autoswoff") { autoSyncWriteDbg = false;}
        else if (cmd == "sroneshot") { autoSyncReadDbg = true; oneShotSyncReadDbg = true;}
        else if (cmd == "swoneshot") { autoSyncWriteDbg = true; oneShotSyncWriteDbg = true;}
        else if (cmd == "cmdnorm") { 
            cmdTypeDbg = CmdTransmitType::NORMAL; 
            std::cout << " [Debug] Command Transmit Type: NORMAL\n"; 
        }
        else if (cmd == "cmdsimp") { 
            cmdTypeDbg = CmdTransmitType::SIMPLE; 
            std::cout << " [Debug] Command Transmit Type: SIMPLE\n"; 
        }
        // Time Log (引数あり: log st/ed/dp)
        else if (cmd == "log") {
            if (args.empty()) { std::cout << " Usage: log st/ed/dp\n"; }
            else if (args[0] == "st") { cmdLogStart(); }
            else if (args[0] == "ed") { cmdLogStop(); }
            else if (args[0] == "dp") { cmdLogDump(); }
            else { std::cout << " Unknown log cmd: " << args[0] << "\n"; }
        }
        // Data Log
        else if (cmd == "dlog") {
            if (args.empty()) { std::cout << " Usage: dlog st/ed/dp\n"; }
            else if (args[0] == "st") { cmdDlogStart(); }
            else if (args[0] == "ed") { cmdDlogStop(); }
            else if (args[0] == "dp") { cmdDlogDump(); }
            else { std::cout << " Unknown dlog cmd: " << args[0] << "\n"; }
        }
        // Dlog Extra Mode
        else if (cmd == "dlogex") {
            if (args.size() >= 1) {
                if (args[0] == "on" || args[0] == "1") {
                    isDlogExtra.store(true);
                    std::cout << "[Debug] Dlog Extra Mode ON.\n";
                } else if (args[0] == "off" || args[0] == "0") {
                    isDlogExtra.store(false);
                    std::cout << "[Debug] Dlog Extra Mode OFF.\n";
                } else {
                    std::cout << " Usage: dlogex on/off\n";
                }
            } else {
                std::cout << " Current dlogex: " << (isDlogExtra.load() ? "ON" : "OFF") << "\n";
            }
        }
        else if (cmd == "p-dump") { cmdParamDump(); }

        // コマンドクラス系
        else if (cmd == "sv") {
            cmdIf.ExecuteServoOnOff();
            // std::cinを使った対話入力後はバッファクリアが必要
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "mvj") {
            cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
            cmdIf.ExecuteJointMove();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "mvt") {
            cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
            cmdIf.ExecuteTcpMove(false);
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "mvl") {
            cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
            cmdIf.ExecuteTcpMove(true);
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "jogi") {
            cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
            cmdIf.ExecuteJogInching();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "cp_add") {
            cmdIf.ExecuteCpAddWaypoint();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "cp_exec") {
            cmdIf.SetLogStartCallback([this](){ this->cmdDlogStart(); });
            cmdIf.ExecuteCpExecute();
            // ExecuteCpExecute内でaskAndStartLogが呼ばれ改行処理済みのためignore不要
        }
        else if (cmd == "cp_clr") {
            cmdIf.ExecuteCpClearWaypoint();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "rst" || cmd == "err_rst") {
            cmdIf.ExecuteErrorReset();
        }
        else if (cmd == "brk" || cmd == "brake") {
            cmdIf.ExecuteBrakeControl();
        }
        else if (cmd == "reg") {
            cmdIf.ExecuteRegisterAccess();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "sreg") {
            cmdIf.ExecuteSyncRegisterAccess();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "res" || cmd == "result") {
            cmdIf.ShowCommandResults();
        }
        else if (cmd == "a-fwv") {
            cmdIf.ExecuteReadFirmwareVersion();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "a-save") {
            cmdIf.ExecuteFlashSave();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "a-zero") {
            cmdIf.ExecuteSetZeroPosition();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "a-gainr") {
            cmdIf.ExecuteReadGains();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "a-gainw") {
            cmdIf.ExecuteGainTuning();
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        }
        else if (cmd == "a-dump") {
            cmdIf.ExecuteDumpRegisters();
        }
        else if (cmd == "a-prof") {
            cmdIf.ExecuteProfileControl();
        }
        else if (cmd == "a-dbg") {
            cmdIf.ExecuteDebugCommandDispatcher();
        }
        else if (cmd == "ik_dump") {
            cmdIkDump();
        }
        // --- 引数付きコマンド (argsを使って処理) ---
        else if (cmd == "seq") {
            // seq <filename> [loop] [force]
            if (args.size() >= 1) {
                std::string filename = args[0];
                bool loop = false;
                bool force = false;
                
                // 2番目以降の引数をチェック
                for (size_t i = 1; i < args.size(); ++i) {
                    if (args[i] == "loop") loop = true;
                    if (args[i] == "force") force = true;
                }
                cmdIf.CmdSeq(filename, loop, force);
            } else {
                std::cout << " Usage: seq <filename> [loop] [force]\n";
            }
        }
        else if (cmd == "abort") {
            cmdIf.CmdAbort();
        }
        else if (cmd == "set_vel") {
            if (args.size() >= 1) {
                try {
                    double val = std::stod(args[0]);
                    cmdIf.SetVelocity(val);
                } catch (...) { std::cout << " Invalid value.\n"; }
            } else {
                std::cout << " Usage: set_vel <%>\n";
            }
        }
        else if (cmd == "set_spd") {
            if (args.size() >= 1) {
                try {
                    double val = std::stod(args[0]);
                    cmdIf.SetSpeed(val);
                } catch (...) { std::cout << " Invalid value.\n"; }
            } else {
                std::cout << " Usage: set_spd <mm/s>\n";
            }
        }
        else if (cmd == "set_acc") {
            if (args.size() >= 1) {
                try {
                    double val = std::stod(args[0]);
                    cmdIf.SetAccTime(val);
                } catch (...) { std::cout << " Invalid value.\n"; }
            } else {
                std::cout << " Usage: set_acc <s>\n";
            }
        }
        else if (cmd == "set_tacc") {
            if (args.size() >= 1) {
                try {
                    double val = std::stod(args[0]);
                    cmdIf.SetTcpAccTime(val);
                } catch (...) { std::cout << " Invalid value.\n"; }
            } else {
                std::cout << " Usage: set_tacc <s>\n";
            }
        }
        else if (cmd == "set_cpr") {
            if (args.size() >= 1) {
                try {
                    double val = std::stod(args[0]);
                    cmdIf.SetCpRange(val);
                } catch (...) { std::cout << " Invalid value.\n"; }
            } else {
                std::cout << " Usage: set_cpr <mm>\n";
            }
        }
        else if (cmd == "set_dbgdelay") {
            if (args.size() >= 1) {
                try {
                    int val = std::stoi(args[0]);
                    dbgDelayUsDbg = val;
                } catch (...) { 
                    std::cout << " Invalid integer value.\n"; 
                }
            } else {
                std::cout << " Usage: set_dbgdelay <int>\n";
            }
        }
        else if (cmd == "gpio") {
            if (args.size() >= 2) {
                try {
                    int pin = std::stoi(args[0]);
                    int val = std::stoi(args[1]);
                    setGpioValue(pin, val > 0);
                } catch (...) { 
                    std::cout << " Invalid value. Use integers.\n"; 
                }
            } else {
                std::cout << " Usage: gpio <pin(20|21)> <val(0|1)>\n";
            }
        }
        // Exit
        else if (cmd == "quit" || cmd == "exit") {
            std::cout << "[Debug] Quit received.\n";
            exitProcessRequested.store(true);
            break;
        } 
        else {
            std::cout << "[Debug] Unknown: " << cmd << "\n";
        }

        std::cout << "> " << std::flush;
    }
}

void DebugFunc::cmdLogStart() {
    // 記録中であっても強制リセットして再開
    
    // 1. バッファをクリア (INVALID埋め)
    //    これにより mark_time 側で「Origin未設定」と判断できるようになる
    for(auto& rec : timeBuffer) {
        rec.fill(TIME_INVALID);
    }
    
    // 2. カウントリセット
    recordCount.store(0);
    
    // 3. フラグON
    isRecording.store(true);
    
    std::cout << "[Debug] Log STARTED (Reset). Waiting for next loop...\n";
}

void DebugFunc::cmdLogStop() {
    if (!isRecording.load()) {
        std::cout << "[Debug] Logging is NOT running.\n";
        return;
    }
    isRecording.store(false);
    std::cout << "[Debug] Logging STOPPED. Recorded: " << recordCount << " loops.\n";
}

void DebugFunc::cmdLogDump() {
    // 記録中はダンプ不可
    if (isRecording.load()) {
        std::cout << "[Debug] Cannot dump while recording. Stop logging first.\n";
        return;
    }
    
    size_t count = recordCount.load();
    if (count == 0) {
        std::cout << "[Debug] No data to dump.\n";
        return;
    }

    // --- 保存先と権限の決定 (sudo対策) ---
    std::string log_dir_str = "log";
    uid_t target_uid = getuid(); // デフォルトは現在の実行ユーザー
    gid_t target_gid = getgid();

    const char* sudo_user = std::getenv("SUDO_USER");
    if (sudo_user) {
        // sudo実行時はSUDO_USERのホームディレクトリを取得
        struct passwd* pw = getpwnam(sudo_user);
        if (pw) {
            log_dir_str = std::string(pw->pw_dir) + "/log";
            target_uid = pw->pw_uid;
            target_gid = pw->pw_gid;
        }
    } else {
        // 通常実行時はHOME環境変数
        const char* home_env = std::getenv("HOME");
        if (home_env) {
            log_dir_str = std::string(home_env) + "/log";
        }
    }

    namespace fs = std::filesystem;
    fs::path log_dir = log_dir_str;
    
    try {
        if (!fs::exists(log_dir)) {
            fs::create_directories(log_dir);
            // 作成したディレクトリの所有権を元のユーザーに変更
            if (chown(log_dir.c_str(), target_uid, target_gid) != 0) {
                // エラー処理（必要なら）
            }
        }

        auto now_sys = std::chrono::system_clock::now();
        std::time_t t = std::chrono::system_clock::to_time_t(now_sys);
        std::tm tm = *std::localtime(&t);
        
        std::ostringstream filename;
        filename << "time_profile_" 
                 << std::put_time(&tm, "%Y%m%d_%H%M%S") 
                 << ".csv";
        
        fs::path file_path = log_dir / filename.str();
        std::ofstream ofs(file_path);
        
        if (!ofs) {
            std::cout << "[Debug] Error: Could not open file " << file_path << "\n";
            return;
        }

        // ヘッダ出力
        ofs << "RelativeTime_us"; 
        for (size_t i = 1; i < NUM_POINTS; ++i) {
            ofs << ",Diff" << i << "_us"; 
        }
        ofs << "\n";

        // データ出力
        for (size_t i = 0; i < count; ++i) {
            const auto& rec = timeBuffer[i];
            uint64_t loop_start_time = rec[0];
            
            // ループ開始時刻が記録されていない行はスキップ (空行)
            if (loop_start_time == TIME_INVALID) {
                ofs << "\n";
                continue;
            }

            // 1列目: セッション開始からの経過時間
            ofs << loop_start_time;

            // 2列目以降: その行の開始時刻からの差分
            for (size_t j = 1; j < NUM_POINTS; ++j) {
                ofs << ",";
                uint64_t point_time = rec[j];
                
                if (point_time != TIME_INVALID && point_time >= loop_start_time) {
                    ofs << (point_time - loop_start_time);
                } else {
                    // 空白 (未記録)
                }
            }
            ofs << "\n";
        }
        ofs.close();

        // ファイルの所有権を元のユーザーに変更
        if (chown(file_path.c_str(), target_uid, target_gid) == 0) {
            // 所有権変更成功
        }
        
        std::cout << "[Debug] Dumped " << count << " records to: " << file_path << "\n";

    } catch (const std::exception& e) {
        std::cout << "[Debug] File Error: " << e.what() << "\n";
    }
}

void DebugFunc::cmdDlogStart() {
    isDlogRecording.store(false);
    dlogCount.store(0);
    // バッファクリアは必須ではないが、一応
    // std::fill(dataLogBuffer.begin(), dataLogBuffer.end(), DataLogRecord{});
    
    isDlogRecording.store(true);
    std::cout << "[Debug] Data Log STARTED (Max " << MAX_DLOG_LOOPS << ").\n";
}

void DebugFunc::cmdDlogStop() {
    if(!isDlogRecording.load()) { std::cout << "[Debug] Not running.\n"; return; }
    isDlogRecording.store(false);
    std::cout << "[Debug] Data Log STOPPED. " << dlogCount << " records.\n";
}

void DebugFunc::cmdDlogDump() {
    if (isDlogRecording.load()) { std::cout << "[Debug] Stop first.\n"; return; }
    size_t count = dlogCount.load();
    if (count == 0) { std::cout << "[Debug] No data.\n"; return; }

    // --- 保存先と権限の決定 (sudo対策) ---
    std::string log_dir_str = "log";
    uid_t target_uid = getuid();
    gid_t target_gid = getgid();

    const char* sudo_user = std::getenv("SUDO_USER");
    if (sudo_user) {
        struct passwd* pw = getpwnam(sudo_user);
        if (pw) {
            log_dir_str = std::string(pw->pw_dir) + "/log";
            target_uid = pw->pw_uid;
            target_gid = pw->pw_gid;
        }
    } else {
        const char* home_env = std::getenv("HOME");
        if (home_env) {
            log_dir_str = std::string(home_env) + "/log";
        }
    }

    namespace fs = std::filesystem;
    fs::path log_dir = log_dir_str;

    try {
        if (!fs::exists(log_dir)) {
            fs::create_directories(log_dir);
            chown(log_dir.c_str(), target_uid, target_gid);
        }

        auto now_sys = std::chrono::system_clock::now();
        std::time_t t = std::chrono::system_clock::to_time_t(now_sys);
        std::tm tm = *std::localtime(&t);
        std::ostringstream filename;
        filename << "dlog_" << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".csv";
        fs::path file_path = log_dir / filename.str();
        
        std::ofstream ofs(file_path);
        if (!ofs) { std::cout << "[Debug] Open failed.\n"; return; }

        constexpr double RAD2DEG = 180.0 / 3.14159265358979323846;

        // ヘッダ出力 (単位を明記)
        ofs << "RelTime_us";
        for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CmdAng_J" << (i+1) << "[deg]";
        for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CurAng_J" << (i+1) << "[deg]";
        for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CmdVel_J" << (i+1) << "[deg/s]";
        for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CurVel_J" << (i+1) << "[deg/s]";
        for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CurAmp_J" << (i+1) << "[A]";
        ofs << ",CmdTcp_X[mm],CmdTcp_Y[mm],CmdTcp_Z[mm],CmdTcp_Rx[deg],CmdTcp_Ry[deg],CmdTcp_Rz[deg]";
        ofs << ",CurTcp_X[mm],CurTcp_Y[mm],CurTcp_Z[mm],CurTcp_Rx[deg],CurTcp_Ry[deg],CurTcp_Rz[deg]";
        ofs << ",ExecState,PriPhase,IsBlend,SegIdx,SecPhase";

        // ExtraモードがONなら追加のヘッダを出力
        bool extra_mode = isDlogExtra.load();
        if (extra_mode) {
            ofs << ",Cmd_S,Cmd_E,Cmd_W,Cur_S,Cur_E,Cur_W";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",Cmd_MT" << (i+1);
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",Cur_MT" << (i+1);
            // bit0:IsMoving, bit1:InPos, bit2:ServoOn, bit3:FollowErr, bit4-5:Profile, bit6:PosCorr, bit7:Brake
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",ActFlags_J" << (i+1);
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",InVolt_J" << (i+1) << "[V]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",Temp_J" << (i+1) << "[C]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",CpuTemp_J" << (i+1) << "[C]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",TrajAng_J" << (i+1) << "[deg]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",TrajVel_J" << (i+1) << "[deg/s]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",AxisErr_J" << (i+1);
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",Pwm_J" << (i+1) << "[%]";
            for(int i=0; i<JOINT_NUM_RC; ++i) ofs << ",TrqDet_J" << (i+1);
        }
        ofs << "\n";

        // データ出力
        for (size_t i = 0; i < count; ++i) {
            const auto& rec = dataLogBuffer[i];
            ofs << rec.TimestampUs;
            
            // 角度: rad -> deg
            for(auto v : rec.CmdAngles)  ofs << "," << (v * RAD2DEG);
            for(auto v : rec.CurrAngles) ofs << "," << (v * RAD2DEG);
            
            // 速度: rad/s -> deg/s
            for(auto v : rec.CmdVels)    ofs << "," << (v * RAD2DEG);
            for(auto v : rec.CurrVels)   ofs << "," << (v * RAD2DEG);
            
            // 電流: そのまま (A)
            for(auto v : rec.CurrCurrents) ofs << "," << v;

            // TCP
            auto& conv = kinematics::Converter::Instance();
            // 目標TCPの出力 (Internal -> GUI 変換)
            auto cmd_gui_pose = conv.InternalToGui(rec.CmdTcp);
            ofs << "," << cmd_gui_pose[0] << "," << cmd_gui_pose[1] << "," << cmd_gui_pose[2] 
                << "," << cmd_gui_pose[3] << "," << cmd_gui_pose[4] << "," << cmd_gui_pose[5];

            // 既存の現在TCPの出力
            auto gui_pose = conv.InternalToGui(rec.CurrentTcp);
            ofs << "," << gui_pose[0] << "," << gui_pose[1] << "," << gui_pose[2] 
                << "," << gui_pose[3] << "," << gui_pose[4] << "," << gui_pose[5];
            
            ofs << "," << rec.ExecutorState 
                << "," << rec.PrimaryPhase
                << "," << (rec.IsBlending ? 1 : 0)
                << "," << rec.CurrentSegmentIndex
                << "," << rec.SecondaryPhase;
            
            // ExtraモードがONなら追加のデータを出力
            if (extra_mode) {
                const auto& act = rec.Actuator;
                ofs << "," << (int)rec.CmdPoseFlags.shoulder 
                    << "," << (int)rec.CmdPoseFlags.elbow 
                    << "," << (int)rec.CmdPoseFlags.wrist;
                ofs << "," << (int)rec.CurrentPoseFlags.shoulder 
                    << "," << (int)rec.CurrentPoseFlags.elbow 
                    << "," << (int)rec.CurrentPoseFlags.wrist;
                
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << (int)rec.CmdPoseFlags.multi_turn[j];
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << (int)rec.CurrentPoseFlags.multi_turn[j];
                // 軸ごとにboolを8bit整数にパッキングして出力
                // bit0: IsMoving, bit1: InPosition, bit2: ServoOn
                for(int j = 0; j < JOINT_NUM_RC; ++j) {
                    uint8_t flag = 0;
                    if (act.IsMoving[j])      flag |= (1 << 0);
                    if (act.InPosition[j])    flag |= (1 << 1);
                    if (act.ServoOnStates[j]) flag |= (1 << 2);
                    if (act.FollowingErrors[j])     flag |= (1 << 3);
                    // bit 4-5: Velocity Profile (2bit)
                    flag |= (uint8_t)((act.VelocityProfiles[j] & 0x03) << 4);
                    if (act.PositionCorrectings[j]) flag |= (1 << 6);
                    if (act.BrakeReleasedStates[j]) flag |= (1 << 7);

                    ofs << "," << (int)flag;
                }

                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.InputVoltages[j];
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.Temperatures[j];
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.CpuTemperatures[j];
                
                // 内部軌道は rad -> deg 変換
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << (act.TrajectoryAngles[j] * RAD2DEG);
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << (act.TrajectoryVels[j] * RAD2DEG);
                
                // エラーとその他は10進数
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.AxisErrors[j];
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.PwmDuties[j];
                for(int j=0; j<JOINT_NUM_RC; ++j) ofs << "," << act.TorqueDetections[j];
            }
            ofs << "\n";
        }
        ofs.close();
        
        // 所有権変更
        chown(file_path.c_str(), target_uid, target_gid);

        std::cout << "[Debug] Dumped to " << file_path << "\n";
    } catch (const std::exception& e) {
        std::cout << "[Debug] Error: " << e.what() << "\n";
    }
}

void DebugFunc::cmdParamDump() {
    // ParameterManagerから現在のキャッシュ値を取得
    const auto& rp = ParameterManager::Instance().GetRobotParams();
    const auto& sp = ParameterManager::Instance().GetSystemParams();

    std::cout << "\n--- Parameter Dump (CSV format) ---\n";
    std::cout << "ParameterName,Val0,Val1,Val2,Val3,Val4,Val5\n";

    // スカラー値出力用ラムダ
    auto p_scalar = [](const std::string& name, auto val) {
        std::cout << name << "," << val << "\n";
    };

    // 配列(要素数6)出力用ラムダ
    auto p_array6 = [](const std::string& name, const auto& arr) {
        std::cout << name;
        for(int i=0; i<6; ++i) std::cout << "," << arr[i];
        std::cout << "\n";
    };

    // RobotParams (Scalars)
    p_scalar("JspOvrr", rp.jsp_ovrr);
    p_scalar("JJerkt", rp.j_jerkt);
    p_scalar("JAcct", rp.j_acct);
    p_scalar("JSpRatio", rp.j_sp_ratio);
    p_scalar("TcpJerkt", rp.tcp_jerkt);
    p_scalar("TcpAcct", rp.tcp_acct);
    p_scalar("TcpSp", rp.tcp_sp);
    p_scalar("TcpOriSp", rp.tcp_ori_sp);
    p_scalar("ReachThLv", rp.reach_th_lv);
    p_scalar("AglTh", rp.agl_th);
    p_scalar("TcpPoseTh", rp.tcp_pose_th);
    p_scalar("ColDet", rp.col_det);
    p_scalar("ColLevel", rp.col_level);
    p_scalar("ColVelLmt", rp.col_vel_lmt);
    p_scalar("JDect", rp.j_dect);
    p_scalar("JDob", rp.j_dob);
    p_scalar("DobLevel", rp.dob_level);
    p_scalar("TcpSpLmt", rp.tcp_sp_lmt);
    p_scalar("CpRngTh", rp.cp_rng_th);

    // RobotParams (Arrays)
    std::cout << "ColTime," << rp.col_time[0] << "," << rp.col_time[1] << "\n"; // 要素数2
    p_array6("RngMinUser", rp.rng_min_user);
    p_array6("RngMaxUser", rp.rng_max_user);
    p_array6("SpMax", rp.sp_max);
    p_array6("CurLm", rp.cur_lm);
    p_array6("TrqCurFac", rp.trq_cur_fac);
    p_array6("GerRat", rp.ger_rat);
    p_array6("EncCnt1rev", rp.enc_cnt_1rev);
    p_array6("JInv", rp.j_inv);

    // SystemParams
    p_scalar("ServoCurLim", sp.servo_cur_lim);
    p_scalar("BrakeLimCnt", sp.brake_lim_cnt);
    p_scalar("BrakeJspdLim", sp.brake_jspd_lim);

    std::cout << "-----------------------------------\n";
}

void DebugFunc::printHelp() {
    std::cout << "--- Debug Commands ---\n"
              << "  help         : Show this help\n"
              << "  helpa        : Show Actuator/Register commands\n"
              << "  ver, version : Show software version\n"
              << "  stat, status : Show robot status\n"
              << "  astat        : Show actuator detailed status\n"
              << "  log st/ed/dp : Time profiling (Start/End/Dump)\n"
              << "  dlog st/ed/dp: Data logging (Start/End/Dump)\n"
              << "  dlogex on/off: Toggle extra columns for Data logging\n"
              << "  p-dump       : Dump all cached parameters as CSV format\n"
              << "  sv           : Servo ON/OFF (Interactive)\n"
              << "  brk, brake   : Manual Brake Control (Interactive)\n"
              << "  mvj          : Joint Move PTP (Interactive)\n"
              << "  mvt          : TCP Move PTP (Interactive)\n"
              << "  mvl          : TCP Move LIN (Interactive)\n"
              << "  jogi         : JOG Inching Move (Interactive)\n"
              << "  cp_add       : Add Waypoint for CP Motion\n"
              << "  cp_exec      : Execute queued CP Motion\n" 
              << "  cp_clr       : Clear CP Waypoints (0:All, 1:Last)\n"
              << "  ik_dump      : Dump Inverse Kinematics debug log\n"
              << "  rst          : Error Reset Command\n"
              << "  res, result  : Show & Pop Command Results\n"
              << "  seq <file> [loop] [force] : Run sequence from file (force: ignore errors)\n"
              << "  abort             : Abort sequence\n"
              << "  set_vel <val>     : Set velocity (%)\n"
              << "  set_spd <val>     : Set speed (mm/s)\n"
              << "  set_acc <val>     : Set acc time (s)\n"
              << "  set_tacc <val>     : Set tcp acc time (s)\n"
              << "  set_cpr <val>     : Set CP Range (mm)\n"
              << "  set_dbgdelay <val>     : Set Debug Delay Time (us)\n"
              << "  autosron/autosroff/sroneshot     : Set On/Off Auto SyncRead\n"
              << "  autoswon/autoswoff/swoneshot     : Set On/Off Auto SyncWrite\n"
              << "  cmdnorm/cmdsimp : Switch Command Transmit Type (NORMAL/SIMPLE)\n"
              << "  gpio <pin> <val>       : Set GPIO 20 or 21 (val: 0 or 1)\n"
              << "  quit, exit   : Shutdown process\n"
              << "----------------------\n";
}

void DebugFunc::printHelpActuator() {
    std::cout << "--- Actuator / Register Commands ---\n"
              << "  reg          : Register Read/Write (Single)\n" 
              << "  sreg         : Sync Register Read/Write\n"
              << "  a-fwv        : Read Actuator Firmware Version\n"
              << "  a-save       : Execute Flash Save\n"              
              << "  a-zero       : Set Zero Position (Homing Offset)\n"  
              << "  a-gainr      : Read Current Gains\n"                 
              << "  a-gainw      : Interactive Gain Tuning (Loop)\n"
              << "  a-dump       : Dump ALL Registers & Export to CSV\n"
              << "  a-prof       : Profile Control Move\n"
              << "  a-dbg        : Input Debug Command\n"
              << "----------------------\n";
}

void DebugFunc::printVersion() {
    std::cout << "MicroArmController - RobotControl Process\n"
              << "Version: " << SOFTWARE_REV << " (Build " << SOFTWARE_BUILD_VER << ")\n"
              << "Date: " << __DATE__ << " " << __TIME__ << "\n";
}

void DebugFunc::printStatus() {
    RobotCurrentState state;
    int exec_state;
    bool in_motion;
    {
        std::lock_guard<std::mutex> lock(statusMutex);
        state = currentStatus;
        exec_state = currentExecutorState;
        in_motion = currentIsInMotion;
    }

    // State String
    std::string stateStr;
    switch (exec_state) {
        case 0: stateStr = "SERVO_OFF";    break;
        case 1: stateStr = "WAIT_SERVO_ON";    break;
        case 2: stateStr = "IDLE";         break;
        case 3: stateStr = "MOVING_PTP";   break;
        case 4: stateStr = "MOVING_LIN";   break;
        case 5: stateStr = "MOVING_CP";   break;
        case 6: stateStr = "WAIT_ARRIVAL"; break;
        case 7: stateStr = "WAIT_HIGH_PRECISION"; break;
        case 8: stateStr = "MANUAL_BRAKE_RELEASE"; break;
        case 9: stateStr = "STOPPING";     break;
        case 10: stateStr = "ERROR";        break;
        default: stateStr = "UNKNOWN (" + std::to_string(exec_state) + ")"; break;
    }

    auto& conv = kinematics::Converter::Instance();
    auto gui_pose = conv.InternalToGui(state.TcpPos);

    constexpr double RAD2DEG = 180.0 / M_PI;
    
    std::cout << "========================================\n";
    std::cout << "          MICRO ARM STATUS              \n";
    std::cout << "========================================\n";
    
    // --- System Status ---
    std::cout << "[System]\n";
    std::cout << "  Executor : " << std::left << std::setw(15) << stateStr 
              << " | Motion: " << (in_motion ? "MOVING" : "STOP") << "\n";
    
    std::cout << "  Servo    : " << (state.ServoOn ? "ON" : "OFF") 
              << "          | Mode  : " << (state.IsAutoMode ? "AUTO" : "MANUAL") << "\n";
    
    std::cout << "  Error    : " << (state.IsErrorActive ? "ACTIVE" : "NONE")
              << "          | Param : " << (state.IsParamError ? "NG" : "OK") << "\n";

    std::cout << "  Log(Time): " << (isRecording.load() ? "REC" : "---") 
              << " (" << recordCount << "/" << MAX_LOG_LOOPS << ")\n";
    std::cout << "  Log(Data): " << (isDlogRecording.load() ? "REC" : "---")
              << " (" << dlogCount << "/" << MAX_DLOG_LOOPS << ")\n";

    // --- TCP Pose ---
    std::cout << "----------------------------------------\n";
    std::cout << "[TCP Pose] (mm, deg)\n";
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  X: " << std::setw(7) << gui_pose[0] 
              << "  Y: " << std::setw(7) << gui_pose[1] 
              << "  Z: " << std::setw(7) << gui_pose[2] << "\n";
    std::cout << "  A: " << std::setw(7) << gui_pose[3] 
              << "  B: " << std::setw(7) << gui_pose[4] 
              << "  C: " << std::setw(7) << gui_pose[5] << "\n";

    std::cout << "----------------------------------------\n";
    std::cout << "[Posture Flags] (S, E, W | Multi-Turn)\n";
    const auto& cp = state.CurrentPoseFlags;

    auto s_str = [](uint8_t f) { return (f == 0) ? "Front" : (f == 1) ? "Back " : "Unspec"; };
    auto e_str = [](uint8_t f) { return (f == 0) ? "Up   " : (f == 1) ? "Down " : "Unspec"; };
    auto w_str = [](uint8_t f) { return (f == 0) ? "NonFlp" : (f == 1) ? "Flip  " : "Unspec"; };
    std::cout << "  Curr: " << s_str(cp.shoulder) << ", " << e_str(cp.elbow) << ", " << w_str(cp.wrist) << " | MT: ";
    for(int i=0; i<6; ++i) std::cout << (int)cp.multi_turn[i] << (i<5 ? "," : "");
    std::cout << "\n";

    // --- Joint Table ---
    std::cout << "-----------------------------------------------------------------------\n";
    std::cout << "[Joints]\n";
    std::cout << " J | Tgt[deg] | Cur[deg] | Tgt[d/s] | Cur[d/s] | Cur[A] | Err \n";
    std::cout << "---|----------|----------|----------|----------|--------|-----\n";

    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        double tgt_deg = state.NextAngles[i] * RAD2DEG;
        double cur_deg = state.Angles[i] * RAD2DEG;
        double tgt_vel = state.NextVels[i] * RAD2DEG;
        double cur_vel = state.Vels[i] * RAD2DEG;
        double amp     = state.Currents[i];
        int    err     = state.Actuator.AxisErrors[i];

        std::cout << " " << (i + 1) << " | "
                  << std::setw(8) << tgt_deg << " | "
                  << std::setw(8) << cur_deg << " | "
                  << std::setw(8) << tgt_vel << " | "
                  << std::setw(8) << cur_vel << " | "
                  << std::setw(6) << amp     << " | "
                  << "0x" << std::hex << std::setw(2) << std::setfill('0') << err << std::dec << std::setfill(' ');
        
        if (err != 0) std::cout << " <!";
        std::cout << "\n";
    }

    // ---------------------------------------------------------------------
    // CSVコピペ用フォーマット出力
    // ---------------------------------------------------------------------
    std::cout << "-----------------------------------------------------------------------\n";
    std::cout << "[CSV Format for Sequence (Copy & Paste)]\n";
    
    // TCP座標 (MVT / MVL 用)
    std::cout << " TCP   : ";
    for (int i = 0; i < 6; ++i) {
        std::cout << gui_pose[i] << (i < 5 ? ", " : "");
    }
    std::cout << "\n";

    // 関節角度 (MVJ 用)
    std::cout << " Joint : ";
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        std::cout << (state.Angles[i] * RAD2DEG) << (i < JOINT_NUM_RC - 1 ? ", " : "");
    }
    std::cout << "\n";
    // ---------------------------------------------------------------------

    std::cout << "========================================\n";
    std::cout << "> " << std::flush;
}

void DebugFunc::parseCommandLine(const std::string& line, std::string& out_cmd, std::vector<std::string>& out_args) {
    out_cmd.clear();
    out_args.clear();

    if (line.empty()) return;

    std::stringstream ss(line);
    
    // 最初のトークンをコマンド名として取得
    if (ss >> out_cmd) {
        std::string arg;
        // 残りを引数として取得
        while (ss >> arg) {
            out_args.push_back(arg);
        }
    }
}

void DebugFunc::setGpioValue(int pin, bool value) {
    if (!mid::GpioManager::Instance().IsInitialized()) {
        std::cout << " [Error] GpioManager is not initialized.\n";
        return;
    }

    if (pin != GPIO_PIN_20 && pin != GPIO_PIN_21) {
        std::cout << " [Error] Only GPIO " << GPIO_PIN_20 << " and " << GPIO_PIN_21 << " are supported.\n";
        return;
    }
    auto level = value ? MmioGpio::PinLevel::High : MmioGpio::PinLevel::Low;
    
    if (mid::GpioManager::Instance().Driver().Write(pin, level) != MmioGpio::Result::SUCCESS) {
        std::cout << " [Error] Failed to write GPIO value to pin " << pin << ".\n";
    } else {
        //std::cout << " [Debug] GPIO " << pin << " set to " << (value ? "ON" : "OFF") << ".\n";
    }
}

void DebugFunc::printActuatorStatus() {
    RobotCurrentState state;
    {
        std::lock_guard<std::mutex> lock(statusMutex);
        state = currentStatus;
    }

    const auto& act = state.Actuator;
    constexpr double RAD2DEG = 180.0 / M_PI;

    std::cout << "============================================================================================================\n";
    std::cout << "                                         ACTUATOR DETAILED STATUS\n";
    std::cout << "============================================================================================================\n";
    std::cout << " J | M I S P F V C B | Volt[V] | Tmp[C] | CTmp[C] | TrjAng[d] | TrjVel[d/s] | Error(Hex) | PWM[%] | Trq\n";
    std::cout << "---|-----------------|---------|--------|---------|-----------|-------------|------------|--------|----\n";

    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        std::cout << " " << (i + 1) << " | "
                  << (act.IsMoving[i] ? "1" : "0") << " "
                  << (act.InPosition[i] ? "1" : "0") << " "
                  << (act.ServoOnStates[i] ? "1" : "0") << " "
                  << (act.ProfileOngoings[i] ? "1" : "0") << " "
                  << (act.FollowingErrors[i] ? "1" : "0") << " "
                  << (int)act.VelocityProfiles[i] << " "
                  << (act.PositionCorrectings[i] ? "1" : "0") << " "
                  << (act.BrakeReleasedStates[i] ? "1" : "0") << " | "
                  << std::fixed << std::setprecision(1)
                  << std::setw(7) << act.InputVoltages[i] << " | "
                  << std::setw(6) << act.Temperatures[i] << " | "
                  << std::setw(7) << act.CpuTemperatures[i] << " | "
                  << std::setprecision(2)
                  << std::setw(9) << (act.TrajectoryAngles[i] * RAD2DEG) << " | "
                  << std::setw(11) << (act.TrajectoryVels[i] * RAD2DEG) << " | "
                  // 4バイトエラーコードなので8桁Hex表示
                  << "0x" << std::hex << std::setw(8) << std::setfill('0') << act.AxisErrors[i] << std::dec << std::setfill(' ') << " | "
                  << std::setprecision(1) << std::setw(6) << act.PwmDuties[i] << " | "
                  << std::setw(3) << act.TorqueDetections[i] << "\n";
    }
    std::cout << "------------------------------------------------------------------------------------------------------------\n";
    std::cout << " * Flags: M=Moving, I=InPos, S=Servo, P=Profile, F=FollErr, V=VelProf(0-3), C=PosCorr, B=BrakeRel\n";
    std::cout << "============================================================================================================\n";
    std::cout << "> " << std::flush;
}

void DebugFunc::cmdIkDump() {
    auto ik_data = kinematics::Kinematics::Instance().GetIkDebugData();
    auto& conv = kinematics::Converter::Instance();

    if (ik_data.empty()) {
        std::cout << "[IK Debug] No data recorded yet.\n";
        return;
    }

    std::cout << "\n====================================================================\n";
    std::cout << "                Inverse Kinematics (IK) Detailed Log                \n";
    std::cout << "====================================================================\n";

    auto s_str = [](uint8_t f) { return (f == 0) ? "Front" : (f == 1) ? "Back" : "Near"; };
    auto e_str = [](uint8_t f) { return (f == 0) ? "Up" : (f == 1) ? "Down" : "Near"; };
    auto w_str = [](uint8_t f) { return (f == 0) ? "NonFlip" : (f == 1) ? "Flip" : "Near"; };

    int valid_count = 0;

    for (size_t i = 0; i < ik_data.size(); ++i) {
        const auto& d = ik_data[i];
        
        // 空データスキップ
        if (d.target_flange_pose[0] == 0.0 && d.target_flange_pose[1] == 0.0 && d.target_flange_pose[2] == 0.0) continue;
        valid_count++;

        std::cout << "\n--- [ Record " << valid_count << " ] --------------------------------------------------\n";
        
        // 1. 総合結果
        if (d.success) {
            std::cout << " [Result] : SUCCESS\n";
        } else {
            std::cout << " [Result] : FAILED !!\n";
            std::cout << "   Reason : " << d.error_reason_msg;
            if (d.error_joint_id != -1) std::cout << " (Joint " << d.error_joint_id << ")";
            std::cout << "\n";
        }

        // 2. 入力条件
        auto gui_pose = conv.InternalToGui(d.target_flange_pose);
        std::cout << " [Input] Target Flange (mm,deg) : X:" << std::fixed << std::setprecision(2) << std::setw(6) << gui_pose[0] 
                  << " Y:" << std::setw(6) << gui_pose[1] << " Z:" << std::setw(6) << gui_pose[2] 
                  << " | A:" << std::setw(6) << gui_pose[3] << " B:" << std::setw(6) << gui_pose[4] << " C:" << std::setw(6) << gui_pose[5] << "\n";
                  
        std::cout << " [Input] Current Joint (deg)    : ";
        for(int j=0; j<6; ++j) std::cout << "J" << (j+1) << ":" << std::setw(6) << conv.RadToDeg(d.current_q[j]) << " ";
        std::cout << "\n";

        std::cout << " [Input] Posture Flags          : Shoulder=" << s_str(d.flags.shoulder) 
                  << ", Elbow=" << e_str(d.flags.elbow) << ", Wrist=" << w_str(d.flags.wrist) << "\n";
        
        std::cout << " [Input] Multi-Turn Flags       : ";
        for(int j=0; j<6; ++j) std::cout << "J" << (j+1) << ":" << (int)d.flags.multi_turn[j] << " ";
        std::cout << "\n";

        // 3. 各軸の計算過程と選択理由
        std::cout << " [Calc]  P-Point (m)            : X:" << std::setprecision(4) << d.p_pos[0] << " Y:" << d.p_pos[1] << " Z:" << d.p_pos[2] << "\n";
        std::cout << std::setprecision(2);

        // J1
        std::cout << " [Calc]  J1(Shoulder) : ";
        if (d.j1_singular) {
            std::cout << "Singular Zone! Kept current angle -> " << conv.RadToDeg(d.j1_result) << " deg\n";
        } else {
            std::cout << "Cands [Front:" << std::setw(7) << conv.RadToDeg(d.j1_comp1) << ", Back:" << std::setw(7) << conv.RadToDeg(d.j1_comp2) << "] -> ";
            std::cout << "Selected: " << std::setw(7) << conv.RadToDeg(d.j1_result) << " deg ";
            if (d.flags.shoulder == 0) std::cout << "(Matched 'Front')\n";
            else if (d.flags.shoulder == 1) std::cout << "(Matched 'Back')\n";
            else std::cout << "(Near current angle)\n";
        }

        // J3
        std::cout << " [Calc]  J3(Elbow)    : ";
        std::cout << "Cands [Down :" << std::setw(7) << conv.RadToDeg(d.j3_comp1) << ", Up  :" << std::setw(7) << conv.RadToDeg(d.j3_comp2) << "] -> ";
        std::cout << "Selected: " << std::setw(7) << conv.RadToDeg(d.j3_result) << " deg ";
        if (d.flags.elbow == 0) std::cout << "(Matched 'Up')\n";
        else if (d.flags.elbow == 1) std::cout << "(Matched 'Down')\n";
        else std::cout << "(Near current angle)\n";

        // J2
        std::cout << " [Calc]  J2           : Calculated geometrically              -> Selected: " << std::setw(7) << conv.RadToDeg(d.j2_result) << " deg\n";

        // J5
        std::cout << " [Calc]  J5(Wrist)    : ";
        if (d.j5_singular) {
            std::cout << "Singular Zone! Kept current angle -> " << conv.RadToDeg(d.j5_result) << " deg\n";
        } else {
            std::cout << "Cands [Flip :" << std::setw(7) << conv.RadToDeg(d.j5_comp1) << ", Non :" << std::setw(7) << conv.RadToDeg(d.j5_comp2) << "] -> ";
            std::cout << "Selected: " << std::setw(7) << conv.RadToDeg(d.j5_result) << " deg ";
            if (d.flags.wrist == 0) std::cout << "(Matched 'NonFlip')\n";
            else if (d.flags.wrist == 1) std::cout << "(Matched 'Flip')\n";
            else std::cout << "(Near current angle)\n";
        }

        // J4, J6
        std::cout << " [Calc]  J4 / J6      : J4 Calculated: " << std::setw(7) << conv.RadToDeg(d.j4_result) 
                  << " deg, J6 Base Calc: " << std::setw(7) << conv.RadToDeg(d.j6_result) << " deg\n";

        // 4. 最終出力 (多回転適用後)
        std::cout << " [Output] Final Joints (deg)    : ";
        for(int j=0; j<6; ++j) std::cout << "J" << (j+1) << ":" << std::setw(6) << conv.RadToDeg(d.final_q[j]) << " ";
        std::cout << "\n";
    }

    if (valid_count == 0) {
        std::cout << " [IK Debug] Buffer contains only empty records.\n";
    }
    std::cout << "====================================================================\n";
}

} // namespace robot_control::app