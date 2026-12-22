#include "app/dbg/DebugCmdIf.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include "CommandDef.hpp"
#include "CommandStruct.hpp"
#include "mid/dynamixel/microarm/MicroArmDef.hpp"

#include <iostream>
#include <vector>
#include <iomanip>
#include <fstream>  
#include <filesystem> 
#include <chrono>    
#include <unistd.h> 
#include <sys/types.h> 
#include <pwd.h>

namespace robot_control::app {

using namespace mid;
using namespace command;
using namespace mid::dynamixel::microarm;

// ---------------------------------------------------------------------
// Register Access (Single Read/Write)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteRegisterAccess() {
    std::cout << "--- Register Access (Single) ---\n";

    int id;
    if (!getUserInputInt(" > Target ID (1-6): ", id)) return;

    int addr;
    if (!getUserInputInt(" > Address: ", addr)) return;

    int len;
    if (!getUserInputInt(" > Length (1, 2, 4): ", len)) return;

    int mode; // 0:Read, 1:Write
    if (!getUserInputInt(" > Mode (0:Read, 1:Write): ", mode)) return;

    if (mode == 0) {
        // Read
        uint32_t val = 0;
        if (HelperRegRead(id, addr, len, val)) {
            std::cout << " [Result] Val: " << val << "\n";
        }
    } else {
        // Write
        int data;
        if (!getUserInputInt(" > Data (int): ", data)) return;
        
        HelperRegWrite(id, addr, len, static_cast<uint32_t>(data));
    }
}


// ---------------------------------------------------------------------
// Sync Register Access (Sync Read/Write)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteSyncRegisterAccess() {
    std::cout << "--- Sync Register Access ---\n";
    
    int addr;
    if (!getUserInputInt(" > Address: ", addr)) return;

    int len;
    if (!getUserInputInt(" > Length (1, 2, 4): ", len)) return;

    int mode; // 0:Read, 1:Write
    if (!getUserInputInt(" > Mode (0:Read, 1:Write): ", mode)) return;

    if (mode == 0) {
        // Sync Read
        std::vector<uint32_t> vals;
        if (HelperRegSyncRead(addr, len, vals)) {
            std::cout << " [Result] Vals: ";
            for (auto v : vals) std::cout << v << " ";
            std::cout << "\n";
        }
    } else {
        // Sync Write
        int data;
        if (!getUserInputInt(" > Data (int) for ALL axes: ", data)) return;

        HelperRegSyncWrite(addr, len, static_cast<uint32_t>(data));
    }
}

void DebugCmdIf::ExecuteReadFirmwareVersion() {
    std::cout << "--- Read Actuator Firmware Version ---\n";
    
    int mode; // 1: Single, 2: Sync
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    if (mode == 1) {
        // --- Single Read Mode ---
        int id;
        if (!getUserInputInt(" > Target ID (1-6): ", id)) return;

        uint32_t model, product, major, minor;
        
        // シーケンシャルに通信
        if (!HelperRegRead(id, Addr::ModelNumber,   2, model)) { std::cout << " Failed to read Model.\n"; return; }
        if (!HelperRegRead(id, Addr::ProductNumber, 1, product)) { std::cout << " Failed to read Product.\n"; return; }
        if (!HelperRegRead(id, Addr::MajorNumber,   1, major)) { std::cout << " Failed to read Major.\n"; return; }
        if (!HelperRegRead(id, Addr::MinorNumber,   1, minor)) { std::cout << " Failed to read Minor.\n"; return; }

        std::cout << " [Result] ID: " << id << "\n"
                  << "   Model  : " << model << "\n"
                  << "   Product: " << product << "\n"
                  << "   Version: " << major << "." << minor << "\n";

    } else if (mode == 2) {
        // --- Sync Read Mode ---
        std::vector<uint32_t> models, products, majors, minors;

        std::cout << " Reading... (Wait for 4 sequential SyncReads)\n";

        if (!HelperRegSyncRead(Addr::ModelNumber,   2, models)) { std::cout << " SyncRead Failed (Model).\n"; return; }
        if (!HelperRegSyncRead(Addr::ProductNumber, 1, products)) { std::cout << " SyncRead Failed (Product).\n"; return; }
        if (!HelperRegSyncRead(Addr::MajorNumber,   1, majors)) { std::cout << " SyncRead Failed (Major).\n"; return; }
        if (!HelperRegSyncRead(Addr::MinorNumber,   1, minors)) { std::cout << " SyncRead Failed (Minor).\n"; return; }

        std::cout << " [Result] Sync Read (All Axes)\n";
        std::cout << " ID | Model | Prod | Version\n";
        std::cout << "----|-------|------|--------\n";
        for (int i = 0; i < JOINT_NUM; ++i) { // JOINT_NUM=6
            std::cout << "  " << (i+1) << " | "
                      << std::setw(5) << models[i] << " | "
                      << std::setw(4) << products[i] << " | "
                      << majors[i] << "." << minors[i] << "\n";
        }
    } else {
        std::cout << " Invalid mode.\n";
    }
}

void DebugCmdIf::ExecuteFlashSave() {
    std::cout << "--- Flash Save ---\n";
    int mode; 
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    if (mode == 1) {
        int id;
        if (!getUserInputInt(" > Target ID (1-6): ", id)) return;
        if (HelperRegWrite(id, Addr::FlashSave, 1, 1)) {
            std::cout << " [Success] Flash Save triggered for ID: " << id << "\n";
        } else {
            std::cout << " [Error] Failed to trigger Flash Save.\n";
        }
    } else if (mode == 2) {
        if (HelperRegSyncWrite(Addr::FlashSave, 1, 1)) {
            std::cout << " [Success] Flash Save triggered for ALL axes.\n";
        } else {
            std::cout << " [Error] Failed to trigger Sync Flash Save.\n";
        }
    } else {
        std::cout << " Invalid mode.\n";
    }
}

void DebugCmdIf::ExecuteSetZeroPosition() {
    std::cout << "--- Set Zero Position (Update Homing Offset) ---\n";
    int mode; 
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    // 現在位置を0にするためのオフセット計算式:
    // New Offset = Current Present Position + Current Offset

    if (mode == 1) {
        int id;
        if (!getUserInputInt(" > Target ID (1-6): ", id)) return;
        
        uint32_t cur_pos_raw = 0, cur_offset_raw = 0;
        if (!HelperRegRead(id, Addr::PresentModulePosition, 4, cur_pos_raw)) { std::cout << " Failed to read Pos.\n"; return; }
        if (!HelperRegRead(id, Addr::HomingOffset, 4, cur_offset_raw)) { std::cout << " Failed to read Offset.\n"; return; }
        
        int32_t cur_pos = static_cast<int32_t>(cur_pos_raw);
        int32_t cur_offset = static_cast<int32_t>(cur_offset_raw);
        int32_t new_offset = cur_pos + cur_offset;
        
        std::cout << " ID: " << id << " | Cur Pos: " << cur_pos 
                  << " | Cur Offset: " << cur_offset << " -> New Offset: " << new_offset << "\n";
        
        char c;
        std::cout << " > Write new offset? (y/n): ";
        std::cin >> c;
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        
        if (c == 'y' || c == 'Y') {
            if (HelperRegWrite(id, Addr::HomingOffset, 4, static_cast<uint32_t>(new_offset))) {
                std::cout << " [Success] Homing Offset updated.\n";
            }
        }
    } else if (mode == 2) {
        std::vector<uint32_t> cur_poses, cur_offsets;
        if (!HelperRegSyncRead(Addr::PresentModulePosition, 4, cur_poses)) { std::cout << " Failed to read Poses.\n"; return; }
        if (!HelperRegSyncRead(Addr::HomingOffset, 4, cur_offsets)) { std::cout << " Failed to read Offsets.\n"; return; }
        
        std::cout << " ID | Cur Pos    | Cur Offset | New Offset \n";
        std::cout << "----|------------|------------|------------\n";
        for (int i = 0; i < JOINT_NUM_RC; ++i) { 
            int32_t cur_pos = static_cast<int32_t>(cur_poses[i]);
            int32_t cur_offset = static_cast<int32_t>(cur_offsets[i]);
            int32_t new_offset = cur_offset - cur_pos;
            std::cout << "  " << (i+1) << " | " << std::setw(10) << cur_pos << " | " 
                      << std::setw(10) << cur_offset << " | " << std::setw(10) << new_offset << "\n";
        }
        
        char c;
        std::cout << " > Write these new offsets? (y/n): ";
        std::cin >> c;
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        
        if (c == 'y' || c == 'Y') {
            // 各軸でオフセット値が異なるため、SyncWrite ではなく単体 Write を連続実行する
            for (int i = 0; i < JOINT_NUM_RC; ++i) {
                int32_t cur_pos = static_cast<int32_t>(cur_poses[i]);
                int32_t cur_offset = static_cast<int32_t>(cur_offsets[i]);
                int32_t new_offset = cur_offset - cur_pos;
                HelperRegWrite(i + 1, Addr::HomingOffset, 4, static_cast<uint32_t>(new_offset));
            }
            std::cout << " [Success] Sequential offset write completed.\n";
        }
    }
}

void DebugCmdIf::ExecuteReadGains() {
    std::cout << "--- Read Current Gains ---\n";
    int mode;
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    if (mode == 1) {
        int id;
        if (!getUserInputInt(" > Target ID (1-6): ", id)) return;
        
        uint32_t v_i, v_p, p_p, ff_v;
        if (!HelperRegRead(id, Addr::MainVelocityIGain, 2, v_i)) return;
        if (!HelperRegRead(id, Addr::MainVelocityPGain, 2, v_p)) return;
        if (!HelperRegRead(id, Addr::MainPositionPGain, 2, p_p)) return;
        if (!HelperRegRead(id, Addr::MainFeedforwardVelocityGain, 2, ff_v)) return;

        std::cout << " [Result] ID: " << id << "\n"
                  << "   Vel I Gain : " << static_cast<uint16_t>(v_i) << "\n"
                  << "   Vel P Gain : " << static_cast<uint16_t>(v_p) << "\n"
                  << "   Pos P Gain : " << static_cast<uint16_t>(p_p) << "\n"
                  << "   FF Vel Gain: " << static_cast<uint16_t>(ff_v) << "\n";
    } else if (mode == 2) {
        std::vector<uint32_t> v_i, v_p, p_p, ff_v;
        if (!HelperRegSyncRead(Addr::MainVelocityIGain, 2, v_i)) return;
        if (!HelperRegSyncRead(Addr::MainVelocityPGain, 2, v_p)) return;
        if (!HelperRegSyncRead(Addr::MainPositionPGain, 2, p_p)) return;
        if (!HelperRegSyncRead(Addr::MainFeedforwardVelocityGain, 2, ff_v)) return;

        std::cout << " ID | Vel I | Vel P | Pos P | FF Vel \n";
        std::cout << "----|-------|-------|-------|--------\n";
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            std::cout << "  " << (i+1) << " | "
                      << std::setw(5) << static_cast<uint16_t>(v_i[i]) << " | "
                      << std::setw(5) << static_cast<uint16_t>(v_p[i]) << " | "
                      << std::setw(5) << static_cast<uint16_t>(p_p[i]) << " | "
                      << std::setw(6) << static_cast<uint16_t>(ff_v[i]) << "\n";
        }
    }
}

void DebugCmdIf::ExecuteGainTuning() {
    std::cout << "--- Gain Tuning (Interactive Loop) ---\n";
    int mode;
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;
    
    int target_id = 0;
    if (mode == 1) {
        if (!getUserInputInt(" > Target ID (1-6): ", target_id)) return;
    }

    // 調整ループ
    while (true) {
        std::cout << "\n--- Current Status ---\n";
        if (mode == 1) {
            uint32_t pos, v_i, v_p, p_p, ff_v;
            HelperRegRead(target_id, Addr::PresentModulePosition, 4, pos);
            HelperRegRead(target_id, Addr::MainVelocityIGain, 2, v_i);
            HelperRegRead(target_id, Addr::MainVelocityPGain, 2, v_p);
            HelperRegRead(target_id, Addr::MainPositionPGain, 2, p_p);
            HelperRegRead(target_id, Addr::MainFeedforwardVelocityGain, 2, ff_v);
            
            std::cout << " ID: " << target_id 
                      << " | Present Pos: " << static_cast<int32_t>(pos) << "\n"
                      << " [1] Vel I: " << static_cast<uint16_t>(v_i)
                      << "  [2] Vel P: " << static_cast<uint16_t>(v_p)
                      << "  [3] Pos P: " << static_cast<uint16_t>(p_p)
                      << "  [4] FF Vel: " << static_cast<uint16_t>(ff_v) << "\n";
        } else {
            std::vector<uint32_t> pos, v_i, v_p, p_p, ff_v;
            HelperRegSyncRead(Addr::PresentModulePosition, 4, pos);
            HelperRegSyncRead(Addr::MainVelocityIGain, 2, v_i);
            HelperRegSyncRead(Addr::MainVelocityPGain, 2, v_p);
            HelperRegSyncRead(Addr::MainPositionPGain, 2, p_p);
            HelperRegSyncRead(Addr::MainFeedforwardVelocityGain, 2, ff_v);
            
            std::cout << " ID | Present Pos | [1]Vel I | [2]Vel P | [3]Pos P | [4]FF Vel\n";
            std::cout << "----|-------------|----------|----------|----------|----------\n";
            for (int i = 0; i < JOINT_NUM_RC; ++i) {
                std::cout << "  " << (i+1) << " | "
                          << std::setw(11) << static_cast<int32_t>(pos[i]) << " | "
                          << std::setw(8) << static_cast<uint16_t>(v_i[i]) << " | "
                          << std::setw(8) << static_cast<uint16_t>(v_p[i]) << " | "
                          << std::setw(8) << static_cast<uint16_t>(p_p[i]) << " | "
                          << std::setw(8) << static_cast<uint16_t>(ff_v[i]) << "\n";
            }
        }

        int select;
        if (!getUserInputInt(" > Select Gain to change (1-4) or 0 to exit: ", select)) break;
        if (select == 0) {
            std::cout << " Exiting Gain Tuning.\n";
            break;
        }
        
        if (select >= 1 && select <= 4) {
            int new_val;
            if (!getUserInputInt(" > New Value (0-65535): ", new_val)) continue;
            
            uint16_t target_addr = 0;
            if (select == 1) target_addr = Addr::MainVelocityIGain;
            else if (select == 2) target_addr = Addr::MainVelocityPGain;
            else if (select == 3) target_addr = Addr::MainPositionPGain;
            else if (select == 4) target_addr = Addr::MainFeedforwardVelocityGain;
            
            if (mode == 1) {
                HelperRegWrite(target_id, target_addr, 2, static_cast<uint32_t>(new_val));
            } else {
                HelperRegSyncWrite(target_addr, 2, static_cast<uint32_t>(new_val));
            }
        } else {
            std::cout << " Invalid selection.\n";
        }
    }
}

void DebugCmdIf::ExecuteDumpRegisters() {
    std::cout << "--- Dump All Registers (Excluding Indirect) ---\n";
    int mode;
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    int target_id = 1;
    if (mode == 1) {
        if (!getUserInputInt(" > Target ID (1-6): ", target_id)) return;
    }

    // ALL_REGISTERSの要素数を取得
    size_t reg_count = std::size(mid::dynamixel::microarm::ALL_REGISTERS);
    std::cout << " Reading " << reg_count << " registers... Please wait.\n";

    // 結果格納用バッファ
    std::vector<std::string> csv_lines;
    std::vector<std::string> term_lines; // [追加] ターミナル表示用バッファ
    
    // ターミナル用ヘッダ (直接coutせずバッファに積む)
    if (mode == 1) {
        term_lines.push_back("\n Addr | Size | Name                               | Value (ID: " + std::to_string(target_id) + ")");
        term_lines.push_back("------|------|------------------------------------|----------------");
        csv_lines.push_back("Address,Size,Name,Value_ID" + std::to_string(target_id));
    } else {
        term_lines.push_back("\n Addr | Size | Name                               | J1 | J2 | J3 | J4 | J5 | J6");
        term_lines.push_back("------|------|------------------------------------|----|----|----|----|----|----");
        csv_lines.push_back("Address,Size,Name,J1,J2,J3,J4,J5,J6");
    }

    // 読み出しループ: ヘッダに定義した ALL_REGISTERS を回す
    for (const auto& reg : mid::dynamixel::microarm::ALL_REGISTERS) {
        std::stringstream ss_term;
        std::stringstream ss_csv;
        
        ss_term << " " << std::setw(4) << reg.addr << " | " 
                << std::setw(4) << reg.size << " | " 
                << std::left << std::setw(34) << reg.name << " | " << std::right;
        
        ss_csv << reg.addr << "," << reg.size << "," << reg.name;

        if (mode == 1) {
            uint32_t val = 0;
            if (HelperRegRead(target_id, reg.addr, reg.size, val)) {
                // 符号拡張の考慮 (4byte以外で符号付のものはとりあえず生値で表示)
                ss_term << std::setw(14) << static_cast<int32_t>(val);
                ss_csv << "," << static_cast<int32_t>(val);
            } else {
                ss_term << "       TIMEOUT";
                ss_csv << ",ERR";
            }
        } else {
            std::vector<uint32_t> vals;
            if (HelperRegSyncRead(reg.addr, reg.size, vals)) {
                for (int i = 0; i < JOINT_NUM_RC; ++i) {
                    ss_term << std::setw(10) << static_cast<int32_t>(vals[i]) << " | ";
                    ss_csv << "," << static_cast<int32_t>(vals[i]);
                }
            } else {
                ss_term << " TIMEOUT (All Axes) ";
                for (int i = 0; i < JOINT_NUM_RC; ++i) ss_csv << ",ERR";
            }
        }
        
        // 1件ごとの表示をやめ、バッファに保存
        term_lines.push_back(ss_term.str());
        csv_lines.push_back(ss_csv.str());
    }

    // 全ての通信が終了したここで、一気にターミナルへ出力する
    std::cout << "\n--- Dump Results ---\n";
    for (const auto& line : term_lines) {
        std::cout << line << "\n";
    }

    // --- CSV保存プロンプト ---
    char save_c;
    std::cout << "\n > Export to CSV? (y/n): ";
    std::cin >> save_c;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (save_c == 'y' || save_c == 'Y') {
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
            if (home_env) log_dir_str = std::string(home_env) + "/log";
        }

        namespace fs = std::filesystem;
        fs::path log_dir = log_dir_str;
        
        try {
            if (!fs::exists(log_dir)) {
                fs::create_directories(log_dir);
                if (chown(log_dir.c_str(), target_uid, target_gid) != 0) {}
            }

            auto now_sys = std::chrono::system_clock::now();
            std::time_t t = std::chrono::system_clock::to_time_t(now_sys);
            std::tm tm = *std::localtime(&t);
            
            std::ostringstream filename;
            filename << "reg_dump_" << std::put_time(&tm, "%Y%m%d_%H%M%S") << ".csv";
            fs::path file_path = log_dir / filename.str();
            
            std::ofstream ofs(file_path);
            if (!ofs) {
                std::cout << " [Error] Could not open file for writing: " << file_path << "\n";
                return;
            }

            for (const auto& line : csv_lines) {
                ofs << line << "\n";
            }
            ofs.close();

            if (chown(file_path.c_str(), target_uid, target_gid) == 0) {}
            
            std::cout << " [Success] Dump saved to: " << file_path << "\n";

        } catch (const std::exception& e) {
            std::cout << " [Error] File Save Error: " << e.what() << "\n";
        }
    }
}

// ---------------------------------------------------------------------
// Profile Control (Test Move)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteProfileControl() {
    std::cout << "--- Profile Control (Test Move) ---\n";
    
    int mode; // 1: Single, 2: Sync
    if (!getUserInputInt(" > Mode (1: Single ID, 2: Sync All Axes): ", mode)) return;

    int id = 0;
    if (mode == 1) {
        if (!getUserInputInt(" > Target ID (1-6): ", id)) return;
    } else if (mode != 2) {
        std::cout << " Invalid mode.\n";
        return;
    }

    // --- パルス⇔deg 変換用ラムダ関数 ---
    // 1周 = 360deg = 2^26パルス(67,108,864)
    auto pulseToDeg = [](uint32_t raw_pulse) -> double {
        int32_t pulse = static_cast<int32_t>(raw_pulse);
        pulse &= 0x3FFFFFF; // 26bitマスク
        // 26bit目の符号ビット(0x2000000)が立っていたら符号拡張(0xFC000000)
        if (pulse & 0x2000000) pulse |= 0xFC000000; 
        return static_cast<double>(pulse) * (360.0 / 67108864.0);
    };

    auto degToPulse = [](double deg) -> uint32_t {
        // degから26bitパルスへ変換
        int64_t raw_pulse = static_cast<int64_t>(std::round(deg * (67108864.0 / 360.0)));
        int32_t wrapped_pulse = static_cast<int32_t>(raw_pulse & 0x3FFFFFF);
        // 書き込み用データも同様に26bit符号拡張して32bit整数として正規化
        if (wrapped_pulse & 0x2000000) wrapped_pulse |= 0xFC000000;
        return static_cast<uint32_t>(wrapped_pulse);
    };

    // --- 現在の Goal Module Position の読み出しと表示 ---
    std::cout << "\n[Debug] Reading current Goal Module Position...\n";
    if (mode == 1) {
        uint32_t current_pos = 0;
        if (HelperRegRead(id, Addr::GoalModulePosition, 4, current_pos)) {
            std::cout << "  - ID " << id << " : " << static_cast<int32_t>(current_pos) 
                      << " pulses (" << std::fixed << std::setprecision(2) << pulseToDeg(current_pos) << " deg)\n";
        } else {
            std::cout << "  - Failed to read current position for ID " << id << "\n";
        }
    } else {
        std::vector<uint32_t> current_poses;
        if (HelperRegSyncRead(Addr::GoalModulePosition, 4, current_poses)) {
            for (size_t i = 0; i < current_poses.size() && i < JOINT_NUM; ++i) { // JOINT_NUM=6想定
                std::cout << "  - ID " << (i + 1) << " : " << static_cast<int32_t>(current_poses[i]) 
                          << " pulses (" << std::fixed << std::setprecision(2) << pulseToDeg(current_poses[i]) << " deg)\n";
            }
        } else {
            std::cout << "  - SyncRead Failed for Goal Module Position.\n";
        }
    }
    std::cout << "\n";

    // --- パラメータ入力 ---
    int prof_vel;
    if (!getUserInputInt(" > Profile Velocity: ", prof_vel)) return;

    int prof_acc;
    if (!getUserInputInt(" > Profile Acceleration: ", prof_acc)) return;

    // degでの目標位置入力 (getUserInputDoubleが未定義の環境を考慮しcinを使用)
    double goal_pos_deg = 0.0;
    std::cout << " > Goal Module Position [deg]: ";
    if (!(std::cin >> goal_pos_deg)) {
        std::cin.clear();
        std::cin.ignore(10000, '\n');
        std::cout << " Invalid input.\n";
        return;
    }

    // ユーザーが入力したdegを書き込み用のパルス値へ変換
    uint32_t goal_pos_pulse = degToPulse(goal_pos_deg);
    std::cout << "\n [Debug] Converted " << goal_pos_deg << " deg -> " 
              << static_cast<int32_t>(goal_pos_pulse) << " pulses\n";

    // --- 書き込み処理 ---
    if (mode == 1) {
        // --- Single Write Mode ---
        std::cout << " [Debug] Sending profile parameters to ID " << id << "...\n";

        if (!HelperRegWrite(id, Addr::ProfileVelocity, 2, static_cast<uint32_t>(prof_vel))) { 
            std::cout << " Failed to write Profile Velocity.\n"; return; 
        }
        if (!HelperRegWrite(id, Addr::ProfileAcceleration, 4, static_cast<uint32_t>(prof_acc))) { 
            std::cout << " Failed to write Profile Acceleration.\n"; return; 
        }

        std::cout << " [Debug] Applying Target Position...\n";
        if (!HelperRegWrite(id, Addr::GoalModulePosition, 4, goal_pos_pulse)) { 
            std::cout << " Failed to write Goal Module Position.\n"; return; 
        }

        std::cout << " [Result] Profile Control Command Successfully Completed for ID " << id << ".\n";

    } else if (mode == 2) {
        // --- Sync Write Mode ---
        std::cout << " [Debug] Sending profile parameters to All Axes...\n";

        if (!HelperRegSyncWrite(Addr::ProfileVelocity, 2, static_cast<uint32_t>(prof_vel))) { 
            std::cout << " SyncWrite Failed (Profile Velocity).\n"; return; 
        }
        if (!HelperRegSyncWrite(Addr::ProfileAcceleration, 4, static_cast<uint32_t>(prof_acc))) { 
            std::cout << " SyncWrite Failed (Profile Acceleration).\n"; return; 
        }

        std::cout << " [Debug] Applying Target Position to All Axes...\n";
        if (!HelperRegSyncWrite(Addr::GoalModulePosition, 4, goal_pos_pulse)) { 
            std::cout << " SyncWrite Failed (Goal Module Position).\n"; return; 
        }

        std::cout << " [Result] Profile Control Command Successfully Completed for All Axes.\n";
    }
}

void DebugCmdIf::ExecuteDebugCommandDispatcher() {
    std::cout << "--- Debug Command Dispatcher ---\n";
    std::cout << " Usage: [CommandName] [Arg1] [Arg2] ... (e.g., test 2 3 4)\n";

    int id;
    if (!getUserInputInt(" > Target ID (1-6): ", id)) return;

    std::string line;
    std::cout << " > Enter Command: ";
    std::getline(std::cin >> std::ws, line);

    std::stringstream ss(line);
    std::string cmd_name;
    std::vector<int32_t> args;

    // 最初の単語をコマンド名として取得
    if (!(ss >> cmd_name)) return;

    // 残りの数値を引数として取得
    int32_t val;
    while (ss >> val) {
        args.push_back(val);
    }

    // --- バリデーション ---
    if (cmd_name.length() > 16) {
        std::cout << " [Error] Command string too long (Max 16 chars).\n";
        return;
    }
    if (args.size() > 5) {
        std::cout << " [Error] Too many arguments (Max 5 ints).\n";
        return;
    }

    std::cout << " [Debug] String: '" << cmd_name << "' (" << cmd_name.length() << " chars)\n";
    std::cout << " [Debug] Args  : ";
    for (auto a : args) std::cout << a << " ";
    std::cout << "\n";

    // 1. コマンド名の書き込み (ASCII 1文字ずつ)
    for (size_t i = 0; i < cmd_name.length(); ++i) {
        HelperRegWrite(id, Addr::DebugCmd1 + i, 1, static_cast<uint32_t>(cmd_name[i]));
    }

    // 2. 引数の書き込み (int32を4バイトずつ)
    for (size_t i = 0; i < args.size(); ++i) {
        // DebugCmdData1は416番地。以降 420, 424... と4バイト刻み
        HelperRegWrite(id, Addr::DebugCmdData1 + (i * 4), 4, static_cast<uint32_t>(args[i]));
    }

    // 3. 実行確認
    std::string confirm;
    std::cout << " > Execute this command? (Yes/No): ";
    std::cin >> confirm;

    if (confirm == "Yes" || confirm == "yes" || confirm == "y") {
        // DebugCmdStart(436) に 1 を書き込んでトリガー
        HelperRegWrite(id, Addr::DebugCmdStart, 1, 1);
        std::cout << " [Sent] DebugCmdStart = 1. Waiting for completion...\n";

        // --- 4. 一括ゼロクリア (400 ～ 435 の 36バイト分 + Start 1バイト) ---
        // 通信効率のため、4バイト(uint32)の 0 を 9回送ることで一括クリアとする
        std::cout << " [Cleanup] Clearing Debug registers...\n";
        
        // 文字列(16B) + データ(20B) = 36バイト分を 4バイトずつクリア
        for (int i = 0; i < 9; ++i) {
            HelperRegWrite(id, Addr::DebugCmd1 + (i * 4), 4, 0);
        }
        // スタートビット(436)も 0 に戻す
        HelperRegWrite(id, Addr::DebugCmdStart, 1, 0);

        std::cout << " [Success] Command finished and registers cleared.\n";
    } else {
        std::cout << " [Aborted] Command not executed.\n";
    }
}

// =====================================================================
// ヘルパー関数群 (カプセル化された通信シーケンス)
// =====================================================================

bool DebugCmdIf::HelperRegRead(int id, int addr, int len, uint32_t& out_val) {
    grp_2xxx::RegReadReq req{};
    req.target_id = static_cast<uint32_t>(id);
    req.address = static_cast<uint32_t>(addr);
    req.word_count = static_cast<uint32_t>(len);
    
    uint32_t trans_id = 0;

    // コマンド送信 (CommandIdを直接叩く)
    if (!sendCommand(static_cast<uint32_t>(CommandId::REG_READ_REQ), &req, sizeof(req), &trans_id)) return false;

    int32_t code;
    std::string msg;
    std::vector<uint8_t> payload;
    
    // 取得した trans_id で待つ
    bool ok = WaitForResult(trans_id, [](){ return false; }, code, msg, &payload);

    if (!ok || code != 0 || payload.empty()) return false;

    // RegReadRes の構造体にキャストして値を取り出す
    if (payload.size() >= sizeof(grp_2xxx::RegReadRes)) {
        auto* res = reinterpret_cast<const grp_2xxx::RegReadRes*>(payload.data());
        out_val = res->read_data;
        return true;
    }
    return false;
}

bool DebugCmdIf::HelperRegWrite(int id, int addr, int len, uint32_t data) {
    grp_2xxx::RegWriteReq req{};
    req.target_id = static_cast<uint32_t>(id);
    req.address = static_cast<uint32_t>(addr);
    req.word_count = static_cast<uint32_t>(len);
    req.write_data = static_cast<uint32_t>(data);

    uint32_t trans_id = 0;

    if (!sendCommand(static_cast<uint32_t>(CommandId::REG_WRITE_REQ), &req, sizeof(req), &trans_id)) return false;

    int32_t code;
    std::string msg;
    return WaitForResult(trans_id, [](){ return false; }, code, msg, nullptr);
}

bool DebugCmdIf::HelperRegSyncRead(int addr, int len, std::vector<uint32_t>& out_vals) {
    grp_2xxx::RegSyncReadReq req{};
    req.address = static_cast<uint32_t>(addr);
    req.word_count = static_cast<uint32_t>(len);

    uint32_t trans_id = 0;

    if (!sendCommand(static_cast<uint32_t>(CommandId::REG_SYNC_READ_REQ), &req, sizeof(req), &trans_id)) return false;

    int32_t code;
    std::string msg;
    std::vector<uint8_t> payload;
    
    bool ok = WaitForResult(trans_id, 
                            [](){ return false; }, code, msg, &payload);
    if (!ok || code != 0 || payload.empty()) return false;

    // Payload を RegSyncReadRes にキャスト (先頭4byteはresult, 次に配列6個)
    if (payload.size() >= sizeof(grp_2xxx::RegSyncReadRes)) {
        auto* res = reinterpret_cast<const grp_2xxx::RegSyncReadRes*>(payload.data());
        out_vals.assign(res->read_data, res->read_data + JOINT_NUM); // JOINT_NUM=6想定
        return true;
    }
    return false;
}

bool DebugCmdIf::HelperRegSyncWrite(int addr, int len, uint32_t data) {
    grp_2xxx::RegSyncWriteReq req{};
    req.address = static_cast<uint32_t>(addr);
    req.word_count = static_cast<uint32_t>(len);
    req.write_data = static_cast<uint32_t>(data); // 全軸同じ値

    uint32_t trans_id = 0;

    if (!sendCommand(static_cast<uint32_t>(CommandId::REG_SYNC_WRITE_REQ), &req, sizeof(req), &trans_id)) return false;

    int32_t code;
    std::string msg;
    return WaitForResult(trans_id, [](){ return false; }, code, msg, nullptr);
}

} // namespace robot_control::app