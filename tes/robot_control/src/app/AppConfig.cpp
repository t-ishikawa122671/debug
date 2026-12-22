#include "app/AppConfig.hpp"
#include "common_types.hpp" // MOTOR_IDS
#include <iostream>
#include <algorithm>
#include <cstring>

namespace robot_control::app {

AppConfig AppConfig::Parse(int argc, char** argv) {
    AppConfig config;

    // 1. 全IDを実機候補として初期化
    for (int id : MOTOR_IDS) {
        config.RealIds.push_back(id);
    }

    std::vector<int> dummy_ids;

    // 2. 引数解析
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--default-params") {
            config.UseDefaultParams = true;
        } 
        else if (arg == "-dummy") {
            // ダミー引数の解析
            while (i + 1 < argc) {
                std::string val = argv[i + 1];
                if (val.rfind("-", 0) == 0) break; // 次のオプションなら終了

                if (val == "all") {
                    config.IsAllDummy = true;
                    i++;
                    break;
                } else {
                    try {
                        dummy_ids.push_back(std::stoi(val));
                        i++;
                    } catch (...) {
                        break;
                    }
                }
            }
        }
        else if (arg == "-core" && i + 1 < argc) {
            // -core <num>
            try {
                config.TargetCore = std::stoi(argv[++i]);
            } catch (...) {
                std::cerr << "[Config] Invalid core number." << std::endl;
            }
        }   
        else if (arg == "-dynm") {
            // -dynm が指定されたら Dynamixel(XM430) モードにする
            config.Module = TargetModule::Dynamixel;
        }
        else if (arg == "-gz") {
            // -gz が指定されたら Gazebo シミュレーション(共有メモリ)通信にする
            config.Backend = CommBackend::Gazebo;
        }
        else if (arg == "-dh" && i + 1 < argc) {
            // -dh <dyn|ma> でメカニカルモデル(DHパラメータ)を切り替える
            std::string val = argv[++i];
            if (val == "dyn") {
                config.MechModel = MechanicalModel::DynamixelArm;
            } else if (val == "ma") {
                config.MechModel = MechanicalModel::MicroArm;
            } else {
                std::cerr << "[Config] Invalid DH model specifier. Use 'dyn' or 'ma'." << std::endl;
            }
        }
        else if (arg == "-t" && i + 1 < argc) {
            // 制御周期の変更
            try {
                config.ControlCycleMs = std::stod(argv[++i]);
            } catch (...) {
                std::cerr << "[Config] Invalid cycle time." << std::endl;
            }
        }
        else if (arg == "-autosr" && i + 1 < argc) {
            // Auto Sync Read の切替
            std::string val = argv[++i];
            if (val == "off") config.AutoSyncRead = false;
        }
        else if (arg == "-autosw" && i + 1 < argc) {
            // Auto Sync Write の切替
            std::string val = argv[++i];
            if (val == "off") config.AutoSyncWrite = false;
        }
    }

    // 3. フィルタリング適用
    if (config.Backend == CommBackend::Gazebo) {
        // Gazebo使用時は実機は一切使わない (GPIO/UART初期化もスキップされる)
        config.RealIds.clear();
    } else if (config.IsAllDummy) {
        config.RealIds.clear();
    } else if (!dummy_ids.empty()) {
        config.IsPartialDummy = true;
        // RealIds から dummy_ids に含まれるものを削除
        auto it = std::remove_if(config.RealIds.begin(), config.RealIds.end(), 
            [&](int id) {
                for(int d : dummy_ids) if(d == id) return true;
                return false;
            });
        config.RealIds.erase(it, config.RealIds.end());
    }

    return config;
}

void AppConfig::PrintBanner() const {
    std::cout << "========================================" << std::endl;
    std::cout << "   MicroArm Robot Control Process       " << std::endl;
    std::cout << "   Version: " << SOFTWARE_REV 
              << " (Build " << SOFTWARE_BUILD_VER << ")" << std::endl;
    
    if (UseDefaultParams) {
        std::cout << "   (Debug Mode: Using Default Params)   " << std::endl;
    }

    std::cout << "   Target Core: " << (TargetCore >= 0 ? std::to_string(TargetCore) : "Auto (OS Default)") << "\n";
    std::cout << "   Target Module: " 
              << (Module == TargetModule::Dynamixel ? "Dynamixel (XM430)" : "MicroArm") 
              << std::endl;
    std::cout << "   Control Cycle: " << ControlCycleMs << " ms\n";
    std::cout << "   Auto Sync Read: " << (AutoSyncRead ? "ON" : "OFF") << "\n";
    std::cout << "   Auto Sync Write: " << (AutoSyncWrite ? "ON" : "OFF") << "\n";
    if (Backend == CommBackend::Gazebo) {
        std::cout << "   [Mode] GAZEBO (Shared Memory)        " << std::endl;
    } else if (IsAllDummy) {
        std::cout << "   [Mode] ALL DUMMY (Simulation)        " << std::endl;
    } else if (IsPartialDummy) {
        std::cout << "   [Mode] PARTIAL DUMMY                 " << std::endl;
        std::cout << "          Real IDs: ";
        for(int id : RealIds) std::cout << id << " ";
        std::cout << std::endl;
    } else {
        std::cout << "   [Mode] ALL REAL HARDWARE             " << std::endl;
    }
    std::cout << "========================================" << std::endl;
}

} // namespace robot_control::app