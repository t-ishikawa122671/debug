#include "mid/dynamixel/xm430/Xm430Comm.hpp"
#include "mid/dynamixel/xm430/Xm430Def.hpp"
#include "app/ParameterManager.hpp"
#include <iostream>
#include <cmath>

namespace robot_control::mid::dynamixel::xm430 {

using namespace robot_control::mid::dynamixel::xm430;
using namespace robot_control::mid::dynamixel::core;

Xm430Comm::Xm430Comm(const std::vector<int>& all_ids, const std::vector<int>& real_ids)
    : allIds(all_ids), isOpen(false) 
{
    for (int id : real_ids) {
        realIds.insert(id);
    }

    // ダミー状態管理モジュールの初期化
    dummyHandler.Initialize(all_ids, real_ids);
}

Xm430Comm::~Xm430Comm() {
    ClosePort();
}

bool Xm430Comm::OpenPort() {
    if (isOpen) return true;

    if (!realIds.empty()) {
        // ※実際には設定ファイル等からポートやボーレートを取得する形に合わせます
        if (!phy.Initialize(MmioSerial::UartPort::UART0, 2000000, 4)) {
            std::cerr << "[Xm430Comm] Failed to init PHY." << std::endl;
            return false;
        }
        std::cout << "[Xm430Comm] PHY Initialized. Real IDs: ";
        for (int id : realIds) std::cout << id << " ";
        std::cout << std::endl;
    } else {
        std::cout << "[Xm430Comm] Simulation Mode (All Dummy)." << std::endl;
    }
    
    isOpen = true;
    return true;
}

void Xm430Comm::ClosePort() {
    phy.Finalize();
    isOpen = false;
}

bool Xm430Comm::IsOpen() const {
    return isOpen;
}

bool Xm430Comm::InitializeModules(bool& out_any_servo_on) {
    out_any_servo_on = false;

    // パラメータから反転設定を読み込む
    const auto& params = app::ParameterManager::Instance().GetRobotParams();
    std::cout << "[Xm430Comm] Invert Settings: ";
    for (size_t i = 0; i < allIds.size(); ++i) {
        int id = allIds[i];
        double factor = (i < 6 && params.j_inv[i] != 0) ? -1.0 : 1.0;
        invertMap[id] = factor;
        std::cout << factor << " ";
    }
    std::cout << std::endl;
    
    if (!isOpen) {
        std::cerr << "[Xm430Comm] Cannot initialize modules: Port not open." << std::endl;
        return false;
    }

    if (realIds.empty()) {
        std::cout << "[Xm430Comm] Simulation Mode (No physical motors to check)." << std::endl;
        return true;
    }

    bool all_comm_ok = true;
    int success_count = 0;

    for (int id : realIds) {
        auto res = ReadRegister(id, Addr::TorqueEnable, 1);

        if (res.has_value()) {
            bool is_on = (res.value() == 1);
            std::cout << "  - ID " << id << ": Init OK (Torque: " << (is_on ? "ON" : "OFF") << ")" << std::endl;
            
            if (is_on) {
                out_any_servo_on = true;
            }
            success_count++;
        } else {
            std::cerr << "  - ID " << id << ": [Init FAILED] (No Response)" << std::endl;
            all_comm_ok = false;
        }
    }

    std::cout << "[Xm430Comm] Module Initialization Finished. Success: " 
              << success_count << "/" << realIds.size() << std::endl;

    return all_comm_ok;
}

bool Xm430Comm::SyncWriteTorque(const std::map<int, bool>& enables) {
    if (!isOpen) return false;

    // 実機送信用のデータマップ
    std::map<int, std::vector<uint8_t>> data_map;

    // 渡されたIDとサーボ指令値のペアを処理
    for (const auto& [id, enable] : enables) {
        uint8_t val = enable ? 1 : 0;

        // 実機・ダミー問わず、レジスタのキャッシュを更新しておく
        dummyHandler.WriteRegister(id, Addr::TorqueEnable, val);

        // ダミー固有のシミュレーション処理
        if (realIds.count(id) == 0) {
            dummyHandler.SimulateTorque(id, enable);
        } else {
            // 実機の場合は送信データとしてマップに追加
            data_map[id] = {val};
        }
    }

    // 純粋な実機への通信処理 (1回のSyncWriteパケットで一括送信)
    if (!data_map.empty()) {
        auto pkt = bus.MakeSyncWritePacket(Addr::TorqueEnable, 1, data_map);
        phy.SendPacket(pkt);
    }
    
    return true;
}

bool Xm430Comm::SyncWriteControlCommands(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    std::map<int, std::vector<uint8_t>> real_data_map;

    for (const auto& [id, prof] : profiles) {
        if (realIds.count(id) == 0) {
            // ダミー処理をハンドラへ委譲
            dummyHandler.SimulateGoalProfile(id, prof);
        } else {
            // 実機用データ構築
            double inv = invertMap.count(id) ? invertMap.at(id) : 1.0;

            int32_t acc_pulse = 0;
            int32_t vel_pulse = static_cast<int32_t>(std::abs(RadsToVelUnit(prof.VelocityRadS)));
            int32_t pos_pulse = RadToPulse(prof.PositionRad * inv);

            // XM430: Profile Acceleration(108) から 12 bytes
            std::vector<uint8_t> data(12);
            data[0] = acc_pulse & 0xFF;
            data[1] = (acc_pulse >> 8) & 0xFF;
            data[2] = (acc_pulse >> 16) & 0xFF;
            data[3] = (acc_pulse >> 24) & 0xFF;

            data[4] = vel_pulse & 0xFF;
            data[5] = (vel_pulse >> 8) & 0xFF;
            data[6] = (vel_pulse >> 16) & 0xFF;
            data[7] = (vel_pulse >> 24) & 0xFF;

            data[8] = pos_pulse & 0xFF;
            data[9] = (pos_pulse >> 8) & 0xFF;
            data[10] = (pos_pulse >> 16) & 0xFF;
            data[11] = (pos_pulse >> 24) & 0xFF;
            
            real_data_map[id] = data;
        }
    }

    if (!real_data_map.empty()) {
        auto pkt = bus.MakeSyncWritePacket(Addr::ProfileAcceleration, 12, real_data_map);
        if (!phy.SendPacket(pkt)) {
            return false; 
        }
    }
    
    return true;
}

bool Xm430Comm::SyncWriteGoalPosition(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    std::map<int, std::vector<uint8_t>> real_data_map;

    for (const auto& [id, prof] : profiles) {
        if (realIds.count(id) == 0) {
            // ダミー処理
            dummyHandler.SimulateGoalProfile(id, prof);
        } else {
            // 実機用データ構築
            double inv = invertMap.count(id) ? invertMap.at(id) : 1.0;
            int32_t pos_pulse = RadToPulse(prof.PositionRad * inv);

            // XM430: Goal Position (116) は 4 bytes
            std::vector<uint8_t> data(4);
            data[0] = pos_pulse & 0xFF;
            data[1] = (pos_pulse >> 8) & 0xFF;
            data[2] = (pos_pulse >> 16) & 0xFF;
            data[3] = (pos_pulse >> 24) & 0xFF;
            
            real_data_map[id] = data;
        }
    }

    if (!real_data_map.empty()) {
        // アドレス 116 (Goal Position) に対して 4バイトの SyncWrite
        auto pkt = bus.MakeSyncWritePacket(Addr::GoalPosition, 4, real_data_map);
        if (!phy.SendPacket(pkt)) {
            return false; 
        }
    }
    
    return true;
}

bool Xm430Comm::ReadCurrentState(std::vector<MotorState>& states) {
    bool comm_success = true;
    std::map<int, MotorState> real_states_map;

    // 1. 実機からのデータ取得
    if (isOpen && !realIds.empty()) {
        std::vector<uint8_t> targets(realIds.begin(), realIds.end());
        
        // XM430: Present Current(126) から 10 bytes (Current:2, Vel:4, Pos:4)
        const uint16_t read_len = 10; 
        auto tx_pkt = bus.MakeSyncReadPacket(Addr::PresentCurrent, read_len, targets);
        
        phy.FlushRx();
        if (phy.SendPacket(tx_pkt)) {
            size_t expected = (11 + read_len) * targets.size();
            std::vector<uint8_t> rx;

            int recv_len = phy.ReceivePacket(rx, expected);
            
            if (recv_len == static_cast<int>(expected)) {
                // 1. バイト数が完全に一致した場合のみパースを実行
                auto results = bus.ParseSyncReadPacket(rx, targets.size(), read_len);
                
                // 2. パース結果の数（CRCチェックOKなノード数）が期待数と一致するか確認
                if (results.size() == targets.size()) {
                    for (const auto& [id, data] : results) {
                        if (data.size() == read_len) {
                            int16_t curr_raw = (int16_t)(data[0] | (data[1] << 8));
                            int32_t vel_raw  = (int32_t)(data[2] | (data[3] << 8) | (data[4] << 16) | (data[5] << 24));
                            int32_t pos_raw  = (int32_t)(data[6] | (data[7] << 8) | (data[8] << 16) | (data[9] << 24));
                            
                            double inv = invertMap.count(id) ? invertMap.at(id) : 1.0;
                            
                            MotorState ms;
                            ms.PositionRad = PulseToRad(pos_raw) * inv;
                            ms.VelocityRadS = VelUnitToRads(vel_raw) * inv;
                            ms.CurrentA = CurrUnitToAmps(curr_raw) * inv;
                            ms.HardwareError = 0; // 基本一括Readに含まれないため0とする
                            
                            // XM430の10バイト読込にはTorqueEnableが含まれないため、
                            // 書き込み時に更新しているキャッシュから状態を引っ張ってくる
                            ms.TorqueEnable = (dummyHandler.ReadRegister(id, Addr::TorqueEnable).value_or(0) == 1);
                            
                            // 実機状態をローカルマップに保持
                            real_states_map[id] = ms;
                        } else {
                            // 万が一のデータ長不一致
                            std::cerr << "[Xm430Comm] Data length mismatch for ID: " << id << "\n";
                            comm_success = false;
                        }
                    }
                } else {
                    // CRCエラー等で正常にパースできなかったノードが存在する場合
                    std::cerr << "[Xm430Comm] SyncRead Parse Error: Expected " << targets.size() 
                                << " nodes, but successfully parsed " << results.size() << "\n";
                    comm_success = false;
                }
            } else if (recv_len > 0) {
                // 0より大きいが、期待するバイト数ではない場合（データ欠け）
                std::cerr << "[Xm430Comm] SyncRead Length Error: Expected " << expected 
                            << " bytes, but received " << recv_len << "\n";
                comm_success = false;
            }
        } else {
            // 返信なし (recv_len <= 0 またはタイムアウト)
            comm_success = false;
        }

    } else if (!isOpen) {
        // 送信失敗
        comm_success = false;
    }

    // 2. 出力用ベクタの構築 (全ID分を総括)
    states.clear();
    states.reserve(allIds.size());

    for (int id : allIds) {
        if (realIds.count(id)) {
            if (real_states_map.count(id)) {
                states.push_back(real_states_map[id]);
            } else {
                states.push_back(MotorState{}); // 受信失敗時のデフォルト値
            }
        } else {
            auto st_opt = dummyHandler.GetState(id);
            states.push_back(st_opt.value_or(MotorState{}));
        }
    }

    return comm_success;
}

bool Xm430Comm::WriteRegister(int id, int address, int length, int32_t data) {
    if (!isOpen) return false;

    if (realIds.count(id) == 0) {
        dummyHandler.WriteRegister(id, address, data);
        return true;
    } else {
        auto pkt = bus.MakeWritePacket(static_cast<uint8_t>(id), address, length, data);
        phy.FlushRx(); 
        
        if (!phy.SendPacket(pkt)) return false;

        const size_t status_pkt_size = 11;
        std::vector<uint8_t> rx;
        
        if (phy.ReceivePacket(rx, status_pkt_size) < static_cast<int>(status_pkt_size)) {
             return false;
        }

        bool success = (bus.ParseStatusPacket(rx) == 0);
        return success;
    }
}

std::optional<int32_t> Xm430Comm::ReadRegister(int id, int address, int length) {
    if (!isOpen) return std::nullopt;

    if (realIds.count(id) == 0) {
        return dummyHandler.ReadRegister(id, address).value_or(0);
    } else {
        auto pkt = bus.MakeReadPacket(static_cast<uint8_t>(id), address, length);
        phy.FlushRx();
        
        if (!phy.SendPacket(pkt)) return std::nullopt;

        size_t expected = 11 + length;
        std::vector<uint8_t> rx;
        
        if (phy.ReceivePacket(rx, expected) < static_cast<int>(expected)) {
             return std::nullopt;
        }

        auto data_bytes = bus.ParseReadPacket(rx, length);
        if (!data_bytes.empty()) {
            int32_t val = 0;
            for (int i = 0; i < length && i < static_cast<int>(data_bytes.size()); ++i) {
                val |= (data_bytes[i] << (8 * i));
            }
            return val;
        }
        return std::nullopt; 
    }
}

bool Xm430Comm::SyncWriteRegister(int address, int length, const std::map<int, int32_t>& data_map) {
    if (!isOpen) return false;

    std::map<int, std::vector<uint8_t>> real_map;

    for (const auto& [id, val] : data_map) {
        if (realIds.count(id) == 0) {
            dummyHandler.WriteRegister(id, address, val);
        } else {
            std::vector<uint8_t> bytes;
            for (int i = 0; i < length; ++i) {
                bytes.push_back((val >> (8 * i)) & 0xFF);
            }
            real_map[id] = bytes;
        }
    }

    if (!real_map.empty()) {
        auto pkt = bus.MakeSyncWritePacket(address, length, real_map);
        phy.SendPacket(pkt);
    }
    return true;
}

std::map<int, int32_t> Xm430Comm::SyncReadRegister(const std::vector<int>& ids, int address, int length) {
    std::map<int, int32_t> results;
    if (!isOpen) return results;

    std::vector<uint8_t> real_targets;
    for (int id : ids) {
        if (realIds.count(id)) {
            real_targets.push_back(id);
        } else {
            results[id] = dummyHandler.ReadRegister(id, address).value_or(0);
        }
    }

    if (!real_targets.empty()) {
        auto pkt = bus.MakeSyncReadPacket(address, length, real_targets);
        phy.FlushRx();
        
        if (phy.SendPacket(pkt)) {
            size_t per_motor = 11 + length; // ヘッダ11byte + データ長
            size_t total = per_motor * real_targets.size();
            std::vector<uint8_t> rx;
            
            int recv_len = phy.ReceivePacket(rx, total);
            
            if (recv_len == static_cast<int>(total)) {
                auto parsed = bus.ParseSyncReadPacket(rx, real_targets.size(), length);
                
                if (parsed.size() == real_targets.size()) {
                    for (const auto& [id, data] : parsed) {
                        if (static_cast<int>(data.size()) == length) {
                            int32_t val = 0;
                            for (int i = 0; i < length; ++i) {
                                val |= (data[i] << (8 * i));
                            }
                            results[id] = val;
                        } else {
                            std::cerr << "[Xm430Comm] SyncReadRegister: Data length mismatch for ID " << id << "\n";
                        }
                    }
                } else {
                    std::cerr << "[Xm430Comm] SyncReadRegister Parse Error: Expected " << real_targets.size() 
                              << " nodes, but successfully parsed " << parsed.size() << "\n";
                }
            } else if (recv_len > 0) {
                std::cerr << "[Xm430Comm] SyncReadRegister Length Error: Expected " << total 
                          << " bytes, but received " << recv_len << "\n";
            } else {
                // 無応答時 (ログ出力なし)
            }
        }
    }

    return results;
}

// --- Converters ---

int32_t Xm430Comm::RadToPulse(double rad) const {
    double pulse = (rad * (PulsePerRev / (2.0 * PI))) + CenterPulse;
    return static_cast<int32_t>(std::round(pulse));
}

double Xm430Comm::PulseToRad(int32_t pulse) const {
    return (static_cast<double>(pulse) - CenterPulse) * ((2.0 * PI) / PulsePerRev);
}

int32_t Xm430Comm::RadsToVelUnit(double rad_s) const {
    double rpm = rad_s * RadsToRpm;
    return static_cast<int32_t>(rpm / VelUnitRpm);
}

double Xm430Comm::VelUnitToRads(int32_t val) const {
    double rpm = static_cast<double>(val) * VelUnitRpm;
    return rpm * RpmToRads;
}

double Xm430Comm::CurrUnitToAmps(int16_t val) const {
    return static_cast<double>(val) * (CurrUnitMa / 1000.0);
}

} // namespace robot_control::mid::dynamixel::xm430