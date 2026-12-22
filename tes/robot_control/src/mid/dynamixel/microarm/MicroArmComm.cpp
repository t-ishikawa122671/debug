// =========================================================================
// Communication Implementation for MicroArm Module
// Revision: 0.1
// Based on: 【アクチュエータドライバFW】コントロールテーブル.csv
// =========================================================================

#include "mid/dynamixel/microarm/MicroArmComm.hpp"
#include "mid/dynamixel/microarm/MicroArmDef.hpp"
#include "app/ParameterManager.hpp"
#include <iostream>
#include <cmath>

namespace robot_control::mid::dynamixel::microarm {

using namespace robot_control::mid::dynamixel::microarm;
using namespace robot_control::mid::dynamixel::core;

// 内部ヘルパー: バイト配列からの数値復元
inline int32_t Extract32(const std::vector<uint8_t>& d, size_t idx) {
    return static_cast<int32_t>(d[idx] | (d[idx+1] << 8) | (d[idx+2] << 16) | (d[idx+3] << 24));
}

inline int16_t Extract16(const std::vector<uint8_t>& d, size_t idx) {
    return static_cast<int16_t>(d[idx] | (d[idx+1] << 8));
}

MicroArmComm::MicroArmComm(const std::vector<int>& all_ids, const std::vector<int>& real_ids)
    : allIds(all_ids), isOpen(false) 
{
    for (int id : real_ids) {
        realIds.insert(id);
    }
    // ダミーハンドラの初期化
    dummyHandler.Initialize(all_ids, real_ids);
}

MicroArmComm::~MicroArmComm() {
    ClosePort();
}

bool MicroArmComm::OpenPort() {
    if (isOpen) return true;

    if (!realIds.empty()) {
        if (!phy.Initialize(MmioSerial::UartPort::UART0, 2000000, 4)) {
            std::cerr << "[MicroArmComm] Failed to init PHY." << std::endl;
            return false;
        }
    }
    isOpen = true;
    return true;
}

void MicroArmComm::ClosePort() {
    phy.Finalize();
    isOpen = false;
}

bool MicroArmComm::IsOpen() const {
    return isOpen;
}

bool MicroArmComm::InitializeModules(bool& out_any_servo_on) {
    out_any_servo_on = false;

    // パラメータから反転設定を読み込む
    const auto& params = app::ParameterManager::Instance().GetRobotParams();
    std::cout << "[MicroArmComm] Invert Settings: ";
    for (size_t i = 0; i < allIds.size(); ++i) {
        int id = allIds[i];
        double factor = (i < 6 && params.j_inv[i] != 0) ? -1.0 : 1.0;
        invertMap[id] = factor;
        std::cout << factor << " ";
    }
    std::cout << std::endl;
    
    if (!isOpen) {
        std::cerr << "[MicroArmComm] Cannot initialize modules: Port not open." << std::endl;
        return false;
    }

    if (realIds.empty()) {
        std::cout << "[MicroArmComm] Simulation Mode (No physical motors to check)." << std::endl;
        return true;
    }

    bool all_comm_ok = true;
    int success_count = 0;

    for (int id : realIds) {
        // MicroArmは TorqueEnable ではなく ServoEnable
        auto res = ReadRegister(id, Addr::ServoEnable, 1);

        if (res.has_value()) {
            bool is_on = (res.value() == 1);
            std::cout << "  - ID " << id << ": Init OK (Servo: " << (is_on ? "ON" : "OFF") << ")" << std::endl;
            
            if (is_on) {
                out_any_servo_on = true;
            }
            success_count++;
        } else {
            std::cerr << "  - ID " << id << ": [Init FAILED] (No Response)" << std::endl;
            all_comm_ok = false;
        }
    }

    std::cout << "[MicroArmComm] Module Initialization Finished. Success: " 
              << success_count << "/" << realIds.size() << std::endl;

    return all_comm_ok;
}

bool MicroArmComm::SyncWriteTorque(const std::map<int, bool>& enables) {
    if (!isOpen) return false;

    // 実機送信用のデータマップ
    std::map<int, std::vector<uint8_t>> data_map;

    // 渡されたIDとサーボ指令値のペアを処理
    for (const auto& [id, enable] : enables) {
        uint8_t val = enable ? 1 : 0;

        // 実機・ダミー問わず、レジスタのキャッシュを更新しておく
        dummyHandler.WriteRegister(id, Addr::ServoEnable, val);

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
        auto pkt = bus.MakeSyncWritePacket(Addr::ServoEnable, 1, data_map);
        phy.SendPacket(pkt);
    }
    
    return true;
}

// =========================================================================
// SyncWriteControlCommands (Addr 100~124: 25 Bytes 一括送信)
// =========================================================================
bool MicroArmComm::SyncWriteControlCommands(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    std::map<int, std::vector<uint8_t>> real_data_map;

    for (const auto& [id, prof] : profiles) {
        // MicroArm内部変数でダミーか実機かを判定
        if (realIds.count(id) == 0) {
            // ダミーであれば添付のハンドラの処理をたたく
            dummyHandler.SimulateGoalProfile(id, prof);
        } else {
            // 実機であればパケット構築
            double inv = invertMap.count(id) ? invertMap.at(id) : 1.0;
            
            // --- 値の変換 (SI単位系 -> ドライバ内部単位) ---
            int32_t pos_pulse = RadToPulse(prof.PositionRad * inv);
            int32_t vel_pulse = static_cast<int32_t>(std::abs(RadsToVelUnit(prof.VelocityRadS))); 
            
            // 加速度の変換 (単位: 0.001 [rad/s^2])
            int32_t acc_pulse = std::abs(Rads2ToAccUnit(prof.AccelerationRadS2));
            int32_t max_acc_pulse = std::abs(Rads2ToAccUnit(prof.MaxAccelerationRadS2));
            
            // 電流の変換
            int16_t curr_pulse = AmpsToCurrUnit(prof.GoalCurrentA * inv);
            int16_t ff_curr_pulse = AmpsToCurrUnit(prof.FeedForwardCurrentA * inv);
            
            // 速度制限値の変換
            int32_t max_vel_pulse = RadsToVelUnit(prof.MaxVelocityRadS);

            // FF速度の変換 (符号付きのまま)
            int32_t ff_vel_pulse = RadsToVelUnit(prof.FeedForwardVelocityRadS * inv);

            // 25バイトのパケットデータ構築 (ゼロクリア初期化)
            std::vector<uint8_t> data(Addr::WriteBlockLength, 0);

            // [Offset 0] Manual Brake Control (1B)
            data[0] = prof.ManualBrakeControl;
            
            // [Offset 1] Servo Enable (1B)
            data[1] = prof.TorqueEnable ? 1 : 0;
            
            // [Offset 2] Goal Module Current (2B)
            data[2] = curr_pulse & 0xFF;
            data[3] = (curr_pulse >> 8) & 0xFF;

            // [Offset 4] Goal Module Velocity (4B)
            data[4] = vel_pulse & 0xFF;
            data[5] = (vel_pulse >> 8) & 0xFF;
            data[6] = (vel_pulse >> 16) & 0xFF;
            data[7] = (vel_pulse >> 24) & 0xFF;

            // [Offset 8] Profile Acceleration (4B)
            data[8] = max_acc_pulse & 0xFF;
            data[9] = (max_acc_pulse >> 8) & 0xFF;
            data[10] = (max_acc_pulse >> 16) & 0xFF;
            data[11] = (max_acc_pulse >> 24) & 0xFF;

            // [Offset 12] Profile Velocity (2B) //最大速度制限値を入力する
            // CSVにてProfile Velocityが2Byte指定のため、下位2Byteのみ格納
            data[12] = max_vel_pulse & 0xFF;
            data[13] = (max_vel_pulse >> 8) & 0xFF;

            // [Offset 14] Feed Forward Current (2B)
            data[14] = ff_curr_pulse & 0xFF;
            data[15] = (ff_curr_pulse >> 8) & 0xFF;

            // [Offset 16] Feed Forward Velocity (4B)
            data[16] = ff_vel_pulse & 0xFF;
            data[17] = (ff_vel_pulse >> 8) & 0xFF;
            data[18] = (ff_vel_pulse >> 16) & 0xFF;
            data[19] = (ff_vel_pulse >> 24) & 0xFF;

            // [Offset 20] Goal Module Position (4B)
            data[20] = pos_pulse & 0xFF;
            data[21] = (pos_pulse >> 8) & 0xFF;
            data[22] = (pos_pulse >> 16) & 0xFF;
            data[23] = (pos_pulse >> 24) & 0xFF;

            // [Offset 24] Backlash Control (1B)
            data[24] = prof.BacklashControl;

            real_data_map[id] = data;
        }
    }

    if (!real_data_map.empty()) {
        auto pkt = bus.MakeSyncWritePacket(Addr::WriteBlockStart, Addr::WriteBlockLength, real_data_map);
        if (!phy.SendPacket(pkt)) return false; 
    }
    
    return true;
}

// =========================================================================
// SyncWriteGoalPosition (Module Target Position: 4 Bytes のみ送信)
// =========================================================================
bool MicroArmComm::SyncWriteGoalPosition(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    std::map<int, std::vector<uint8_t>> real_data_map;

    for (const auto& [id, prof] : profiles) {
        // MicroArm内部変数でダミーか実機かを判定
        if (realIds.count(id) == 0) {
            // ダミーであれば添付のハンドラの処理をたたく
            dummyHandler.SimulateGoalProfile(id, prof);
        } else {
            // 実機であればパケット構築
            double inv = invertMap.count(id) ? invertMap.at(id) : 1.0;
            
            // --- 値の変換 (SI単位系 -> ドライバ内部単位) ---
            int32_t pos_pulse = RadToPulse(prof.PositionRad * inv);

            // 4バイトのパケットデータ構築
            std::vector<uint8_t> data(4, 0);

            // [Offset 0-3] Goal Module Position (4B)
            data[0] = pos_pulse & 0xFF;
            data[1] = (pos_pulse >> 8) & 0xFF;
            data[2] = (pos_pulse >> 16) & 0xFF;
            data[3] = (pos_pulse >> 24) & 0xFF;

            real_data_map[id] = data;
        }
    }

    if (!real_data_map.empty()) {
        // Goal Module Position (アドレスは環境に合わせて確認してください) に対して4バイトのSyncWriteを実行
        auto pkt = bus.MakeSyncWritePacket(Addr::GoalModulePosition, 4, real_data_map);
        if (!phy.SendPacket(pkt)) return false; 
    }
    
    return true;
}

// =========================================================================
// ReadCurrentState (Addr 227~275: 52 Bytes 一括読込)
// =========================================================================
bool MicroArmComm::ReadCurrentState(std::vector<MotorState>& states) {
    bool comm_success = true;
    
    // 実機から読み取った状態を一時保持するマップ
    std::map<int, MotorState> real_states_map;

    if (isOpen && !realIds.empty()) {
        std::vector<uint8_t> targets(realIds.begin(), realIds.end());
        
        // 227番地から52バイト (13項目 × 4Bytes) 一括読み出し
        auto tx_pkt = bus.MakeSyncReadPacket(Addr::ReadBlockStart, Addr::ReadBlockLength, targets);
        
        phy.FlushRx();
        if (phy.SendPacket(tx_pkt)) {
            size_t expected = (11 + Addr::ReadBlockLength) * targets.size();
            std::vector<uint8_t> rx;
            
            int recv_len = phy.ReceivePacket(rx, expected);
            
            if (recv_len == static_cast<int>(expected)) {
                // 1. バイト数が完全に一致した場合のみパースを実行
                auto results = bus.ParseSyncReadPacket(rx, targets.size(), Addr::ReadBlockLength);
                
                // 2. パース結果の数（CRCチェックOKなノード数）が期待数と一致するか確認
                if (results.size() == targets.size()) {
                    for (const auto& [id, data] : results) {
                        if (data.size() == Addr::ReadBlockLength) {
                            
                            // --- 4バイトずつデータを抽出 ---
                            int32_t raw_pos        = Extract32(data, 0);  // 227: Position
                            int32_t raw_vel        = Extract32(data, 4);  // 231: Velocity
                            int32_t raw_curr       = Extract32(data, 8);  // 235: Current
                            uint32_t raw_moving    = Extract32(data, 12); // 239: Module Moving
                            uint32_t raw_mov_stat  = Extract32(data, 16); // 243: Moving Status
                            uint32_t raw_err_stat  = Extract32(data, 20); // 247: Error Status
                            uint32_t raw_trq_det   = Extract32(data, 24); // 251: Torque Detection
                            int32_t raw_volt       = Extract32(data, 28); // 255: Input Voltage
                            int32_t raw_temp       = Extract32(data, 32); // 259: Temperature
                            int32_t raw_cpu_temp   = Extract32(data, 36); // 263: CPU Temperature
                            int32_t raw_traj_vel   = Extract32(data, 40); // 267: Velocity Trajectory
                            int32_t raw_traj_pos   = Extract32(data, 44); // 271: Position Trajectory
                            int32_t raw_pwm        = Extract32(data, 48); // 275: PWM

                            // --- 物理単位への変換と構造体への格納 ---
                            MotorState ms;
                            double inv = invertMap.at(id);

                            // 基本情報
                            ms.PositionRad  = PulseToRad(raw_pos) * inv;
                            ms.VelocityRadS = VelUnitToRads(raw_vel) * inv;
                            // 電流は下位16bitを符号付として扱う
                            ms.CurrentA     = CurrUnitToAmps(static_cast<int16_t>(raw_curr & 0xFFFF)) * inv;

                            // ステータス・エラー (ビットフラグ解析)
                            ms.HardwareError = raw_err_stat;
                            ms.MovingStatus  = raw_mov_stat;
                            
                            // --- Moving Status 詳細フラグの抽出 ---
                            ms.InPosition           = (raw_mov_stat & StatusBit::MovingStat_InPosition) != 0;
                            ms.ProfileOngoing       = (raw_mov_stat & StatusBit::MovingStat_ProfileOngoing) != 0;
                            ms.MainMotorServoOn     = (raw_mov_stat & StatusBit::MovingStat_ServoOn) != 0;
                            ms.IsFollowingError     = (raw_mov_stat & StatusBit::MovingStat_FollowingError) != 0;
                            ms.VelocityProfile      = (raw_mov_stat & StatusBit::MovingStat_ProfileMask) >> 4;
                            ms.IsPositionCorrecting = (raw_mov_stat & StatusBit::MovingStat_PosCorrecting) != 0;
                            ms.IsBrakeReleased      = (raw_mov_stat & StatusBit::MovingStat_BrakeReleased) != 0;

                            // --- 基本ステータスへの共通マッピング ---
                            // 既存ロジックとの互換性のため、代表的なビットを基本変数に反映
                            ms.TorqueEnable = ms.MainMotorServoOn;
                            ms.IsMoving     = (raw_moving & StatusBit::Moving_IsMoving) != 0;

                            // 拡張環境情報 (単位変換)
                            ms.InputVoltage    = static_cast<double>(raw_volt) * 0.01; // 0.01V unit
                            ms.Temperature     = static_cast<double>(raw_temp);       // 1degC unit
                            ms.CpuTemperature  = static_cast<double>(raw_cpu_temp);

                            // 内部軌道情報
                            ms.TrajectoryPositionRad  = PulseToRad(raw_traj_pos) * inv;
                            ms.TrajectoryVelocityRadS = VelUnitToRads(raw_traj_vel) * inv;

                            // その他
                            ms.PwmDuty         = PwmUnitToPercent(static_cast<int16_t>(raw_pwm & 0xFFFF));
                            ms.TorqueDetection = raw_trq_det;
                            
                            // 直接ローカルマップに保存
                            real_states_map[id] = ms;
                        } else {
                            std::cerr << "[MicroArmComm] Data length mismatch for ID: " << id << "\n";
                            comm_success = false;
                        }
                    }
                } else {
                    // CRCエラー等で正常にパースできなかったノードが存在する場合
                    std::cerr << "[MicroArmComm] SyncRead Parse Error: Expected " << targets.size() 
                              << " nodes, but successfully parsed " << results.size() << "\n";
                    comm_success = false;
                }
            } else if (recv_len > 0) {
                // 0より大きいが、期待するバイト数ではない場合（データ欠け）
                std::cerr << "[MicroArmComm] SyncRead Length Error: Expected " << expected 
                          << " bytes, but received " << recv_len << "\n";
                comm_success = false;
            } else {
                // 返信なし (recv_len <= 0 またはタイムアウト) はログを出さずにエラー扱い
                comm_success = false;
            }
        } else {
            // 送信失敗
            comm_success = false;
        }
    } else if (!isOpen) {
        comm_success = false;
    }

    // --- 最終的な状態配列(states)の構築 ---
    states.clear();
    states.reserve(allIds.size());

    for (int id : allIds) {
        if (realIds.count(id)) {
            if (real_states_map.count(id)) {
                states.push_back(real_states_map[id]);
            } else {
                states.push_back(MotorState{}); // 取得失敗時
                comm_success = false;           // 1軸でも欠損なら確実に失敗扱いにする
            }
        } else {
            // ダミーの場合：ハンドラからシミュレーション結果をもらってくる
            auto st_opt = dummyHandler.GetState(id);
            states.push_back(st_opt.value_or(MotorState{}));
        }
    }

    return comm_success;
}

// === 以下、レジスタの単体Read/Write関数 ===

bool MicroArmComm::WriteRegister(int id, int address, int length, int32_t data) {
    if (!isOpen) return false;

    if (realIds.count(id) == 0) {
        // ダミーの場合はハンドラのダミーメモリへ書き込み
        dummyHandler.WriteRegister(id, address, data);
        return true;
    } else {
        // 実機の場合はパケット送信
        auto pkt = bus.MakeWritePacket(static_cast<uint8_t>(id), address, length, data);
        phy.FlushRx(); 
        if (!phy.SendPacket(pkt)) return false;

        const size_t status_pkt_size = 11;
        std::vector<uint8_t> rx;
        if (phy.ReceivePacket(rx, status_pkt_size) < static_cast<int>(status_pkt_size)) return false;

        bool success = (bus.ParseStatusPacket(rx) == 0);
        return success;
    }
}

std::optional<int32_t> MicroArmComm::ReadRegister(int id, int address, int length) {
    if (!isOpen) return std::nullopt;

    if (realIds.count(id) == 0) {
        // ダミーの場合はハンドラのダミーメモリから読み出し
        return dummyHandler.ReadRegister(id, address).value_or(0);
    } else {
        // 実機の場合はパケット送信
        auto pkt = bus.MakeReadPacket(static_cast<uint8_t>(id), address, length);
        phy.FlushRx();
        if (!phy.SendPacket(pkt)) return std::nullopt;

        size_t expected = 11 + length;
        std::vector<uint8_t> rx;
        if (phy.ReceivePacket(rx, expected) < static_cast<int>(expected)) return std::nullopt;

        auto data_bytes = bus.ParseReadPacket(rx, length);
        //注意:戻り値4Byte以上は未対応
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

bool MicroArmComm::SyncWriteRegister(int address, int length, const std::map<int, int32_t>& data_map) {
    if (!isOpen) return false;
    
    std::map<int, std::vector<uint8_t>> real_map;

    for (const auto& [id, val] : data_map) {
        if (realIds.count(id) == 0) {
            // ダミーの場合はハンドラへ書き込み
            dummyHandler.WriteRegister(id, address, val);
        } else {
            // 実機の場合は送信データを構築し、キャッシュも更新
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

std::map<int, int32_t> MicroArmComm::SyncReadRegister(const std::vector<int>& ids, int address, int length) {
    std::map<int, int32_t> results;
    if (!isOpen) return results;

    std::vector<uint8_t> real_targets;
    for (int id : ids) {
        if (realIds.count(id)) {
            real_targets.push_back(id);
        } else {
            // ダミーの場合はハンドラから読み出して結果に詰めておく
            results[id] = dummyHandler.ReadRegister(id, address).value_or(0);
        }
    }

    if (!real_targets.empty()) {
        auto pkt = bus.MakeSyncReadPacket(address, length, real_targets);
        phy.FlushRx();
        
        if (phy.SendPacket(pkt)) {
            size_t per_motor = 11 + length; // ※ヘッダ等のオーバーヘッドは11
            size_t total = per_motor * real_targets.size();
            std::vector<uint8_t> rx;
            
            int recv_len = phy.ReceivePacket(rx, total);
            
            if (recv_len == static_cast<int>(total)) {
                // 受信長が期待値と完全一致した場合のみパース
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
                            std::cerr << "[MicroArmComm] SyncReadRegister: Data length mismatch for ID " << id << "\n";
                        }
                    }
                } else {
                    std::cerr << "[MicroArmComm] SyncReadRegister Parse Error: Expected " << real_targets.size() 
                              << " nodes, but successfully parsed " << parsed.size() << "\n";
                }
            } else if (recv_len > 0) {
                // 欠損発生時
                std::cerr << "[MicroArmComm] SyncReadRegister Length Error: Expected " << total 
                          << " bytes, but received " << recv_len << "\n";
            } else {
                // 無応答時 (ログ出力なし)
            }
        }
    }

    return results;
}

// === Converters ===

int32_t MicroArmComm::RadToPulse(double rad) const {
    // 位置の分解能: 1周(2*PI rad) = 2^26パルス (67,108,864)
    constexpr double PULSE_PER_RAD = 67108864.0 / (2.0 * PI);
    
    // radをpulseに変換 (最近接整数へ丸め)
    int64_t raw_pulse = static_cast<int64_t>(std::round(rad * PULSE_PER_RAD));
    
    // 26bitの範囲 (-33,554,432 ~ 33,554,431) にラップアラウンドさせる
    // 下位26bitだけを取り出す (0x3FFFFFF は26個の1)
    int32_t wrapped_pulse = static_cast<int32_t>(raw_pulse & 0x3FFFFFF);
    
    // 26bitの符号ビット(25ビット目、0x2000000)が立っているなら、
    // 32bit変数の上位を1で埋めて符号拡張する (0xFC000000)
    if (wrapped_pulse & 0x2000000) {
        wrapped_pulse |= 0xFC000000;
    }
    
    return wrapped_pulse;
}

double MicroArmComm::PulseToRad(int32_t pulse) const {
    // 念のため、パルス値が26bitを超えていた場合（ノイズ等）に備えて26bit符号拡張で正規化
    pulse &= 0x3FFFFFF;
    if (pulse & 0x2000000) {
        pulse |= 0xFC000000;
    }
    
    constexpr double RAD_PER_PULSE = (2.0 * PI) / 67108864.0;
    return static_cast<double>(pulse) * RAD_PER_PULSE;
}

int32_t MicroArmComm::RadsToVelUnit(double rad_s) const {
    // 速度の単位: 0.001 [rad/s]
    return static_cast<int32_t>(std::round(rad_s / 0.001));
}

double MicroArmComm::VelUnitToRads(int32_t val) const {
    // 速度の単位: 0.001 [rad/s]
    return static_cast<double>(val) * 0.001;
}

int16_t MicroArmComm::AmpsToCurrUnit(double amps) const {
    // 電流値の単位: 0.001 [A]
    return static_cast<int16_t>(std::round(amps / 0.001));
}

double MicroArmComm::CurrUnitToAmps(int16_t val) const {
    // 電流値の単位: 0.001 [A]
    return static_cast<double>(val) * 0.001;
}

int16_t MicroArmComm::PercentToPwmUnit(double percent) const {
    // PWMの単位: 0.033 [%]
    return static_cast<int16_t>(std::round(percent / 0.033));
}

double MicroArmComm::PwmUnitToPercent(int16_t val) const {
    // PWMの単位: 0.033 [%]
    return static_cast<double>(val) * 0.033;
}

int32_t MicroArmComm::Rads2ToAccUnit(double rad_s2) const {
    // 加速度の単位: 0.001 [rad/s^2]
    return static_cast<int32_t>(std::round(rad_s2 / 0.001));
}

double MicroArmComm::AccUnitToRads2(int32_t val) const {
    // 加速度の単位: 0.001 [rad/s^2]
    return static_cast<double>(val) * 0.001;
}

} // namespace robot_control::mid::dynamixel::microarm