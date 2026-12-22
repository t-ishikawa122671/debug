#ifndef MID_IDYNAMIXEL_COMM_HPP
#define MID_IDYNAMIXEL_COMM_HPP

#include "common_types.hpp"
#include <map>
#include <vector>
#include <optional>

namespace robot_control::mid {

/**
 * @brief モーターへの指令値（SI単位系）
 * ミドルウェア層でDynamixel内部値へ変換される
 */
struct MotorProfile {
    double PositionRad = 0.0;    // [rad]
    double VelocityRadS = 0.0;   // [rad/s]
    double AccelerationRadS2 = 0.0; // [rad/s^2]
    bool TorqueEnable = false;
    // --- MicroArm 拡張指令値 ---
    double GoalCurrentA = 0.0;            // 目標モジュール電流 [A]
    double FeedForwardCurrentA = 0.0;     // フィードフォワード電流 [A]
    double FeedForwardVelocityRadS = 0.0; // フィードフォワード速度 [rad/s]
    uint8_t ManualBrakeControl = 0;       // 手動ブレーキ制御 (0:Auto など)
    uint8_t BacklashControl = 0;          // バックラッシュ制御
    // --- 速度・加速度制限値
    double MaxVelocityRadS = 0.0;         // [rad/s]
    double MaxAccelerationRadS2 = 0.0;   //  [rad/s^2]
};

/**
 * @brief モーターの現在の物理状態をまとめた構造体
 */
struct MotorState {
    // --- 基本ステータス (全ドライバ共通) ---
    double PositionRad = 0.0;       // 現在位置 [rad]
    double VelocityRadS = 0.0;      // 現在速度 [rad/s]
    double CurrentA = 0.0;          // 現在電流 [A]
    bool TorqueEnable = false;      // トルクON状態
    uint32_t HardwareError = 0;     // HWエラーコード (0=正常)

    uint32_t MovingStatus = 0;      // 動作ステータスレジスタ (生データ)

    // --- 拡張ステータス (MicroArm等で追加取得) ---
    bool IsMoving = false;          // 動作中フラグ 
    bool InPosition = false;        // bit 0:到達完了フラグ
    bool ProfileOngoing = false;    // bit 1: Profile Ongoing (指令動作中)
    bool MainMotorServoOn = false;  // bit 2: メインモータサーボON
    bool IsFollowingError = false;  // bit 3: Following Error
    uint8_t VelocityProfile = 0;    // bit 4-5: 速度プロファイル (3:台形, 1:長方形, 0:ステップ)
    bool IsPositionCorrecting = false;// bit 6: 位置補正実行中
    bool IsBrakeReleased = false;   // bit 7: ブレーキ解除中
    
    double InputVoltage = 0.0;      // 現在入力電圧 [V]
    double Temperature = 0.0;       // モーター/基板温度 [℃]
    double CpuTemperature = 0.0;    // CPU温度 [℃]

    double TrajectoryPositionRad = 0.0; // 内部生成軌道 現在位置 [rad]
    double TrajectoryVelocityRadS = 0.0;// 内部生成軌道 現在速度 [rad/s]
    
    double PwmDuty = 0.0;           // 現在PWMデューティ比 [%] または生値
    uint32_t TorqueDetection = 0;   // トルク検出レジスタ (生データ)
};

/**
 * @brief Dynamixel通信の抽象インターフェース
 */
class IDynamixelComm {
public:
    virtual ~IDynamixelComm() = default;

    // --- 通信接続管理 ---
    virtual bool OpenPort() = 0;
    virtual void ClosePort() = 0;
    virtual bool IsOpen() const = 0;

    // モジュール初期化・接続チェック
    virtual bool InitializeModules(bool& out_any_servo_on) = 0;

    // --- 制御指令 (Sync Write) ---
    virtual bool SyncWriteTorque(const std::map<int, bool>& enables) = 0;
    virtual bool SyncWriteControlCommands(const std::map<int, MotorProfile>& profiles) = 0;
    virtual bool SyncWriteGoalPosition(const std::map<int, MotorProfile>& profiles) = 0;

    // --- 状態取得 (Sync Read) ---
    virtual bool ReadCurrentState(std::vector<MotorState>& states) = 0;
    
    // --- 汎用レジスタアクセス ---
    virtual bool WriteRegister(int id, int address, int length, int32_t data) = 0;
    virtual std::optional<int32_t> ReadRegister(int id, int address, int length) = 0;
    virtual bool SyncWriteRegister(int address, int length, const std::map<int, int32_t>& data_map) = 0;
    virtual std::map<int, int32_t> SyncReadRegister(const std::vector<int>& ids, int address, int length) = 0;
};

} // namespace robot_control::mid

#endif // MID_IDYNAMIXEL_COMM_HPP