#ifndef COMMON_TYPES_HPP
#define COMMON_TYPES_HPP

#include <cstdint>
#include <array>
#include <cmath>
#include <vector>
#include <string>
#include <iostream>

#include "CommandCommon.hpp"

namespace robot_control {

// =========================================================
// コンパイルスイッチ・設定
// =========================================================

// デフォルトのジャークレス軌道(S字)ではなく、従来の台形制御を使用する場合は以下のコメントを外す
// #define USE_TRAPEZOIDAL_PROFILE

// 各種エラーになったときにサーボONのままにするか。Dynamixelアームのようにブレーキがないアームで使用する
// #define KEEP_SERVO_ON_IN_ERROR

// Converterの計算時にクオータニオンで計算するかどうか
#define USE_ROBUST_AXIS_ANGLE

// 通常の目標位置到達判定を強制的に偏差計算で行うか
#define IN_POSITION_DEVIATION_CHECK

// 高精度目標位置到達判定を強制的に偏差計算で行うか
#define HP_IN_POSITION_DEVIATION_CHECK

// --- バージョン管理 ---
// XX.YY.ZZ 形式 (各2桁の数字)
// XX: Product, YY: Major, ZZ: Minor
constexpr const char* SOFTWARE_REV = "00.00.03";
// 開発内部切り分け用ビルドバージョン (整数)
constexpr int SOFTWARE_BUILD_VER = 9;

// --- 定数定義 ---
constexpr int JOINT_NUM_RC = 6;
constexpr double PI = 3.14159265358979323846;
constexpr double DEG_TO_RAD = PI / 180.0;
constexpr double RAD_TO_DEG = 180.0 / PI;
constexpr double MM_TO_M = 1.0 / 1000.0;
constexpr double M_TO_MM = 1000.0;

// 制御周期 [ms] -> [s]
constexpr double CONTROL_CYCLE_MS = 5.0;
constexpr double CONTROL_CYCLE_S = CONTROL_CYCLE_MS / 1000.0;

// モーターID (仕様書/Python準拠)
constexpr std::array<uint8_t, JOINT_NUM_RC> MOTOR_IDS = {1, 2, 3, 4, 5, 6};

// --- 動作制御用定数 ---
// JOGインチング操作時の専用加速時間 [s]
constexpr double JOG_INCHING_ACC_TIME_S = 0.1;

// Dynamixel変換係数 (XM430-W350想定)
constexpr double DXL_PULSE_PER_ROTATION = 4096.0;
constexpr double DXL_VEL_FACTOR = 0.229;     // [rev/min] per unit
constexpr double DXL_ACC_FACTOR = 214.577;   // [rev/min^2] per unit

// 目標速度のリミット判定割合
constexpr double SPEED_LIMIT_RATIO = 1.1;    // 110%を想定

// --- 共通データ型 ---
using JointVector = std::array<double, JOINT_NUM_RC>; // [rad] or [rad/s] or [rad/s^2]
using TcpPose = std::array<double, 6>;             // X, Y, Z, A, B, C [m, rad]
using Vector3 = std::array<double, 3>;

// 使用するアクチュエータモジュールの定義
enum class TargetModule {
    MicroArm,
    Dynamixel
};

// 通信バックエンドの定義 (どのアクチュエータかを示す TargetModule とは独立)
enum class CommBackend {
    Hardware,   // 実機 (UART) / ダミー
    Gazebo      // Gazebo シミュレーション (共有メモリ経由)
};

// メカニカルモデルの定義
enum class MechanicalModel {
    MicroArm,
    DynamixelArm
};

// 制御モード定義 (共有メモリの値と対応)
enum class ControlMode : int16_t {
    NONE = 0,
    POSITION_CONTROL = 1,
    // 必要に応じて追加
};

// 姿勢・多回転指定フラグ
struct PoseFlags {
    uint8_t shoulder = 2; // 0:前(Front), 1:後(Back), 2:未定(近接解)
    uint8_t elbow = 2;    // 0:Up, 1:Down, 2:未定(近接解)
    uint8_t wrist = 2;    // 0:NonFlip, 1:Flip, 2:未定(近接解)
    std::array<int8_t, 6> multi_turn = {2, 2, 2, 2, 2, 2}; // -1:<-180, 0:-180~180, 1:>=180, 2:未定(近接解)
};

// 各アクチュエータの個別詳細状態をまとめた構造体
struct ActuatorStatus {
    // --- 基本フラグ ---
    std::array<bool, JOINT_NUM_RC> IsMoving = {false};     // Movingと同期
    std::array<bool, JOINT_NUM_RC> InPosition = {false};   // Module In-Position (bit0) と同期
    std::array<bool, JOINT_NUM_RC> ServoOnStates = {false}; // メインモータサーボON (bit2) と同期
    std::array<uint32_t, JOINT_NUM_RC> MovingStatuses = {0}; 

    // --- MicroArm MovingStatus 詳細ビット群 ---
    std::array<bool, JOINT_NUM_RC> ProfileOngoings = {false};    // bit 1: 指令動作中
    std::array<bool, JOINT_NUM_RC> FollowingErrors = {false};    // bit 3: 追従誤差異常
    std::array<uint8_t, JOINT_NUM_RC> VelocityProfiles = {0};    // bit 4-5: プロファイル種別(台形/長方形/ステップ)
    std::array<bool, JOINT_NUM_RC> PositionCorrectings = {false}; // bit 6: 高精度位置合わせ補正実行中
    std::array<bool, JOINT_NUM_RC> BrakeReleasedStates = {false}; // bit 7: ブレーキ解除中
    
    std::array<double, JOINT_NUM_RC> InputVoltages = {0.0};
    std::array<double, JOINT_NUM_RC> Temperatures = {0.0};
    std::array<double, JOINT_NUM_RC> CpuTemperatures = {0.0};

    JointVector TrajectoryAngles = {0}; // 内部生成軌道 現在位置 [rad]
    JointVector TrajectoryVels = {0};   // 内部生成軌道 現在速度 [rad/s]
    
    // MicroArmの4バイトエラー情報を保持するため uint32_t を推奨
    std::array<uint32_t, JOINT_NUM_RC> AxisErrors = {0};

    // PWMやトルク検出値もここへ集約
    std::array<double, JOINT_NUM_RC> PwmDuties = {0.0};
    std::array<uint32_t, JOINT_NUM_RC> TorqueDetections = {0};
};

// ロボットの現在の物理状態（センサ値・フィードバック値）
struct RobotCurrentState {
    JointVector Angles = {0};      // 現在の関節角度 [rad]
    JointVector Vels = {0};        // 現在の関節速度 [rad/s]
    JointVector Currents = {0};    // 現在のモータ電流 [A]
    TcpPose TcpPos = {0};          // 現在の手先位置

    JointVector NextAngles = {0};
    JointVector NextVels = {0};
    TcpPose NextTcpPos = {0};
    
    // 追加: 姿勢フラグ
    PoseFlags CurrentPoseFlags;    // 現在の姿勢フラグ (FK結果)
    PoseFlags NextPoseFlags;       // 次周期の姿勢フラグ (FK結果)

    // 全体的なサーボ状態
    bool ServoOn = false;          // 全軸ON (論理積)
    bool PartialServoOn = false;   // 一部のみON (ServoOnと排他)
    
    bool IsAutoMode = false;
    bool IsErrorActive = false;
    bool IsParamError = false;

    // アクチュエータ詳細状態への参照
    ActuatorStatus Actuator;
};

// 軌道の物理的な状態（フェーズ）
enum class MotionPhase {
    INIT,           // 計算完了・待機
    ACCELERATING,   // 加速中
    CRUISING,       // 等速・巡航中
    DECELERATING,   // 減速中
    FINISHED,        // 到達・完了
    ERROR           // 計算エラー（IK失敗など）による継続不可
};

// 上位へ報告するための総合ステータス
struct MotionStatus {
    MotionPhase primary_phase = MotionPhase::INIT;  // メイン軌道のフェーズ
    bool is_blending = false;                       // 内回り(CP)のブレンド期間中か
    int current_segment_index = 0;                  // 現在の経由点インデックス (CP用)
    MotionPhase secondary_phase = MotionPhase::INIT;// ブレンド中の次軌道のフェーズ (CP用)
    bool is_finished = false;                       // 軌道計算が終端に達したかどうかのフラグ
};

enum class CmdTransmitType : int {
    NORMAL = 0,
    SIMPLE = 1
};

// =========================================================
// 汎用ヘルスモニター (状態変化時のエッジトリガーログ出力)
// =========================================================
class HealthMonitor {
public:
    /**
     * @brief コンストラクタ
     * @param module_name ログのプレフィックス (例: "Comm", "Executor")
     * @param action_name エラー時に表示するアクション名 (例: "ReadCurrentState", "IK Calculation")
     */
    HealthMonitor(const std::string& module_name, const std::string& action_name)
        : moduleName_(module_name), actionName_(action_name) {}

    void Update(bool success) {
        if (success) {
            // --- 復帰判定 (失敗 -> 成功) ---
            if (!isHealthy_) {
                std::cout << "[" << moduleName_ << "] Recovery: " << actionName_ 
                          << " succeeded. (Fail duration: " 
                          << consecutiveFailCount_ << " cycles)\n";
                isHealthy_ = true;
                consecutiveFailCount_ = 0;
            }
        } else {
            // --- エラー判定 (成功 -> 失敗) ---
            consecutiveFailCount_++;
            
            if (isHealthy_) {
                std::cerr << "[" << moduleName_ << "] Error: " << actionName_ 
                          << " failed!\n";
                isHealthy_ = false;
            }
            // else: 既に失敗状態ならログを出さない (サイレント)
        }
    }

    bool IsHealthy() const { return isHealthy_; }
    int GetFailCount() const { return consecutiveFailCount_; }

private:
    std::string moduleName_;
    std::string actionName_;
    bool isHealthy_ = true;
    int consecutiveFailCount_ = 0;
};

} // namespace robot_control

#endif // COMMON_TYPES_HPP