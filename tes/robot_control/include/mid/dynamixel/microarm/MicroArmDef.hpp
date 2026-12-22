// =========================================================================
// Control Table Definition for MicroArm Module
// Revision: 0.1
// Based on: 【アクチュエータドライバFW】コントロールテーブル.csv
// =========================================================================

#ifndef MID_DYNAMIXEL_MICROARM_DEF_HPP
#define MID_DYNAMIXEL_MICROARM_DEF_HPP

#include <cstdint>

namespace robot_control::mid::dynamixel::microarm {

// --- MicroArm Control Table Addresses ---
namespace Addr {
    // EEPROM Area
    constexpr uint16_t ModelNumber                         = 0  ; // 2 bytes
    constexpr uint16_t ProductNumber                       = 2  ; // 1 bytes
    constexpr uint16_t MajorNumber                         = 3  ; // 1 bytes
    constexpr uint16_t MinorNumber                         = 4  ; // 1 bytes
    constexpr uint16_t Id                                  = 5  ; // 1 bytes
    constexpr uint16_t Baudrate                            = 6  ; // 1 bytes
    constexpr uint16_t ReturnDelayTime                     = 7  ; // 1 bytes
    constexpr uint16_t SecondaryShadowId                   = 8  ; // 1 bytes
    constexpr uint16_t ProtocolVersion                     = 9  ; // 1 bytes
    constexpr uint16_t HomingOffset                        = 10 ; // 4 bytes
    constexpr uint16_t MovingThreshold                     = 14 ; // 4 bytes
    constexpr uint16_t TemperatureLimit                    = 18 ; // 1 bytes
    constexpr uint16_t MaxVoltageLimit                     = 19 ; // 2 bytes
    constexpr uint16_t MinVoltageLimit                     = 21 ; // 2 bytes
    constexpr uint16_t MainPwmLimit                        = 23 ; // 2 bytes
    constexpr uint16_t ModuleCurrentLimit                  = 25 ; // 2 bytes
    constexpr uint16_t ModuleVelocityLimit                 = 27 ; // 4 bytes
    constexpr uint16_t MaxModulePositionLimit              = 31 ; // 4 bytes
    constexpr uint16_t MinModulePositionLimit              = 35 ; // 4 bytes
    constexpr uint16_t MainMotorFollowingErrorThreshold    = 39 ; // 2 bytes
    constexpr uint16_t ModuleInPositionThreshold           = 41 ; // 2 bytes
    constexpr uint16_t ModuleOvertorqueThreshold           = 43 ; // 2 bytes
    constexpr uint16_t TorqueDetectThreshold               = 45 ; // 1 bytes
    constexpr uint16_t TorqueDetectCount                   = 46 ; // 2 bytes
    constexpr uint16_t MainVelocityIGain                   = 48 ; // 2 bytes
    constexpr uint16_t MainVelocityPGain                   = 50 ; // 2 bytes
    constexpr uint16_t MainPositionPGain                   = 52 ; // 2 bytes
    constexpr uint16_t MainFeedforwardVelocityGain         = 54 ; // 2 bytes

    // RAM Area
    constexpr uint16_t ModuleMoving                        = 56 ; // 1 bytes
    constexpr uint16_t MovingStatus                        = 57 ; // 2 bytes
    constexpr uint16_t ErrorStatus                         = 59 ; // 2 bytes
    constexpr uint16_t PresentMainPwm                      = 61 ; // 2 bytes
    constexpr uint16_t PresentModuleCurrent                = 63 ; // 2 bytes
    constexpr uint16_t PresentModuleVelocity               = 65 ; // 4 bytes
    constexpr uint16_t PresentModulePosition               = 69 ; // 4 bytes
    constexpr uint16_t PresentMainVelocityTrajectory       = 73 ; // 4 bytes
    constexpr uint16_t PresentMainPositionTrajectory       = 77 ; // 4 bytes
    constexpr uint16_t PresentInputVoltage                 = 81 ; // 2 bytes
    constexpr uint16_t PresentTemperature                  = 83 ; // 1 bytes
    constexpr uint16_t PresentCpuTemperature               = 84 ; // 1 bytes
    constexpr uint16_t RegisteredInstruction               = 85 ; // 1 bytes
    constexpr uint16_t TorqueDetection                     = 86 ; // 1 bytes
    constexpr uint16_t TorqueDetectReset                   = 87 ; // 1 bytes
    constexpr uint16_t DriveMode                           = 88 ; // 1 bytes
    constexpr uint16_t OperatingMode                       = 89 ; // 1 bytes
    constexpr uint16_t Shutdown                            = 90 ; // 1 bytes
    constexpr uint16_t BusWatchdog                         = 91 ; // 1 bytes
    constexpr uint16_t InterpSettingTime                   = 92 ; // 1 bytes
    constexpr uint16_t DobSetting                          = 93 ; // 1 bytes
    constexpr uint16_t MainMotorInitialMode                = 94 ; // 1 bytes
    constexpr uint16_t MainMotorPolePosition               = 95 ; // 4 bytes
    constexpr uint16_t FlashSave                           = 99 ; // 1 bytes

    // --- Write Block (Addr: 100 ~ 124, Length: 25 bytes) ---
    constexpr uint16_t WriteBlockStart                     = 100;
    constexpr uint16_t WriteBlockLength                    = 25 ;

    constexpr uint16_t ManualBrakeControl                  = 100; // 1 bytes
    constexpr uint16_t ServoEnable                         = 101; // 1 bytes
    constexpr uint16_t GoalModuleCurrent                   = 102; // 2 bytes
    constexpr uint16_t GoalModuleVelocity                  = 104; // 4 bytes
    constexpr uint16_t ProfileAcceleration                 = 108; // 4 bytes
    constexpr uint16_t ProfileVelocity                     = 112; // 2 bytes
    constexpr uint16_t FeedForwardCurrent                  = 114; // 2 bytes
    constexpr uint16_t FeedForwardVelocity                 = 116; // 4 bytes
    constexpr uint16_t GoalModulePosition                  = 120; // 4 bytes
    constexpr uint16_t BacklashControl                     = 124; // 1 bytes
    // -------------------------------------------------------

    constexpr uint16_t SerialNumber                        = 125; // 2 bytes
    constexpr uint16_t InspectionResult1                   = 127; // 2 bytes
    constexpr uint16_t InspectionResult2                   = 129; // 2 bytes
    constexpr uint16_t InspectionResult3                   = 131; // 2 bytes
    constexpr uint16_t InspectionResult4                   = 133; // 2 bytes
    constexpr uint16_t NvWriteCount                        = 135; // 2 bytes
    constexpr uint16_t MainGearRatio                       = 137; // 2 bytes
    constexpr uint16_t MainMotorJ                          = 139; // 2 bytes
    constexpr uint16_t MainMotorKe                         = 141; // 2 bytes
    constexpr uint16_t MainMotorD                          = 143; // 2 bytes
    constexpr uint16_t MainMotorR                          = 145; // 2 bytes
    constexpr uint16_t MainMotorLd                         = 147; // 2 bytes
    constexpr uint16_t MainMotorLq                         = 149; // 2 bytes
    constexpr uint16_t MainRatedCurrentRms                 = 151; // 2 bytes
    constexpr uint16_t MainIdLimit                         = 153; // 2 bytes
    constexpr uint16_t MainCurrentFreq                     = 155; // 2 bytes
    constexpr uint16_t MainCurrentTweta                    = 157; // 2 bytes
    constexpr uint16_t MainSpeedFreq                       = 159; // 2 bytes
    constexpr uint16_t MainSpeedTweta                      = 161; // 2 bytes
    constexpr uint16_t MainPosFreq                         = 163; // 2 bytes
    constexpr uint16_t MainSpeedError                      = 165; // 2 bytes
    constexpr uint16_t MainJrate                           = 167; // 2 bytes
    constexpr uint16_t MainNotchFreq                       = 169; // 2 bytes
    constexpr uint16_t MainNotchZeta                       = 171; // 2 bytes
    constexpr uint16_t MainNotchEffective                  = 173; // 2 bytes
    constexpr uint16_t MainViblationDetTh                  = 175; // 2 bytes
    constexpr uint16_t MainDInitRate                       = 177; // 2 bytes
    constexpr uint16_t MainDInitRateErr                    = 179; // 2 bytes
    constexpr uint16_t MainDInitErrThPls                   = 181; // 2 bytes
    constexpr uint16_t MainEncoderResolution               = 183; // 2 bytes
    constexpr uint16_t MainEncoderVersion                  = 185; // 2 bytes
    constexpr uint16_t MainEncoderMaxTurnCount             = 187; // 2 bytes
    constexpr uint16_t OutEncoderResolution                = 189; // 2 bytes
    constexpr uint16_t OutEncoderVersion                   = 191; // 2 bytes
    constexpr uint16_t OutEncoderMaxTurnCount              = 193; // 2 bytes
    
    // Indirect Address setup
    constexpr uint16_t IndirectAddress1                    = 195; // 2 bytes
    constexpr uint16_t IndirectAddress2                    = 197; // 2 bytes
    constexpr uint16_t IndirectAddress3                    = 199; // 2 bytes
    constexpr uint16_t IndirectAddress4                    = 201; // 2 bytes
    constexpr uint16_t IndirectAddress5                    = 203; // 2 bytes
    constexpr uint16_t IndirectAddress6                    = 205; // 2 bytes
    constexpr uint16_t IndirectAddress7                    = 207; // 2 bytes
    constexpr uint16_t IndirectAddress8                    = 209; // 2 bytes
    constexpr uint16_t IndirectAddress9                    = 211; // 2 bytes
    constexpr uint16_t IndirectAddress10                   = 213; // 2 bytes
    constexpr uint16_t IndirectAddress11                   = 215; // 2 bytes
    constexpr uint16_t IndirectAddress12                   = 217; // 2 bytes
    constexpr uint16_t IndirectAddress13                   = 219; // 2 bytes
    constexpr uint16_t IndirectAddress14                   = 221; // 2 bytes
    constexpr uint16_t IndirectAddress15                   = 223; // 2 bytes
    constexpr uint16_t IndirectAddress16                   = 225; // 2 bytes

    // --- Read Block (Indirect Data: 227 ~ 275, Length: 52 bytes) ---
    constexpr uint16_t ReadBlockStart                      = 227;
    constexpr uint16_t ReadBlockLength                     = 52 ;

    // Note: Prefix "Indirect" is used to prevent naming collisions with original addresses
    constexpr uint16_t IndirectPresentModulePosition         = 227; // 4 bytes
    constexpr uint16_t IndirectPresentModuleVelocity         = 231; // 4 bytes
    constexpr uint16_t IndirectPresentModuleCurrent          = 235; // 4 bytes (CSV was 2, but indirect maps 4 bytes per item)
    constexpr uint16_t IndirectModuleMoving                  = 239; // 4 bytes
    constexpr uint16_t IndirectMovingStatus                  = 243; // 4 bytes
    constexpr uint16_t IndirectErrorStatus                   = 247; // 4 bytes
    constexpr uint16_t IndirectTorqueDetection               = 251; // 4 bytes
    constexpr uint16_t IndirectPresentInputVoltage           = 255; // 4 bytes
    constexpr uint16_t IndirectPresentTemperature            = 259; // 4 bytes
    constexpr uint16_t IndirectPresentCpuTemperature         = 263; // 4 bytes
    constexpr uint16_t IndirectPresentMainVelocityTrajectory = 267; // 4 bytes
    constexpr uint16_t IndirectPresentMainPositionTrajectory = 271; // 4 bytes
    constexpr uint16_t IndirectPresentMainPwm                = 275; // 4 bytes
    // ---------------------------------------------------------------

    // --- Debug Command Area (RAM) ---
    constexpr uint16_t DebugCmd1                           = 400; // 1 bytes
    constexpr uint16_t DebugCmd2                           = 401; // 1 bytes
    constexpr uint16_t DebugCmd3                           = 402; // 1 bytes
    constexpr uint16_t DebugCmd4                           = 403; // 1 bytes
    constexpr uint16_t DebugCmd5                           = 404; // 1 bytes
    constexpr uint16_t DebugCmd6                           = 405; // 1 bytes
    constexpr uint16_t DebugCmd7                           = 406; // 1 bytes
    constexpr uint16_t DebugCmd8                           = 407; // 1 bytes
    constexpr uint16_t DebugCmd9                           = 408; // 1 bytes
    constexpr uint16_t DebugCmd10                          = 409; // 1 bytes
    constexpr uint16_t DebugCmd11                          = 410; // 1 bytes
    constexpr uint16_t DebugCmd12                          = 411; // 1 bytes
    constexpr uint16_t DebugCmd13                          = 412; // 1 bytes
    constexpr uint16_t DebugCmd14                          = 413; // 1 bytes
    constexpr uint16_t DebugCmd15                          = 414; // 1 bytes
    constexpr uint16_t DebugCmd16                          = 415; // 1 bytes
    constexpr uint16_t DebugCmdData1                       = 416; // 4 bytes
    constexpr uint16_t DebugCmdData2                       = 420; // 4 bytes
    constexpr uint16_t DebugCmdData3                       = 424; // 4 bytes
    constexpr uint16_t DebugCmdData4                       = 428; // 4 bytes
    constexpr uint16_t DebugCmdData5                       = 432; // 4 bytes
    constexpr uint16_t DebugCmdStart                       = 436; // 1 bytes
}

// レジスタのメタデータ構造体
struct RegDef {
    uint16_t addr;
    uint16_t size;
    const char* name;
};

// 全レジスタリストの定義 (inline constexpr でヘッダに実体を持たせる)
inline constexpr RegDef ALL_REGISTERS[] = {
    {Addr::ModelNumber, 2, "ModelNumber"},
    {Addr::ProductNumber, 1, "ProductNumber"},
    {Addr::MajorNumber, 1, "MajorNumber"},
    {Addr::MinorNumber, 1, "MinorNumber"},
    {Addr::Id, 1, "Id"},
    {Addr::Baudrate, 1, "Baudrate"},
    {Addr::ReturnDelayTime, 1, "ReturnDelayTime"},
    {Addr::SecondaryShadowId, 1, "SecondaryShadowId"},
    {Addr::ProtocolVersion, 1, "ProtocolVersion"},
    {Addr::HomingOffset, 4, "HomingOffset"},
    {Addr::MovingThreshold, 4, "MovingThreshold"},
    {Addr::TemperatureLimit, 1, "TemperatureLimit"},
    {Addr::MaxVoltageLimit, 2, "MaxVoltageLimit"},
    {Addr::MinVoltageLimit, 2, "MinVoltageLimit"},
    {Addr::MainPwmLimit, 2, "MainPwmLimit"},
    {Addr::ModuleCurrentLimit, 2, "ModuleCurrentLimit"},
    {Addr::ModuleVelocityLimit, 4, "ModuleVelocityLimit"},
    {Addr::MaxModulePositionLimit, 4, "MaxModulePositionLimit"},
    {Addr::MinModulePositionLimit, 4, "MinModulePositionLimit"},
    {Addr::MainMotorFollowingErrorThreshold, 2, "MainMotorFollowingErrorThreshold"},
    {Addr::ModuleInPositionThreshold, 2, "ModuleInPositionThreshold"},
    {Addr::ModuleOvertorqueThreshold, 2, "ModuleOvertorqueThreshold"},
    {Addr::TorqueDetectThreshold, 1, "TorqueDetectThreshold"},
    {Addr::TorqueDetectCount, 2, "TorqueDetectCount"},
    {Addr::MainVelocityIGain, 2, "MainVelocityIGain"},
    {Addr::MainVelocityPGain, 2, "MainVelocityPGain"},
    {Addr::MainPositionPGain, 2, "MainPositionPGain"},
    {Addr::MainFeedforwardVelocityGain, 2, "MainFeedforwardVelocityGain"},
    {Addr::ModuleMoving, 1, "ModuleMoving"},
    {Addr::MovingStatus, 2, "MovingStatus"},
    {Addr::ErrorStatus, 2, "ErrorStatus"},
    {Addr::PresentMainPwm, 2, "PresentMainPwm"},
    {Addr::PresentModuleCurrent, 2, "PresentModuleCurrent"},
    {Addr::PresentModuleVelocity, 4, "PresentModuleVelocity"},
    {Addr::PresentModulePosition, 4, "PresentModulePosition"},
    {Addr::PresentMainVelocityTrajectory, 4, "PresentMainVelocityTrajectory"},
    {Addr::PresentMainPositionTrajectory, 4, "PresentMainPositionTrajectory"},
    {Addr::PresentInputVoltage, 2, "PresentInputVoltage"},
    {Addr::PresentTemperature, 1, "PresentTemperature"},
    {Addr::PresentCpuTemperature, 1, "PresentCpuTemperature"},
    {Addr::RegisteredInstruction, 1, "RegisteredInstruction"},
    {Addr::TorqueDetection, 1, "TorqueDetection"},
    {Addr::TorqueDetectReset, 1, "TorqueDetectReset"},
    {Addr::DriveMode, 1, "DriveMode"},
    {Addr::OperatingMode, 1, "OperatingMode"},
    {Addr::Shutdown, 1, "Shutdown"},
    {Addr::BusWatchdog, 1, "BusWatchdog"},
    {Addr::InterpSettingTime, 1, "InterpSettingTime"},
    {Addr::DobSetting, 1, "DobSetting"},
    {Addr::MainMotorInitialMode, 1, "MainMotorInitialMode"},
    {Addr::MainMotorPolePosition, 4, "MainMotorPolePosition"},
    {Addr::FlashSave, 1, "FlashSave"},
    {Addr::ManualBrakeControl, 1, "ManualBrakeControl"},
    {Addr::ServoEnable, 1, "ServoEnable"},
    {Addr::GoalModuleCurrent, 2, "GoalModuleCurrent"},
    {Addr::GoalModuleVelocity, 4, "GoalModuleVelocity"},
    {Addr::ProfileAcceleration, 4, "ProfileAcceleration"},
    {Addr::ProfileVelocity, 2, "ProfileVelocity"},
    {Addr::FeedForwardCurrent, 2, "FeedForwardCurrent"},
    {Addr::FeedForwardVelocity, 4, "FeedForwardVelocity"},
    {Addr::GoalModulePosition, 4, "GoalModulePosition"},
    {Addr::BacklashControl, 1, "BacklashControl"},
    {Addr::SerialNumber, 2, "SerialNumber"},
    {Addr::InspectionResult1, 2, "InspectionResult1"},
    {Addr::InspectionResult2, 2, "InspectionResult2"},
    {Addr::InspectionResult3, 2, "InspectionResult3"},
    {Addr::InspectionResult4, 2, "InspectionResult4"},
    {Addr::NvWriteCount, 2, "NvWriteCount"},
    {Addr::MainGearRatio, 2, "MainGearRatio"},
    {Addr::MainMotorJ, 2, "MainMotorJ"},
    {Addr::MainMotorKe, 2, "MainMotorKe"},
    {Addr::MainMotorD, 2, "MainMotorD"},
    {Addr::MainMotorR, 2, "MainMotorR"},
    {Addr::MainMotorLd, 2, "MainMotorLd"},
    {Addr::MainMotorLq, 2, "MainMotorLq"},
    {Addr::MainRatedCurrentRms, 2, "MainRatedCurrentRms"},
    {Addr::MainIdLimit, 2, "MainIdLimit"},
    {Addr::MainCurrentFreq, 2, "MainCurrentFreq"},
    {Addr::MainCurrentTweta, 2, "MainCurrentTweta"},
    {Addr::MainSpeedFreq, 2, "MainSpeedFreq"},
    {Addr::MainSpeedTweta, 2, "MainSpeedTweta"},
    {Addr::MainPosFreq, 2, "MainPosFreq"},
    {Addr::MainSpeedError, 2, "MainSpeedError"},
    {Addr::MainJrate, 2, "MainJrate"},
    {Addr::MainNotchFreq, 2, "MainNotchFreq"},
    {Addr::MainNotchZeta, 2, "MainNotchZeta"},
    {Addr::MainNotchEffective, 2, "MainNotchEffective"},
    {Addr::MainViblationDetTh, 2, "MainViblationDetTh"},
    {Addr::MainDInitRate, 2, "MainDInitRate"},
    {Addr::MainDInitRateErr, 2, "MainDInitRateErr"},
    {Addr::MainDInitErrThPls, 2, "MainDInitErrThPls"},
    {Addr::MainEncoderResolution, 2, "MainEncoderResolution"},
    {Addr::MainEncoderVersion, 2, "MainEncoderVersion"},
    {Addr::MainEncoderMaxTurnCount, 2, "MainEncoderMaxTurnCount"},
    {Addr::OutEncoderResolution, 2, "OutEncoderResolution"},
    {Addr::OutEncoderVersion, 2, "OutEncoderVersion"},
    {Addr::OutEncoderMaxTurnCount, 2, "OutEncoderMaxTurnCount"},
    {Addr::DebugCmd1, 1, "DebugCmd1"},
    {Addr::DebugCmd2, 1, "DebugCmd2"},
    {Addr::DebugCmd3, 1, "DebugCmd3"},
    {Addr::DebugCmd4, 1, "DebugCmd4"},
    {Addr::DebugCmd5, 1, "DebugCmd5"},
    {Addr::DebugCmd6, 1, "DebugCmd6"},
    {Addr::DebugCmd7, 1, "DebugCmd7"},
    {Addr::DebugCmd8, 1, "DebugCmd8"},
    {Addr::DebugCmd9, 1, "DebugCmd9"},
    {Addr::DebugCmd10, 1, "DebugCmd10"},
    {Addr::DebugCmd11, 1, "DebugCmd11"},
    {Addr::DebugCmd12, 1, "DebugCmd12"},
    {Addr::DebugCmd13, 1, "DebugCmd13"},
    {Addr::DebugCmd14, 1, "DebugCmd14"},
    {Addr::DebugCmd15, 1, "DebugCmd15"},
    {Addr::DebugCmd16, 1, "DebugCmd16"},
    {Addr::DebugCmdData1, 4, "DebugCmdData1"},
    {Addr::DebugCmdData2, 4, "DebugCmdData2"},
    {Addr::DebugCmdData3, 4, "DebugCmdData3"},
    {Addr::DebugCmdData4, 4, "DebugCmdData4"},
    {Addr::DebugCmdData5, 4, "DebugCmdData5"},
    {Addr::DebugCmdStart, 1, "DebugCmdStart"}
};

// =========================================================================
// Bitmask Definitions for Status Registers (Stub values)
// =========================================================================

namespace StatusBit {
    // For ModuleMoving (Addr 56 / 239)
    constexpr uint32_t Moving_IsMoving        = (1 << 0); // 動作中フラグ
    constexpr uint32_t Moving_InPosition      = (1 << 1); // インポジション到達フラグ
    
    // For MovingStatus (Addr 57 / 243)
    // 仕様：bit0:In-Pos, bit1:Ongoing, bit2:ServoON, bit3:FollowErr, bit4-5:Profile, bit6:PosCorr, bit7:Brake
    constexpr uint32_t MovingStat_InPosition    = (1 << 0); // bit 0: Module In-Position
    constexpr uint32_t MovingStat_ProfileOngoing = (1 << 1); // bit 1: Profile Ongoing
    constexpr uint32_t MovingStat_ServoOn       = (1 << 2); // bit 2: メインモータサーボON
    constexpr uint32_t MovingStat_FollowingError = (1 << 3); // bit 3: Following Error
    constexpr uint32_t MovingStat_ProfileMask   = (0x03 << 4); // bit 4-5: 速度プロファイル
    constexpr uint32_t MovingStat_PosCorrecting = (1 << 6); // bit 6: 位置補正実行中
    constexpr uint32_t MovingStat_BrakeReleased = (1 << 7); // bit 7: ブレーキ解除中

    // For ErrorStatus (Addr 59 / 247)
    constexpr uint32_t Error_Voltage          = (1 << 0); // 入力電圧異常
    constexpr uint32_t Error_Overheat         = (1 << 1); // 温度異常
    constexpr uint32_t Error_Encoder          = (1 << 2); // エンコーダ異常
    constexpr uint32_t Error_ElectricalShock  = (1 << 3); // 電気的ショック
    constexpr uint32_t Error_Overload         = (1 << 4); // 過負荷
    constexpr uint32_t Error_HwError          = (1 << 5); // ハードウェア異常
    // TODO: 上位変数の仕様に合わせて追加
}

// =========================================================================
// Conversion Factors
// =========================================================================
constexpr double PulsePerRev = 4096.0;   // 例：必要に応じて変更
constexpr int32_t CenterPulse = 2048;    // 例：必要に応じて変更

constexpr double VelUnitRpm = 0.229;     // 例：必要に応じて変更
constexpr double AccUnitRM2 = 214.577;   // 例：必要に応じて変更
constexpr double CurrUnitMa = 2.69;      // 例：必要に応じて変更

// Math Constants
#ifndef PI
constexpr double PI = 3.14159265358979323846;
#endif

// Converters
constexpr double RpmToRads = 2.0 * PI / 60.0;
constexpr double RadsToRpm = 60.0 / (2.0 * PI);

} // namespace robot_control::mid::dynamixel::microarm

#endif // MID_DYNAMIXEL_MICROARM_DEF_HPP