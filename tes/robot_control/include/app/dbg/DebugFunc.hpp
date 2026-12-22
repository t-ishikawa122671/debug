#ifndef APP_DEBUG_FUNC_HPP
#define APP_DEBUG_FUNC_HPP

#include "common_types.hpp"
#include "app/kinematics/Kinematics.hpp" // TcpPose用
#include "mid/GpioManager.hpp"
#include <thread>
#include <atomic>
#include <vector>
#include <array>
#include <cstdint>
#include <chrono>
#include <mutex>

namespace robot_control::app {

class DebugFunc {
public:
    static DebugFunc& Instance();

    // コピー禁止
    DebugFunc(const DebugFunc&) = delete;
    DebugFunc& operator=(const DebugFunc&) = delete;

    static constexpr int GPIO_PIN_20 = 20;
    static constexpr int GPIO_PIN_21 = 21;

    void Start(bool auto_sr,bool auto_sw,int dbg_delay_us);
    void Stop();

    // point_index: 0~5 (0はループ開始時)
    void MarkTime(int point_index);
    void NextLoop();

    // --- Data Log 機能 (Setter群) ---
    // ループ開始時刻 (絶対時刻などをRobotControlから受け取る)
    void DlogSetTimestamp(uint64_t timestamp_us);

    // インデックス指定によるデータセット (idx: 0~5)
    void DlogSetCommandAngle(int joint_idx, double val);
    void DlogSetCurrentAngle(int joint_idx, double val);
    void DlogSetCommandVelocity(int joint_idx, double val);
    void DlogSetCurrentVelocity(int joint_idx, double val);
    void DlogSetCurrentCurrent(int joint_idx, double val);
    void DlogSetCurrentTcp(const TcpPose& tcp);
    void DlogSetCommandTcp(const TcpPose& tcp);
    void DlogSetPoseFlags(const PoseFlags& cmd_flags, const PoseFlags& current_flags);
    void DlogSetExecutorState(int state);
    void DlogSetMotionStatus(const MotionStatus& status);
    void DlogSetActuatorStatus(const ActuatorStatus& act);
    void DlogPushData();  // バッファへの登録 (1ループの終わりに呼ぶ)

    // --- 状態更新 (RobotControlから呼ばれる) ---
    void UpdateStatus(const RobotCurrentState& state, 
                        int executor_state, 
                        bool is_in_motion,
                        bool& auto_sr, bool& auto_sw, int& dbg_delay_us, CmdTransmitType& cmd_type);

    // --- 終了要求確認 (RobotControlが監視する) ---
    bool IsExitRequested() const;

    void SetGpio20(bool is_high);
    void SetGpio21(bool is_high);

private:
    DebugFunc();
    ~DebugFunc();

    std::thread consoleThread;
    std::atomic<bool> stopThreadRequested{false}; // スレッド停止用
    std::atomic<bool> exitProcessRequested{false}; // アプリ終了要求用

    // GPIOドライバのインスタンス
    MmioGpio::GpioDriver gpioDriver;

    // --- ロボット状態保持用 ---
    RobotCurrentState currentStatus; 
    
    // 追加情報用
    int currentExecutorState = 0;
    bool currentIsInMotion = false;
    
    mutable std::mutex statusMutex; // currentStatus保護用

    // --- 計測用データ ---
    static constexpr size_t MAX_LOG_LOOPS = 6000;
    static constexpr size_t NUM_POINTS = 6;
    static constexpr uint64_t TIME_INVALID = UINT64_MAX;

    std::atomic<bool> isRecording{false};
    std::atomic<size_t> recordCount{0};

    // 基準時刻 (recordCount == 0 かつ point_index == 0 の時に更新)
    std::chrono::time_point<std::chrono::steady_clock> startTimeOrigin;

    // 1ループ分のタイムスタンプ (基準時刻からの相対時間 us)
    using LoopRecord = std::array<uint64_t, NUM_POINTS>;
    std::vector<LoopRecord> timeBuffer;

    // --- Data Log 用変数 ---
    static constexpr size_t MAX_DLOG_LOOPS = 6000;
    struct DataLogRecord {
        uint64_t TimestampUs = 0; // ループ開始時の絶対時刻(一時保存)、保存時は相対化
        std::array<double, JOINT_NUM_RC> CmdAngles = {0};
        std::array<double, JOINT_NUM_RC> CurrAngles = {0};
        std::array<double, JOINT_NUM_RC> CmdVels = {0};
        std::array<double, JOINT_NUM_RC> CurrVels = {0};
        std::array<double, JOINT_NUM_RC> CurrCurrents = {0};
        std::array<double, 6> CmdTcp = {0};
        std::array<double, 6> CurrentTcp = {0};
        PoseFlags CmdPoseFlags = {};
        PoseFlags CurrentPoseFlags = {};
        int ExecutorState = 0;
        int PrimaryPhase = 0;
        bool IsBlending = false;
        int CurrentSegmentIndex = 0;
        int SecondaryPhase = 0;
        ActuatorStatus Actuator = {};
    };
    DataLogRecord stagingData;    // 1行分の一時保管用 (ステージング)
    std::vector<DataLogRecord> dataLogBuffer;    // 保存用バッファ
    std::atomic<bool> isDlogRecording{false};
    std::atomic<size_t> dlogCount{0};
    uint64_t dlogStartTimeUs = 0;   // Data Log用の基準時刻 (start時の時刻)
    std::atomic<bool> isDlogExtra{false};

    //RobotControl内部デバッグ変数更新用
    bool autoSyncReadDbg;
    bool autoSyncWriteDbg;
    bool oneShotSyncReadDbg;
    bool oneShotSyncWriteDbg;
    int dbgDelayUsDbg;
    CmdTransmitType cmdTypeDbg= CmdTransmitType::NORMAL;

    // メインループ
    void consoleLoop();

    // コマンドハンドラ
    void cmdLogStart();
    void cmdLogStop();
    void cmdLogDump();

    // Data Log コマンド
    void cmdDlogStart();
    void cmdDlogStop();
    void cmdDlogDump();
    void cmdParamDump();

    void cmdIkDump();

    void printStatus();
    void printVersion();
    void printHelp();
    void printHelpActuator();
    void printActuatorStatus();

    void parseCommandLine(const std::string& line, std::string& out_cmd, std::vector<std::string>& out_args);

    void setGpioValue(int pin, bool value);
};

} // namespace robot_control::app

#endif // APP_DEBUG_FUNC_HPP