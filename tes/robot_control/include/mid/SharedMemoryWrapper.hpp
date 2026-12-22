#ifndef MID_SHARED_MEMORY_WRAPPER_HPP
#define MID_SHARED_MEMORY_WRAPPER_HPP

#include "shared_spec.hpp" // 全体共通ヘッダ
#include "common_types.hpp"
#include <boost/interprocess/managed_shared_memory.hpp>
#include <boost/interprocess/sync/named_semaphore.hpp>
#include <boost/date_time/posix_time/posix_time.hpp>
#include <optional>
#include <string>

namespace robot_control::mid {

class SharedMemoryWrapper {
public:
    // シングルトンアクセス
    static SharedMemoryWrapper& Instance();

    // 初期化 (プロセス起動時に呼ぶ)
    // 成功すれば true, 失敗(タイムアウト等)なら false
    bool Initialize();

    SharedMemoryLayout* GetLayout() { return layout; }

    // --- 周期処理用メソッド (Read/Write Phase) ---
    
    // Read Phase: 共有メモリからローカルキャッシュへ一括読み込み (Mutexロックあり)
    void ReadSync();

    // Write Phase: ローカルキャッシュから共有メモリへ一括書き込み (Mutexロックあり)
    void WriteSync();

    // --- データアクセサ (Read Phase後に使用) ---
    
    // コマンド取得 (未処理があれば返す)
    std::optional<Command> GetNextCommand();
    
    // パラメータ取得 (RobotParams)
    const RobotParams& GetRobotParams() const;
    
    // パラメータ取得 (SystemParams - 動的更新用)
    const SystemParams& GetSystemParams() const;

    // 安全IO状態取得
    bool IsEmergencyStopActive() const;

    // --- データセッタ (Write Phase前に使用) ---

    // ロボット状態セット
    void SetCurrentState(const JointVector& angles, const JointVector& vels, 
                            const JointVector& loads, const TcpPose& tcp,
                            const PoseFlags& flags,
                            const std::array<bool, JOINT_NUM_RC>& servo_states); 
    
    // コマンド実行結果セット
    void SetCommandResult(uint32_t cmd_id, uint32_t transaction_id, uint32_t type, int32_t result, const std::string& msg, const std::vector<uint8_t>& payload = {});

    // 生存通知カウンタ更新 (内部で自動インクリメントされるが明示的に呼ぶことも可)
    void UpdateHeartbeat();

    // ログ書き込み (バッファがいっぱいでなければ書き込む)
    void WriteLog(uint32_t level, uint32_t code, const std::string& msg);

    // パラメータを共有メモリへ書き込み、初期化完了フラグを立てる（単体デバッグ用）
    void SetParamsToShm(const RobotParams& rp, const SystemParams& sp);

    void Finalize();

private:
    SharedMemoryWrapper() = default;
    ~SharedMemoryWrapper();
    SharedMemoryWrapper(const SharedMemoryWrapper&) = delete;
    SharedMemoryWrapper& operator=(const SharedMemoryWrapper&) = delete;

    // 内部メンバ
    boost::interprocess::managed_shared_memory shm;
    SharedMemoryLayout* layout = nullptr;
    
    // ローカルキャッシュ (Read Phaseで取得し、Calc Phaseで使用)
    struct LocalCache {
        // Command Queue
        uint32_t CmdHead = 0;
        uint32_t CmdTail = 0;
        Command LatestCmd;
        bool HasNewCmd = false;

        // Params
        RobotParams CachedRobotParams;
        SystemParams CachedSystemParams;

        // Safety
        bool EstopFlag = false;
    } cache;

    // 書き込み用バッファ (Calc Phaseで設定し、Write Phaseで反映)
    struct WriteBuffer {
        // Robot Data
        RobotDataSection RobotData;
        bool RobotDataUpdated = false;

        // Command Result
        CommandResult CmdResult;
        bool CmdResultUpdated = false;

        // Status
        uint64_t Heartbeat = 0;
        
        // Log (直接リングバッファに書くか、ここでバッファリングするか。今回は直接書く簡易実装とする)
    } writeBuf;
};

} // namespace robot_control::mid

#endif // MID_SHARED_MEMORY_WRAPPER_HPP