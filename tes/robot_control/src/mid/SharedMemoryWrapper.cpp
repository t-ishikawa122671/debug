#include "mid/SharedMemoryWrapper.hpp"
#include "app/kinematics/Converter.hpp"
#include <iostream>
#include <cstring>
#include <chrono>

namespace robot_control::mid {

SharedMemoryWrapper& SharedMemoryWrapper::Instance() {
    static SharedMemoryWrapper instance;
    return instance;
}

SharedMemoryWrapper::~SharedMemoryWrapper() {
    Finalize();
}

bool SharedMemoryWrapper::Initialize() {
    try {
        // 初期化完了セマフォを待機
        boost::interprocess::named_semaphore init_sem(boost::interprocess::open_only, INIT_SEM_NAME);
        
        // 3秒間だけ待つ
        boost::posix_time::ptime timeout = 
            boost::posix_time::microsec_clock::universal_time() + boost::posix_time::seconds(3);

        if (!init_sem.timed_wait(timeout)) {
            std::cerr << "[SHM] Error: Timeout waiting for Init Semaphore." << std::endl;
            return false;
        }

        // 通過できたら、次のプロセス（再起動後の自分含む）のために必ず戻す
        init_sem.post();

        // 共有メモリオープン
        shm = boost::interprocess::managed_shared_memory(boost::interprocess::open_only, SHARED_MEM_NAME);
        
        auto res = shm.find<SharedMemoryLayout>("SharedDataLayout");
        if (!res.first) {
            std::cerr << "[SHM] Layout not found!" << std::endl;
            return false;
        }
        layout = res.first;

        // バージョンチェック
        if (layout->Header().layout_version != 1) {
            std::cerr << "[SHM] Version mismatch!" << std::endl;
            return false;
        }

        // 初回パラメータ読み込み
        {
            // ロックしてコピー
            boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);
            cache.CachedRobotParams = layout->Params().robot_params;
            cache.CachedSystemParams = layout->Params().system_params;
        }

        // コマンドキューのTail位置を同期
        cache.CmdTail = layout->CmdQueue().arm_ctrl.queue.tail.load();

        std::cout << "[SHM] Initialized successfully." << std::endl;
        return true;

    } catch (const std::exception& e) {
        std::cerr << "[SHM] Init failed: " << e.what() << std::endl;
        return false;
    }
}

void SharedMemoryWrapper::ReadSync() {
    if (!layout) return;

    // Mutexロック開始
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    // 1. 安全信号読み込み
    cache.EstopFlag = layout->SafetyIO().emergency_stop_flag.load();

    // 2. パラメータ再読み込み (動的パラメータのみ。今回は全部読む簡易実装)
    // 実際には変更フラグ等で最適化すべきだが、安全のためコピー
    cache.CachedSystemParams = layout->Params().system_params;
    // RobotParamsは静的だが、速度オーバーライド等がここにある場合は読み直す
    cache.CachedRobotParams = layout->Params().robot_params;

    // 3. コマンドキュー確認 (ポーリング)
    auto& queue = layout->CmdQueue().arm_ctrl.queue;
    
    uint32_t tail = queue.tail.load(); // 書き込み位置
    uint32_t head = queue.head.load(); // 読み込み位置
    
    if (head != tail) {
        cache.LatestCmd = queue.buffer[head]; // headから読む
        cache.HasNewCmd = true;
        
        uint32_t next_head = (head + 1) % CMD_QUEUE_CAPACITY;
        queue.head.store(next_head); // headを進める
    } else {
        cache.HasNewCmd = false;
    }
}

void SharedMemoryWrapper::WriteSync() {
    if (!layout) return;

    // Mutexロック開始
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    // 1. ロボットデータ更新
    if (writeBuf.RobotDataUpdated) {
        auto& dest = layout->Robot();
        // 配列コピー
        std::memcpy(&dest.current_joint_angles, &writeBuf.RobotData.current_joint_angles, sizeof(double)*NUM_JOINTS);
        std::memcpy(&dest.current_joint_velocities, &writeBuf.RobotData.current_joint_velocities, sizeof(double)*NUM_JOINTS);
        std::memcpy(&dest.current_motor_loads, &writeBuf.RobotData.current_motor_loads, sizeof(double)*NUM_JOINTS);
        std::memcpy(&dest.current_tcp_pose, &writeBuf.RobotData.current_tcp_pose, sizeof(double)*6);
        dest.shoulder_state = writeBuf.RobotData.shoulder_state;
        dest.elbow_state    = writeBuf.RobotData.elbow_state;
        dest.wrist_state    = writeBuf.RobotData.wrist_state;
        std::memcpy(&dest.multi_turn_counts, &writeBuf.RobotData.multi_turn_counts, sizeof(int8_t)*NUM_JOINTS);
        std::memcpy(&dest.servo_state_flags, &writeBuf.RobotData.servo_state_flags, sizeof(uint8_t)*NUM_JOINTS);
        // ... target_joint_angles 等も必要なら更新
        writeBuf.RobotDataUpdated = false;
    }

    // 2. コマンド結果更新
    if (writeBuf.CmdResultUpdated) {
        auto& res_queue = layout->CmdQueue().arm_ctrl.result_queue;
        uint32_t tail = res_queue.tail.load();
        uint32_t head = res_queue.head.load();
        uint32_t next_tail = (tail + 1) % CMD_QUEUE_CAPACITY;

        // バッファに空きがある場合のみ書き込み
        if (next_tail != head) {
            auto& entry = res_queue.buffer[tail];
            
            // データをバッファへコピー
            entry.target_cmd_id = writeBuf.CmdResult.target_cmd_id;
            entry.transaction_id = writeBuf.CmdResult.transaction_id;
            entry.type = writeBuf.CmdResult.type;
            entry.result_code = writeBuf.CmdResult.result_code;
            // union全体(payload)をバイナリコピーする
            std::memcpy(entry.payload, writeBuf.CmdResult.payload, sizeof(entry.payload));
            
            // Tailを更新してコミット
            res_queue.tail.store(next_tail);
        }
        
        writeBuf.CmdResultUpdated = false;
    }

    // 3. ハートビート更新
    // ArmCtrlは process_statuses[0] (g_workersの定義順によるが、仕様書でID固定が必要)
    // ここでは名前検索できないため、固定インデックスまたは初期化時に検索が必要。
    // 暫定: Index 0 をRobotControlとする
    writeBuf.Heartbeat++;
    layout->System().process_statuses[0].heartbeat_counter.store(writeBuf.Heartbeat);
    layout->System().process_statuses[0].is_active.store(true);
}

std::optional<Command> SharedMemoryWrapper::GetNextCommand() {
    if (cache.HasNewCmd) {
        cache.HasNewCmd = false; // 1回だけ返す
        return cache.LatestCmd;
    }
    return std::nullopt;
}

const RobotParams& SharedMemoryWrapper::GetRobotParams() const {
    return cache.CachedRobotParams;
}

const SystemParams& SharedMemoryWrapper::GetSystemParams() const {
    return cache.CachedSystemParams;
}

bool SharedMemoryWrapper::IsEmergencyStopActive() const {
    return cache.EstopFlag;
}

void SharedMemoryWrapper::SetCurrentState(const JointVector& angles, const JointVector& vels, 
                                            const JointVector& loads, const TcpPose& tcp,
                                            const PoseFlags& flags,
                                            const std::array<bool, JOINT_NUM_RC>& servo_states) {
    auto& d = writeBuf.RobotData;
    auto& conv = app::kinematics::Converter::Instance(); // 変換器インスタンスを取得

    // 関節角度と速度を rad -> deg, rad/s -> deg/s に変換して書き込み
    for(int i=0; i<NUM_JOINTS; ++i) {
        d.current_joint_angles[i]     = conv.RadToDeg(angles[i]);
        d.current_joint_velocities[i] = conv.RadToDeg(vels[i]);
        d.current_motor_loads[i]      = loads[i]; // 電流(A)はそのまま
    }

    // TCP座標を 内部表現[m, AxisAngle(rad)] -> GUI表現[mm, Euler(deg)] に一括変換して書き込み
    auto gui_tcp = conv.InternalToGui(tcp);
    for(int i=0; i<6; ++i) {
        d.current_tcp_pose[i] = gui_tcp[i];
    }

    // 姿勢フラグ等はそのまま
    d.shoulder_state = flags.shoulder;
    d.elbow_state    = flags.elbow;
    d.wrist_state    = flags.wrist;
    
    for(int i = 0; i < NUM_JOINTS; ++i) {
        d.multi_turn_counts[i] = flags.multi_turn[i];

        // bool型のサーボ状態を uint8_t(0 or 1) に変換してセット
        d.servo_state_flags[i] = servo_states[i] ? 1 : 0;
    }
    
    writeBuf.RobotDataUpdated = true;
}

void SharedMemoryWrapper::SetCommandResult(uint32_t cmd_id, uint32_t transaction_id, uint32_t type, int32_t result, const std::string& msg, const std::vector<uint8_t>& payload) {
    writeBuf.CmdResult.target_cmd_id = cmd_id;
    writeBuf.CmdResult.transaction_id = transaction_id;
    writeBuf.CmdResult.type = type;
    writeBuf.CmdResult.result_code = result;
    
    // unionの領域(payload/message)を安全のためゼロクリア
    std::memset(writeBuf.CmdResult.payload, 0, sizeof(writeBuf.CmdResult.payload));

    if (!payload.empty()) {
        // ペイロードが指定されている場合はpayload領域にバイナリコピー
        size_t copy_size = std::min(payload.size(), sizeof(writeBuf.CmdResult.payload));
        std::memcpy(writeBuf.CmdResult.payload, payload.data(), copy_size);
    } else {
        // ペイロードがない場合は、既存互換用としてmessage領域に文字列をコピー
        std::strncpy(writeBuf.CmdResult.message, msg.c_str(), sizeof(writeBuf.CmdResult.message) - 1);
        // ゼロクリア済みだが念のため終端保証
        writeBuf.CmdResult.message[sizeof(writeBuf.CmdResult.message) - 1] = '\0';
    }
    
    writeBuf.CmdResultUpdated = true;
}

void SharedMemoryWrapper::UpdateHeartbeat() {
    // WriteSyncで書き込まれるため、ここではカウンタを進めるだけ
    // (実処理は write_sync 内で行っているが、明示的なAPIとして用意)
}

void SharedMemoryWrapper::WriteLog(uint32_t level, uint32_t code, const std::string& msg) {
    if (!layout) return;
    
    // ログはバッファリングせず即時書き込み（ロック範囲内で行うべきだが、
    // 頻度が高くない前提で簡易的に都度ロックする。厳密にはWriteSyncに含めるべき）
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);
    
    auto& log_area = layout->LogBuf().arm_ctrl.buffer;
    uint32_t head = log_area.head.load();
    uint32_t next_head = (head + 1) % LOG_QUEUE_CAPACITY;
    
    // バッファフルチェック (tailはSystemServiceが更新)
    if (next_head != log_area.tail.load()) {
        auto& entry = log_area.buffer[head];
        entry.timestamp = std::chrono::system_clock::now().time_since_epoch().count();
        entry.level = level;
        entry.code = code;
        std::strncpy(entry.message, msg.c_str(), sizeof(entry.message) - 1);
        
        log_area.head.store(next_head);
    }
}

void SharedMemoryWrapper::SetParamsToShm(const RobotParams& rp, const SystemParams& sp) {
    if (!layout) return;

    // 排他ロックを取得して安全に書き込む
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);
    
    // パラメータを共有メモリ上の領域へコピー
    layout->Params().robot_params = rp;
    layout->Params().system_params = sp;
    
    // 初期化完了フラグを true にして、他のプロセスに通知する
    layout->System().is_params_initialized.store(true);
    
    // 自身のキャッシュも念のため更新しておく
    cache.CachedRobotParams = rp;
    cache.CachedSystemParams = sp;
}

void SharedMemoryWrapper::Finalize() {
    if (!layout) return;

    try {
        std::cout << "[SHM] Finalizing..." << std::endl;
        
        // ポインタの無効化
        layout = nullptr;
        
        std::cout << "[SHM] Finalized successfully." << std::endl;

    } catch (const std::exception& e) {
        std::cerr << "[SHM] Finalize error: " << e.what() << std::endl;
    }
}

} // namespace robot_control::mid