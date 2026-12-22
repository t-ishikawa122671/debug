#include "mid/gazebo/GazeboComm.hpp"

#include <atomic>
#include <cmath>
#include <cstring>
#include <iostream>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace robot_control::mid::gazebo {

namespace {
// --- シミュレーション用の判定しきい値 (必要に応じて調整) ---
constexpr double IN_POSITION_THRESHOLD_RAD = 0.002;   // 到達判定 [rad]
constexpr double MOVING_VELOCITY_THRESHOLD = 0.001;   // 動作中判定 [rad/s]
constexpr int    STALE_LIMIT_CYCLES        = 100;     // Stateが更新されない許容回数 (5ms周期で約500ms)
constexpr int    SEQLOCK_RETRY_MAX         = 4;       // seqlock読み出しのリトライ上限

// 関節の向き反転 (実機の j_inv に相当)。URDFの向きが実機と同じなら 1.0 のまま。
constexpr double JOINT_SIGN = 1.0;
} // namespace

GazeboComm::GazeboComm(const std::vector<int>& all_ids)
    : allIds(all_ids), layout(nullptr), shmFd(-1), isOpen(false),
      hasGoodState(false), lastStateSeq(0), staleCount(0)
{
    goalPos.fill(0.0);
    goalVel.fill(0.0);
    torque.fill(0);
    std::memset(static_cast<void*>(&lastGoodState), 0, sizeof(lastGoodState));

    // 全IDをダミー扱いでレジスタ空間のみ利用する
    registerSpace.Initialize(all_ids, {});
}

GazeboComm::~GazeboComm() {
    ClosePort();
}

int GazeboComm::indexOf(int id) const {
    for (size_t i = 0; i < allIds.size() && i < static_cast<size_t>(GZ_NUM_JOINTS); ++i) {
        if (allIds[i] == id) return static_cast<int>(i);
    }
    return -1;
}

// =========================================================================
// 接続管理: 共有メモリはこちらで作成・所有する
// =========================================================================
bool GazeboComm::OpenPort() {
    if (isOpen) return true;

    // 前回異常終了で残った古いセグメントを除去してから新規作成
    shm_unlink(GZ_SHM_NAME);

    shmFd = shm_open(GZ_SHM_NAME, O_CREAT | O_EXCL | O_RDWR, 0666);
    if (shmFd < 0) {
        perror("[GazeboComm] shm_open failed");
        return false;
    }
    fchmod(shmFd, 0666); // umask に関わらず別プロセス(ノード)から開けるようにする

    if (ftruncate(shmFd, sizeof(GzShmLayout)) != 0) {
        perror("[GazeboComm] ftruncate failed");
        close(shmFd);
        shmFd = -1;
        shm_unlink(GZ_SHM_NAME);
        return false;
    }

    void* ptr = mmap(nullptr, sizeof(GzShmLayout), PROT_READ | PROT_WRITE, MAP_SHARED, shmFd, 0);
    if (ptr == MAP_FAILED) {
        perror("[GazeboComm] mmap failed");
        close(shmFd);
        shmFd = -1;
        shm_unlink(GZ_SHM_NAME);
        return false;
    }

    layout = static_cast<GzShmLayout*>(ptr);
    std::memset(static_cast<void*>(layout), 0, sizeof(GzShmLayout));

    layout->header.num_joints = GZ_NUM_JOINTS;
    layout->header.version.store(GZ_SHM_VERSION, std::memory_order_relaxed);
    // magic は最後に書く (ノードは magic を確認してから使う)
    layout->header.magic.store(GZ_SHM_MAGIC, std::memory_order_release);

    isOpen = true;
    hasGoodState = false;
    lastStateSeq = 0;
    staleCount = 0;

    std::cout << "[GazeboComm] Shared memory created: " << GZ_SHM_NAME
              << " (waiting for ROS 2 node)" << std::endl;
    return true; // ノードの起動は待たない
}

void GazeboComm::ClosePort() {
    if (layout) {
        munmap(layout, sizeof(GzShmLayout));
        layout = nullptr;
    }
    if (shmFd >= 0) {
        close(shmFd);
        shmFd = -1;
    }
    if (isOpen) {
        shm_unlink(GZ_SHM_NAME); // 所有者として削除
    }
    isOpen = false;
}

bool GazeboComm::IsOpen() const {
    return isOpen;
}

bool GazeboComm::InitializeModules(bool& out_any_servo_on) {
    out_any_servo_on = false;
    if (!isOpen) {
        std::cerr << "[GazeboComm] Cannot initialize modules: Port not open." << std::endl;
        return false;
    }
    for (uint8_t t : torque) {
        if (t) out_any_servo_on = true;
    }

    const bool node_ready = (layout->header.ready.load(std::memory_order_acquire) != 0);
    if (!node_ready) {
        std::cout << "[GazeboComm] ROS 2 node not connected yet (continuing; reads will report error until it attaches)."
                  << std::endl;
    }
    return node_ready;
}

// =========================================================================
// 指令 (Command ブロックへ公開)
// =========================================================================
void GazeboComm::publishCommand() {
    GzCommandBlock& cmd = layout->command;

    uint64_t s = cmd.seq.load(std::memory_order_relaxed);
    if (s & 1ULL) ++s; // 通常ありえないが奇数なら偶数に揃える

    cmd.seq.store(s + 1, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);

    for (int i = 0; i < GZ_NUM_JOINTS; ++i) {
        cmd.goal_pos[i]      = goalPos[i];
        cmd.goal_vel[i]      = goalVel[i];
        cmd.torque_enable[i] = torque[i];
    }

    cmd.seq.store(s + 2, std::memory_order_release);
}

bool GazeboComm::SyncWriteTorque(const std::map<int, bool>& enables) {
    if (!isOpen) return false;

    for (const auto& [id, enable] : enables) {
        int idx = indexOf(id);
        if (idx < 0) continue;
        torque[idx] = enable ? 1 : 0;
    }
    publishCommand();
    return true;
}

bool GazeboComm::SyncWriteControlCommands(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    for (const auto& [id, prof] : profiles) {
        int idx = indexOf(id);
        if (idx < 0) continue;
        goalPos[idx] = prof.PositionRad * JOINT_SIGN;
        goalVel[idx] = prof.VelocityRadS * JOINT_SIGN;
        torque[idx]  = prof.TorqueEnable ? 1 : 0;
    }
    publishCommand();
    return true;
}

bool GazeboComm::SyncWriteGoalPosition(const std::map<int, MotorProfile>& profiles) {
    if (!isOpen) return false;

    for (const auto& [id, prof] : profiles) {
        int idx = indexOf(id);
        if (idx < 0) continue;
        goalPos[idx] = prof.PositionRad * JOINT_SIGN;
    }
    publishCommand();
    return true;
}

// =========================================================================
// 状態取得 (State ブロックを seqlock で読む)
// =========================================================================
bool GazeboComm::readStateBlock(GzStateBlock& out) const {
    const GzStateBlock& st = layout->state;

    for (int retry = 0; retry < SEQLOCK_RETRY_MAX; ++retry) {
        uint64_t s1 = st.seq.load(std::memory_order_acquire);
        if (s1 & 1ULL) continue; // 書き込み中

        std::memcpy(out.pos,    st.pos,    sizeof(out.pos));
        std::memcpy(out.vel,    st.vel,    sizeof(out.vel));
        std::memcpy(out.effort, st.effort, sizeof(out.effort));

        std::atomic_thread_fence(std::memory_order_acquire);
        uint64_t s2 = st.seq.load(std::memory_order_relaxed);
        if (s1 == s2) {
            out.seq.store(s1, std::memory_order_relaxed);
            return true;
        }
    }
    return false; // 取得できなかった (前回値を使う)
}

bool GazeboComm::ReadCurrentState(std::vector<MotorState>& states) {
    bool success = isOpen;

    if (isOpen) {
        const bool node_ready = (layout->header.ready.load(std::memory_order_acquire) != 0);

        if (!node_ready) {
            success = false;
        } else {
            GzStateBlock snap;
            if (readStateBlock(snap)) {
                uint64_t seq = snap.seq.load(std::memory_order_relaxed);
                if (seq != lastStateSeq) {
                    lastStateSeq = seq;
                    staleCount = 0;
                } else {
                    ++staleCount;
                }
                // 値自体はコピーして保持 (seq が 0 のままならノードはまだ未書き込み)
                std::memcpy(lastGoodState.pos,    snap.pos,    sizeof(snap.pos));
                std::memcpy(lastGoodState.vel,    snap.vel,    sizeof(snap.vel));
                std::memcpy(lastGoodState.effort, snap.effort, sizeof(snap.effort));
                hasGoodState = (seq != 0);
            } else {
                ++staleCount; // 取得失敗も更新停止として数える
            }

            if (staleCount > STALE_LIMIT_CYCLES || !hasGoodState) {
                success = false;
            }
        }
    }

    // --- 全ID分の MotorState を allIds 順に構築 ---
    states.clear();
    states.reserve(allIds.size());

    for (size_t i = 0; i < allIds.size(); ++i) {
        MotorState ms;
        const int idx = (i < static_cast<size_t>(GZ_NUM_JOINTS)) ? static_cast<int>(i) : -1;

        if (idx >= 0) {
            const bool tq = torque[idx] != 0;

            if (hasGoodState) {
                ms.PositionRad  = lastGoodState.pos[idx] * JOINT_SIGN;
                ms.VelocityRadS = lastGoodState.vel[idx] * JOINT_SIGN;
                ms.CurrentA     = lastGoodState.effort[idx] * JOINT_SIGN;
            }

            // Gazebo はサーボ状態を持たないため、指令値から合成する
            ms.TorqueEnable      = tq;
            ms.MainMotorServoOn  = tq;
            ms.IsBrakeReleased   = tq;
            ms.HardwareError     = 0;
            ms.IsMoving          = std::abs(ms.VelocityRadS) > MOVING_VELOCITY_THRESHOLD;
            ms.InPosition        = std::abs(goalPos[idx] * JOINT_SIGN - ms.PositionRad) < IN_POSITION_THRESHOLD_RAD;
            ms.TrajectoryPositionRad  = goalPos[idx] * JOINT_SIGN;
            ms.TrajectoryVelocityRadS = goalVel[idx] * JOINT_SIGN;
        }
        states.push_back(ms);
    }

    return success;
}

// =========================================================================
// 汎用レジスタ (Gazebo側にレジスタは無いため、ダミーのレジスタ空間を使用)
// =========================================================================
bool GazeboComm::WriteRegister(int id, int address, int /*length*/, int32_t data) {
    if (!isOpen) return false;
    registerSpace.WriteRegister(id, address, data);
    return true;
}

std::optional<int32_t> GazeboComm::ReadRegister(int id, int address, int /*length*/) {
    if (!isOpen) return std::nullopt;
    return registerSpace.ReadRegister(id, address).value_or(0);
}

bool GazeboComm::SyncWriteRegister(int address, int /*length*/, const std::map<int, int32_t>& data_map) {
    if (!isOpen) return false;
    for (const auto& [id, val] : data_map) {
        registerSpace.WriteRegister(id, address, val);
    }
    return true;
}

std::map<int, int32_t> GazeboComm::SyncReadRegister(const std::vector<int>& ids, int address, int /*length*/) {
    std::map<int, int32_t> results;
    if (!isOpen) return results;
    for (int id : ids) {
        results[id] = registerSpace.ReadRegister(id, address).value_or(0);
    }
    return results;
}

} // namespace robot_control::mid::gazebo
