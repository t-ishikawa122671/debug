#ifndef MID_GAZEBO_COMM_HPP
#define MID_GAZEBO_COMM_HPP

#include "mid/IDynamixelComm.hpp"
#include "mid/dynamixel/dummy/DummyMotorHandler.hpp"
#include "gazebo_shm_spec.hpp"
#include <array>
#include <map>
#include <optional>
#include <vector>

namespace robot_control::mid::gazebo {

/**
 * @brief Gazebo シミュレーション用通信バックエンド
 *
 * 共有メモリ (gazebo_shm_spec.hpp) 経由で、外部の ROS 2 ノードと
 * 指令値/状態値を交換する。共有メモリは本クラス(robot_control側)が作成・所有し、
 * ノード側は attach するのみ。制御周期をブロックしないため、
 * 読み書きはメモリコピーのみで即時復帰する。
 */
class GazeboComm : public IDynamixelComm {
public:
    explicit GazeboComm(const std::vector<int>& all_ids);
    ~GazeboComm() override;

    bool OpenPort() override;
    void ClosePort() override;
    bool IsOpen() const override;

    bool InitializeModules(bool& out_any_servo_on) override;

    bool SyncWriteTorque(const std::map<int, bool>& enables) override;
    bool SyncWriteControlCommands(const std::map<int, MotorProfile>& profiles) override;
    bool SyncWriteGoalPosition(const std::map<int, MotorProfile>& profiles) override;
    bool ReadCurrentState(std::vector<MotorState>& states) override;

    bool WriteRegister(int id, int address, int length, int32_t data) override;
    std::optional<int32_t> ReadRegister(int id, int address, int length) override;
    bool SyncWriteRegister(int address, int length, const std::map<int, int32_t>& data_map) override;
    std::map<int, int32_t> SyncReadRegister(const std::vector<int>& ids, int address, int length) override;

private:
    // ID -> 関節インデックス (allIds 内の位置)。範囲外/未登録は -1
    int indexOf(int id) const;
    // キャッシュ済みの指令値を Command ブロックへ seqlock で公開
    void publishCommand();
    // State ブロックを seqlock で取得 (リトライ上限あり)。成功で true
    bool readStateBlock(GzStateBlock& out) const;

    // --- Private Members ---
    std::vector<int> allIds;
    GzShmLayout* layout;
    int shmFd;
    bool isOpen;

    // 最後に送った指令値のキャッシュ (TorqueEnable/InPosition 判定にも使用)
    std::array<double, GZ_NUM_JOINTS>  goalPos;
    std::array<double, GZ_NUM_JOINTS>  goalVel;
    std::array<uint8_t, GZ_NUM_JOINTS> torque;

    // 最後に正常取得できた State と、ストール(更新停止)監視
    GzStateBlock lastGoodState;
    bool hasGoodState;
    uint64_t lastStateSeq;
    int staleCount;

    // レジスタ空間のダミー (Gazebo側にレジスタは無いため)
    dynamixel::dummy::DummyMotorHandler registerSpace;
};

} // namespace robot_control::mid::gazebo

#endif // MID_GAZEBO_COMM_HPP
