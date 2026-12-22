#ifndef MID_DYNAMIXEL_DUMMY_MOTOR_HANDLER_HPP
#define MID_DYNAMIXEL_DUMMY_MOTOR_HANDLER_HPP

#include "mid/IDynamixelComm.hpp"
#include <vector>
#include <map>
#include <set>
#include <optional>

namespace robot_control::mid::dynamixel::dummy {

class DummyMotorHandler {
public:
    DummyMotorHandler() = default;
    ~DummyMotorHandler() = default;

    // 全IDと実機IDを受け取り、内部状態を初期化
    void Initialize(const std::vector<int>& all_ids, const std::vector<int>& real_ids);

    // 対象IDがダミー（実機ではない）かどうかを判定
    bool IsDummy(int id) const;

    // --- シミュレーション・更新処理 ---

    // ダミーモーターに対し、目標プロファイルを与えてシミュレーション状態を更新
    void SimulateGoalProfile(int id, const MotorProfile& profile);
    
    // ダミーモーターのトルク状態をシミュレーション
    void SimulateTorque(int id, bool enable);

    // 実機から取得したステータスで、内部のトラッキング状態を同期上書き
    void SyncRealState(int id, const MotorState& state);

    // 現在の内部状態を取得（実機・ダミー問わず全ID取得可能）
    std::optional<MotorState> GetState(int id) const;

    // --- ダミーレジスタ（メモリアクセスシミュレーション） ---

    void WriteRegister(int id, int address, int32_t data);
    std::optional<int32_t> ReadRegister(int id, int address) const;

private:
    // --- Private Members (キャメルケース、_なし) ---
    std::set<int> realIds;
    std::map<int, MotorState> states;
    
    // [ID][Address] -> Value のダミーメモリ空間
    std::map<int, std::map<int, int32_t>> dummyRegisters;
};

} // namespace robot_control::mid::dynamixel::dummy

#endif // MID_DYNAMIXEL_DUMMY_MOTOR_HANDLER_HPP