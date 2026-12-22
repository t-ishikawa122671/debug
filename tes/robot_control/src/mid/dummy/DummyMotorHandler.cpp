#include "mid/dynamixel/dummy/DummyMotorHandler.hpp"

namespace robot_control::mid::dynamixel::dummy {

void DummyMotorHandler::Initialize(const std::vector<int>& all_ids, const std::vector<int>& real_ids) {
    states.clear();
    realIds.clear();
    dummyRegisters.clear();

    for (int id : real_ids) {
        realIds.insert(id);
    }

    for (int id : all_ids) {
        MotorState st;
        // 基本ステータスの初期化（構造体のデフォルト値でほぼ0ですが、明示的にクリア）
        st.PositionRad = 0.0;
        st.VelocityRadS = 0.0;
        st.CurrentA = 0.0;
        st.TorqueEnable = false;
        st.HardwareError = 0;
        
        // 拡張ステータスの初期化
        st.IsMoving = false;
        st.InPosition = false;
        st.MovingStatus = 0;
        st.InputVoltage = 0.0;
        st.Temperature = 0.0;
        st.CpuTemperature = 0.0;
        st.TrajectoryPositionRad = 0.0;
        st.TrajectoryVelocityRadS = 0.0;
        st.PwmDuty = 0.0;
        st.TorqueDetection = 0;

        states[id] = st;
    }
}

bool DummyMotorHandler::IsDummy(int id) const {
    return realIds.count(id) == 0;
}

void DummyMotorHandler::SimulateGoalProfile(int id, const MotorProfile& profile) {
    if (states.count(id) == 0) return;

    auto& st = states[id];
    // トルク状態は実機・ダミー問わず指令値を反映（実機は後でReadで上書きされる）
    st.TorqueEnable = profile.TorqueEnable;

    if (IsDummy(id)) {
        // ダミーの場合は即時到達シミュレーション
        st.PositionRad = profile.PositionRad;
        st.VelocityRadS = profile.VelocityRadS;
        st.CurrentA = 0.0;
        
        // 拡張ステータスのダミー挙動（理想応答）
        st.IsMoving = (profile.VelocityRadS != 0.0);
        st.InPosition = true; // 即時到達するため常にTrueとする
        st.HardwareError = 0;
    }
}

void DummyMotorHandler::SimulateTorque(int id, bool enable) {
    if (states.count(id)) {
        states[id].TorqueEnable = enable;
    }
}

void DummyMotorHandler::SyncRealState(int id, const MotorState& state) {
    if (states.count(id)) {
        // 実機から読み取ったステータスで丸ごと上書き
        states[id] = state;
    }
}

std::optional<MotorState> DummyMotorHandler::GetState(int id) const {
    auto it = states.find(id);
    if (it != states.end()) {
        return it->second;
    }
    return std::nullopt;
}

void DummyMotorHandler::WriteRegister(int id, int address, int32_t data) {
    dummyRegisters[id][address] = data;
}

std::optional<int32_t> DummyMotorHandler::ReadRegister(int id, int address) const {
    auto it_id = dummyRegisters.find(id);
    if (it_id != dummyRegisters.end()) {
        auto it_addr = it_id->second.find(address);
        if (it_addr != it_id->second.end()) {
            return it_addr->second;
        }
    }
    return std::nullopt;
}

} // namespace robot_control::mid::dynamixel::dummy