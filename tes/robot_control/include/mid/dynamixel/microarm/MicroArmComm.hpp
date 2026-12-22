// =========================================================================
// Communication Interface for MicroArm Module
// Revision: 0.1
// Based on: 【アクチュエータドライバFW】コントロールテーブル.csv
// =========================================================================

#ifndef MID_DYNAMIXEL_MICROARM_COMM_HPP
#define MID_DYNAMIXEL_MICROARM_COMM_HPP

#include "mid/IDynamixelComm.hpp"
#include "mid/dynamixel/core/DynamixelPhy.hpp"
#include "mid/dynamixel/core/DynamixelBus.hpp"
#include "mid/dynamixel/dummy/DummyMotorHandler.hpp"
#include <vector>
#include <map>
#include <set>
#include <optional>

namespace robot_control::mid::dynamixel::microarm {

class MicroArmComm : public IDynamixelComm {
public:
    MicroArmComm(const std::vector<int>& all_ids, const std::vector<int>& real_ids);
    ~MicroArmComm() override;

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
    // --- 単位変換ヘルパー ---
    int32_t RadToPulse(double rad) const;
    double PulseToRad(int32_t pulse) const;
    int32_t RadsToVelUnit(double rad_s) const;
    double VelUnitToRads(int32_t val) const;
    int16_t AmpsToCurrUnit(double amps) const;
    double CurrUnitToAmps(int16_t val) const;
    int16_t PercentToPwmUnit(double percent) const;
    double PwmUnitToPercent(int16_t val) const;
    int32_t Rads2ToAccUnit(double rad_s2) const;
    double AccUnitToRads2(int32_t val) const;

    // --- Private Members (キャメルケース、_なし) ---
    core::DynamixelPhy phy;
    core::DynamixelBus bus;
    dummy::DummyMotorHandler dummyHandler;

    std::vector<int> allIds;
    std::set<int> realIds;
    std::map<int, double> invertMap;
    bool isOpen;
};

} // namespace robot_control::mid::dynamixel::microarm

#endif // MID_DYNAMIXEL_MICROARM_COMM_HPP