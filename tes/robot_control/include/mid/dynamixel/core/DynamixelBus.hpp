#ifndef MID_DYNAMIXEL_CORE_BUS_HPP
#define MID_DYNAMIXEL_CORE_BUS_HPP

#include <vector>
#include <map>
#include <cstdint>

namespace robot_control::mid::dynamixel::core {

class DynamixelBus {
public:
    DynamixelBus() = default;
    ~DynamixelBus() = default;

    std::vector<uint8_t> MakeSyncReadPacket(uint16_t addr, uint16_t len, const std::vector<uint8_t>& ids);
    std::vector<uint8_t> MakeSyncWritePacket(uint16_t addr, uint16_t len, const std::map<int, std::vector<uint8_t>>& id_data_map);
    std::vector<uint8_t> MakeWritePacket(uint8_t id, uint16_t addr, uint16_t len, int32_t data);
    std::vector<uint8_t> MakeReadPacket(uint8_t id, uint16_t addr, uint16_t len);
    
    // 戻り値: 成功時はデータバイト列, 失敗時は空 (またはoptional)
    std::vector<uint8_t> ParseReadPacket(const std::vector<uint8_t>& rx_buf, uint16_t read_len);
    
    // 戻り値: エラーコード (0なら正常, 0以外はHWエラー)
    uint8_t ParseStatusPacket(const std::vector<uint8_t>& rx_buf);
    
    // 戻り値: ID -> データ(payload) のマップ
    std::map<int, std::vector<uint8_t>> ParseSyncReadPacket(const std::vector<uint8_t>& rx_buf, int num_ids, uint16_t read_len);

    unsigned short UpdateCrc(unsigned short crc_accum, const unsigned char* data_blk_ptr, unsigned short data_blk_size);
    void AddCrc(std::vector<uint8_t>& packet);
};

} // namespace robot_control::mid::dynamixel::core

#endif // MID_DYNAMIXEL_CORE_BUS_HPP