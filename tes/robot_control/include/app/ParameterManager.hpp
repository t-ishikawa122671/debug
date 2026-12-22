#ifndef APP_PARAMETER_MANAGER_HPP
#define APP_PARAMETER_MANAGER_HPP

#include "common_types.hpp"
#include "shared_spec.hpp"
#include <mutex>
#include <algorithm>

namespace robot_control::app {

// パラメータ識別キー
// 配列型パラメータも1つのキーとし、アクセス時にインデックスを指定する方式とします
enum class ParamKey {
    // --- RobotParams ---
    JspOvrr,
    JJerkt,
    JAcct,
    JSpRatio,
    TcpJerkt,
    TcpAcct,
    TcpSp,
    TcpOriSp,
    ReachThLv,
    AglTh,
    TcpPoseTh,
    ColDet,
    ColLevel,
    ColTime,    // Array
    ColVelLmt,
    RngMinUser, // Array
    RngMaxUser, // Array
    JDect,
    SpMax,      // Array
    CurLm,      // Array
    TrqCurFac,  // Array
    GerRat,     // Array
    EncCnt1rev, // Array
    JInv,       // Array (Int)
    JDob,
    DobLevel,
    TcpSpLmt,
    CpRngTh,
    
    // --- SystemParams ---
    ServoCurLim,
    BrakeLimCnt,
    BrakeJspdLim,
    // 必要に応じて追加
};

class ParameterManager {
public:
    static ParameterManager& Instance();

    ParameterManager(const ParameterManager&) = delete;
    ParameterManager& operator=(const ParameterManager&) = delete;

// --- デフォルト値ロード (ParameterDefaults.hpp の機能を統合) ---
    void LoadDefaultParams(TargetModule target_module);

    // --- 全体アクセス (リアルタイムループ用: 高速) ---
    // コピーではなく const参照 を返すことでオーバーヘッドを最小化
    const RobotParams& GetRobotParams() const;
    const SystemParams& GetSystemParams() const;

    // --- 全体書き込み (初期化・共有メモリ同期用) ---
    void SetRobotParams(const RobotParams& params);
    void SetSystemParams(const SystemParams& params);

    // --- 個別アクセス (デバッグ・UI用: 柔軟性重視) ---
    // index: 配列型パラメータの場合に使用 (非配列なら0)
    // 戻り値: 成功ならtrue
    bool WriteDouble(ParamKey key, double value, int index = 0);
    double ReadDouble(ParamKey key, int index = 0) const;

    // Int型パラメータ用 (JInvなど)
    bool WriteInt(ParamKey key, int32_t value, int index = 0);
    int32_t ReadInt(ParamKey key, int index = 0) const;

private:
    ParameterManager() = default;
    ~ParameterManager() = default;

    RobotParams robotParams;
    SystemParams sysParams;
    mutable std::mutex paramMutex;
};

} // namespace robot_control::app

#endif // APP_PARAMETER_MANAGER_HPP