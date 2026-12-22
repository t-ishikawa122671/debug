#ifndef APP_CONFIG_HPP
#define APP_CONFIG_HPP

#include <vector>
#include <string>
#include "common_types.hpp"

namespace robot_control::app {

struct AppConfig {
    // 解析結果として保持するデータ
    std::vector<int> RealIds;       // 実機として扱うIDリスト
    bool UseDefaultParams = false;  // デフォルトパラメータを使用するか
    int TargetCore = -1;

    // 表示用ステータス
    bool IsAllDummy = false;
    bool IsPartialDummy = false;
    TargetModule Module = TargetModule::MicroArm;
    MechanicalModel MechModel = MechanicalModel::MicroArm;
    CommBackend Backend = CommBackend::Hardware; // -gz で Gazebo 共有メモリ通信
    double ControlCycleMs = CONTROL_CYCLE_MS; // デフォルト 5ms
    bool AutoSyncRead = true;    // デフォルト ON
    bool AutoSyncWrite = true;   // デフォルト ON

    /**
     * @brief コマンドライン引数を解析して設定オブジェクトを生成する
     */
    static AppConfig Parse(int argc, char** argv);

    /**
     * @brief 起動バナーと現在のモードを表示する
     */
    void PrintBanner() const;
};

} // namespace robot_control::app

#endif // APP_CONFIG_HPP