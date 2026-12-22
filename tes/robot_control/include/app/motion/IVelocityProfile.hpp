#ifndef APP_MOTION_IVELOCITY_PROFILE_HPP
#define APP_MOTION_IVELOCITY_PROFILE_HPP

namespace robot_control::app::motion {

// プロファイル計算結果 (ある時刻における状態)
struct ProfileState {
    double s;      // 進捗率 (0.0 ～ 1.0)
    double v;      // 正規化速度 (ds/dt) [1/s]
    double a;      // 正規化加速度 (d^2s/dt^2) [1/s^2]
};

// 速度プロファイル・インターフェース
class IVelocityProfile {
public:
    virtual ~IVelocityProfile() = default;

    /**
     * @brief 設定
     * @param distance 移動量（スカラー）
     * @param max_vel 最大速度
     * @param acc_time 加速時間
     * @param start_vel 始点速度 (デフォルト0)
     * @param end_vel 終点速度 (デフォルト0)
     */
    virtual void Config(double distance, double max_vel, double acc_time, 
                        double start_vel = 0.0, double end_vel = 0.0) = 0;
    /**
     * @brief 時刻 t における進捗状態を取得
     */
    virtual ProfileState GetState(double t) const = 0;

    /**
     * @brief 全体の所要時間を取得
     */
    virtual double GetDuration() const = 0;
};

} // namespace robot_control::app::motion

#endif // APP_MOTION_IVELOCITY_PROFILE_HPP