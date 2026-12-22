#include "app/Executor.hpp"
#include "app/kinematics/Converter.hpp"
#include "app/ParameterManager.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include <iostream>

namespace robot_control::app {

using namespace kinematics;
using namespace command;

// サーボOFF時の振る舞い (Free / Tracking)
void Executor::tickServoOff(const RobotCurrentState& current_state) {
    // 外部から手で動かされている可能性があるため、
    // 「目標位置」を常に「現在位置」に同期させ続ける。
    // これにより、次にONした時に現在位置から制御が始まる（暴走防止）。
    setpoint.Angles = current_state.Angles;
    setpoint.Vels = {0}; // 速度指令はゼロにしておく
    setpoint.Accs = {0};
}

void Executor::tickWaitServoOn(const RobotCurrentState& current_state) {
    // 1. 位置同期 (暴走防止)
    // 実機のサーボが完全にONになるまでは外力で動く可能性があるため、
    // 目標位置を現在位置に同期し続ける。
    setpoint.Angles = current_state.Angles;
    setpoint.Vels = {0};
    setpoint.Accs = {0};

    // 2. 実機状態の監視
    // current_state.ServoOn は「全軸がONになっているか」を示すフラグ
    if (current_state.ServoOn) {
        // 全軸のサーボONが確認できたら、位置保持のIDLE状態へ遷移
        std::cout << "  -> Transition to IDLE\n";
        state = ExecutorState::IDLE;
        currentExitStatus = ExecutionResult::ExitStatus::FINISHED_SUCCESS;
        
    } else {
        // 3. タイムアウト監視
        servoOnTimer += dt;
        
        if (servoOnTimer > SERVO_ON_TIMEOUT) {
            // 3秒経過しても全軸ONにならなければエラー状態へ遷移
            std::cout << "  -> Transition to ERROR\n";
            state = ExecutorState::ERROR;
            lastErrorMsg = "Servo ON Timeout";
            currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
            
            // 安全のため、全軸のサーボON指令を取り下げる
            for (int i = 0; i < JOINT_NUM_RC; ++i) {
                intent.ServoOnStates[i] = false;
            }
        }
    }
}

void Executor::tickIdle() {
    // IDLE時は、前回の setpoint.Angles をそのまま維持する。
    // ここで current_state を代入してしまうと、外力に負けてドリフトするため更新しない。
    
    setpoint.Vels = {0};
    setpoint.Accs = {0};
}

void Executor::tickMoving() {
    auto point_opt = trajCalc.Tick();
    if (point_opt) {
        const auto& pt = point_opt.value();
        // 1. 軌道計算エラーチェック
        if (!pt.IsValid) {
            state = ExecutorState::ERROR;
            lastErrorMsg = "Motion Planning Failed (IK/Limit)";
            setpoint.Vels = {0}; // 速度0
            // setpoint.Angles は「直前の有効値」を維持するので、その場で停止する挙動になる
            currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
            return;
        }

        // 2. 実行時リミットチェック (念のための二重チェック)
        auto& kine = Kinematics::Instance();
        auto check = kine.CheckJointLimits(pt.Position);
        if (!check.IsValid) {
            state = ExecutorState::ERROR;
            lastErrorMsg = "Runtime Joint Limit Limit: J" + std::to_string(check.ErrorJointId);
            setpoint.Vels = {0};
            currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
            return;
        }
        
        // 3. 速度リミット超過エラー判定
        if (pt.IsSpdErr) {
            state = ExecutorState::ERROR;
            lastErrorMsg = "Motion Planning Failed (SPD Limit Reached)";
            setpoint.Vels = {0}; // 速度0
            currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
            return;
        }

        // 正常時: Setpoint更新
        setpoint.Angles = pt.Position;
        setpoint.Vels = pt.Velocity;
        setpoint.Accs = pt.Acceleration;
    } else {
        // 軌道生成完了 -> 到達確認フェーズへ移行
        state = ExecutorState::WAIT_ARRIVAL;
        arrivalTimer = 0.0;
        
        // 速度・加速度指令はゼロにして位置保持モードにする
        setpoint.Vels = {0};
        setpoint.Accs = {0};
    }
}

void Executor::tickWaitArrival(const RobotCurrentState& current_state) {
    // 1. タイマー更新
    arrivalTimer += dt;

    // 2. 誤差チェック
    bool arrived = true;
    double th_rad = trajCalc.GetConvergenceThreshold();

// --- コンパイルスイッチによる強制偏差判定、またはモジュール別の判定 ---
#ifdef IN_POSITION_DEVIATION_CHECK
    // 【強制偏差判定モード】モジュールに関わらず偏差でチェックする
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        double diff = std::abs(setpoint.Angles[i] - current_state.Angles[i]);
        if (diff > th_rad) {
            arrived = false;
            break;
        }
    }
#else
    // 【通常モード】モジュールの種類に応じて判定ロジックを切り替え
    if (this->targetModule == TargetModule::Dynamixel) {
        // Dynamixel: 目標値と現在値の偏差による判定
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            double diff = std::abs(setpoint.Angles[i] - current_state.Angles[i]);
            if (diff > th_rad) {
                arrived = false;
                break;
            }
        }
    } else {
        // MicroArm: アクチュエータから取得した InPosition フラグによる判定
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            if (!current_state.Actuator.InPosition[i]) {
                arrived = false;
                break;
            }
        }
    }
#endif

    if (arrived) {
        bool needs_high_precision = false;
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            if (intent.HighPrecisionTarget[i] > 0) {
                needs_high_precision = true;
                // 対象軸の高精度制御フラグをここでONにする
                intent.TogglePrecisionControl[i] = 1;
            }
        }

        if (needs_high_precision) {
            // 高精度合わせが必要な場合は、高精度待機状態へ遷移
            std::cout << "  -> Transition to WAIT_HIGH_PRECISION\n";
            state = ExecutorState::WAIT_HIGH_PRECISION;
            highPrecisionTimer = 0.0;
            // ※currentExitStatus はまだ CONTINUE
        } else {
            // 不要な場合は通常通りIDLEへ抜けて完了通知
            std::cout << "  -> Transition to IDLE\n";
            state = ExecutorState::IDLE;
            currentExitStatus = ExecutionResult::ExitStatus::FINISHED_SUCCESS;
        }
    
    } else if (arrivalTimer > ARRIVAL_TIMEOUT) {
        // タイムアウト -> エラー扱い
        state = ExecutorState::ERROR;
        lastErrorMsg = "Position Arrival Timeout";
        setpoint.Angles = current_state.Angles;
        currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
    }
    
    // 待機中は setpoint.Vels = {0} のまま
    // 指令値 (setpoint) は更新しないため、最終値を維持し続ける
}

void Executor::tickWaitHighPrecision(const RobotCurrentState& current_state) {
    highPrecisionTimer += dt;
    bool arrived = true;
    double th_rad = HIGH_PRECISION_THRES_RAD;

    // モジュールごとに判定ロジックを分岐
    if (this->targetModule == TargetModule::Dynamixel) {
        // --- Dynamixel: 従来の偏差判定 ---
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            // 高精度要求が立っている軸のみ判定
            if (intent.HighPrecisionTarget[i] > 0) {
                intent.TogglePrecisionControl[i] = 0;   // トグル信号のため実行中は下げる
                double diff = std::abs(setpoint.Angles[i] - current_state.Angles[i]);
                if (diff > th_rad) {
                    arrived = false;
                    break;
                }
            }
        }
    } else {
        // --- MicroArm: PositionCorrectings フラグによる判定 ---
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            if (intent.HighPrecisionTarget[i] > 0) {
                intent.TogglePrecisionControl[i] = 0;   // トグル信号をリセット

                // 「位置補正実行中」フラグが立っている間は未完了
                if (current_state.Actuator.PositionCorrectings[i]) {
#ifndef HP_IN_POSITION_DEVIATION_CHECK
                    // 【In-Positionビットで判定する場合】
                    if (!current_state.Actuator.InPosition[i]) {
                        arrived = false;
                        break;
                    }
#else
                    // 【偏差で判定する場合】
                    double diff = std::abs(setpoint.Angles[i] - current_state.Angles[i]);
                    if (diff > th_rad) {
                        arrived = false;
                        break;
                    }
#endif
                }
            }
        }
    }

    if (arrived) {
        // 高精度での到達完了 -> IDLEへ遷移しフラグを落とす
        std::cout << "  -> Transition to IDLE (High Precision Finished)\n";
        state = ExecutorState::IDLE;
        currentExitStatus = ExecutionResult::ExitStatus::FINISHED_SUCCESS;
        
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            intent.HighPrecisionTarget[i] = 0;
        }
    } else if (highPrecisionTimer > HIGH_PRECISION_TIMEOUT) {
        // 高精度タイムアウト -> エラー扱いとして停止
        std::cout << "  -> Transition to ERROR (High Precision Timeout)\n";
        state = ExecutorState::ERROR;
        lastErrorMsg = "High Precision Arrival Timeout";
        setpoint.Angles = current_state.Angles;
        currentExitStatus = ExecutionResult::ExitStatus::FINISHED_ERROR;
        
        // フラグクリア
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            intent.HighPrecisionTarget[i] = 0;
        }
    }
}
void Executor::tickManualBrakeRelease(const RobotCurrentState& current_state) {
    // 手動ブレーキが解除されている軸、またはサーボがOFFの軸は外力で動くため、現在位置に同期。
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        if (intent.ManualBrakeControls[i] > 0 || !intent.ServoOnStates[i]) {
            setpoint.Angles[i] = current_state.Angles[i];
        }
    }
    
    setpoint.Vels = {0};
    setpoint.Accs = {0};
}

void Executor::tickStopping() {
    // 簡易停止: 即時IDLEへ (本来は減速処理)
    state = ExecutorState::IDLE;
    setpoint.Vels = {0};
    currentExitStatus = ExecutionResult::ExitStatus::FINISHED_INTERRUPTED;
}

void Executor::tickError(const RobotCurrentState& current_state) {
    // 速度と加速度の指令は安全のためゼロにする
    setpoint.Vels = {0};
    setpoint.Accs = {0};

    // 軸ごとにサーボの実状態を確認し、位置指令の振る舞いを切り替える
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        if (!current_state.Actuator.ServoOnStates[i]) {
            // 【フリーモード】
            // サーボが切れている（ハードウェアエラー等で落ちた）軸は外力で動くため、
            // エラー解除・復帰時の急なジャンプを防ぐべく、目標値を現在の実角度に追従させる。
            setpoint.Angles[i] = current_state.Angles[i];
        } else {
            // 【位置保持(Hold)モード】
            // サーボがONのまま（到達タイムアウトや計算エラー等）の軸は、
            // 目標値を更新せず、直前の指令値をそのまま維持する。
            // ※ここで current_state.Angles で上書きすると、重力等によるわずかなズレが
            // 次の目標値として確定してしまい、結果的にドリフト現象を引き起こすため。
        }
    }
}

}