#include "app/dbg/DebugCmdIf.hpp"
#include "app/dbg/SequenceExecutor.hpp"
#include "mid/SharedMemoryWrapper.hpp"
#include "app/ParameterManager.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "app/kinematics/Converter.hpp"
#include "shared_spec.hpp"

#include <iostream>
#include <iomanip>
#include <limits>
#include <cmath>
#include <vector>
#include <algorithm>
#include <sstream>

namespace robot_control::app {

using namespace mid;
using namespace command;

DebugCmdIf::DebugCmdIf() {
    seqExecutor_ = std::make_unique<dbg::SequenceExecutor>(*this);
}
DebugCmdIf::~DebugCmdIf() {}

// ---------------------------------------------------------------------
// 共通表示: 現在の状態をユーザーフレンドリーな単位で表示
// ---------------------------------------------------------------------
void DebugCmdIf::showCurrentStatus() {
    auto* layout = mid::SharedMemoryWrapper::Instance().GetLayout();
    if (!layout) {
        std::cout << " [Error] Shared Memory not accessible.\n";
        return;
    }

    // 読み取り用ロック
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    // Joints (rad -> deg)
    std::cout << " [Current] Joints(deg): ";
    const auto& j = layout->Robot().current_joint_angles;
    for (int i = 0; i < JOINT_NUM_RC; ++i) {
        std::cout << std::fixed << std::setprecision(2) << (j[i] * RAD2DEG) << " ";
    }
    std::cout << "\n";

    // TCP (m -> mm, rad -> deg)
    std::cout << " [Current] TCP(mm,deg): ";
    const auto& t = layout->Robot().current_tcp_pose;
    auto& conv = kinematics::Converter::Instance();
    auto gui_pose = conv.InternalToGui(t);
    // XYZ
    std::cout << "X:" << gui_pose[0] << " Y:" << gui_pose[1] << " Z:" << gui_pose[2] << " ";
    // RPY
    std::cout << "Rx:" << gui_pose[3] << " Ry:" << gui_pose[4] << " Rz:" << gui_pose[5] << "\n";

    // 姿勢フラグと多回転数の表示 (S,E,W | MT)
    uint8_t s = layout->Robot().shoulder_state;
    uint8_t e = layout->Robot().elbow_state;
    uint8_t w = layout->Robot().wrist_state;
    const auto& mt = layout->Robot().multi_turn_counts;

    auto pf_char = [](uint8_t f, char c0, char c1) { return (f==0)?c0:(f==1)?c1:'?'; };
    
    std::cout << " [Current] Posture: " 
              << pf_char(s, 'F', 'B') << " "
              << pf_char(e, 'U', 'D') << " "
              << pf_char(w, 'N', 'F') << " | MT: ";
    for(int i = 0; i < 6; ++i) {
        std::cout << static_cast<int>(mt[i]) << (i < 5 ? "," : "");
    }
    std::cout << "\n";
}

// ---------------------------------------------------------------------
// 1. サーボON/OFF
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteServoOnOff() {
    std::cout << "--- Servo ON/OFF Command ---\n";
    showCurrentStatus();

    double val;
    if (getUserInputDouble(" > Servo (1:ON, 0:OFF): ", val)) {
        grp_2xxx::ServoOnOff req{};
        req.on_off = (val > 0.5);
        sendCommand(static_cast<uint32_t>(CommandId::ARM_SERVO_CMD), &req, sizeof(req));
    }
}

// ---------------------------------------------------------------------
// 2. Joint Move (PTP)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteJointMove() {
    std::cout << "--- Joint Move Command (PTP) ---\n";
    showCurrentStatus();

    std::vector<double> target_deg;
    if (!getUserInputVector(" > Target J1-J6 [deg] (space separated): ", 6, target_deg)) return;

    double ratio;
    if (!getUserInputDouble(" > Speed Ratio [%] (e.g. 10.0): ", ratio)) ratio = 10.0;
    
    double acc_time;
    if (!getUserInputDouble(" > Acc Time [s] (0 for auto): ", acc_time)) acc_time = 0.25;
    if (acc_time == 0.0) { acc_time = 0.25; }

    // -----------------------------------------------------------------
    // 高精度位置合わせの入力 (2段階)
    // -----------------------------------------------------------------
    char align_c;
    std::cout << " > Use high-precision alignment? (y/n): ";
    std::cin >> align_c;
    // cin >> で入力した後の改行文字をクリア (次のgetlineで空読みしないため)
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    std::vector<double> align_flags(6, 0.0);
    if (align_c == 'y' || align_c == 'Y') {
        getUserInputAxisList(" > Target axes (1-6, comma separated, e.g. 1,2,3): ", align_flags);
    }

    // [要件A] コマンド発行前にパラメータ自体も書き換える
    // 速度オーバーライド(JspOvrr) と 加速時間(JAcct) を更新
    updateRobotParamDouble((int)ParamKey::JspOvrr, ratio);
    updateRobotParamDouble((int)ParamKey::JAcct, acc_time);

    // コマンド送信直前にログ開始を聞く
    askAndStartLog();

    // コマンドパラメータ構築
    grp_2xxx::JointAngleCmd req{};
    for(int i=0; i<6; ++i) {
        req.angles[i] = static_cast<float>(target_deg[i]);
        req.high_precision_target[i] = (align_flags[i] > 0.5);
    }
    req.relax_threshold = false; // デフォルト設定

    sendCommand(static_cast<uint32_t>(CommandId::JOINT_ANGLE_CMD), &req, sizeof(req));
}

// ---------------------------------------------------------------------
// 3,4. TCP Move (PTP/LIN)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteTcpMove(bool is_linear) {
    std::string mode_str = is_linear ? "Linear(LIN)" : "PTP";
    std::cout << "--- TCP Move Command (" << mode_str << ") ---\n";
    showCurrentStatus();

    std::vector<double> target_pose;
    if (!getUserInputVector(" > Target X Y Z Rx Ry Rz [mm, deg]: ", 6, target_pose)) return;

    double speed;
    std::string spd_prompt = is_linear ? " > Speed [mm/s]: " : " > Speed Ratio [%]: ";
    if (!getUserInputDouble(spd_prompt, speed)) speed = 10.0;

    double acc_time;
    if (!getUserInputDouble(" > Acc Time [s] (0 for auto): ", acc_time)) acc_time = 0.25;
    if (acc_time == 0.0) { acc_time = 0.25; }

    uint8_t s = 2, e = 2, w = 2;
    std::vector<double> mt_flags(6, 2.0); // 未定(2)で初期化

    char pf_c;
    std::cout << " > Specify posture flags? (y/n) [Default: 2 (Unspecified)]: ";
    std::cin >> pf_c;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (pf_c == 'y' || pf_c == 'Y') {
        int tmp;
        if (getUserInputInt(" > Shoulder (0:Front, 1:Back, 2:Unspec): ", tmp)) s = static_cast<uint8_t>(tmp);
        if (getUserInputInt(" > Elbow    (0:Up, 1:Down, 2:Unspec): ", tmp)) e = static_cast<uint8_t>(tmp);
        if (getUserInputInt(" > Wrist    (0:NonFlp, 1:Flip, 2:Unspec): ", tmp)) w = static_cast<uint8_t>(tmp);
        getUserInputVector(" > Multi-turn MT1-MT6 (space separated, e.g. 0 0 0 0 0 0): ", 6, mt_flags);
    }

    // -----------------------------------------------------------------
    // 高精度位置合わせの入力 (2段階)
    // -----------------------------------------------------------------
    char align_c;
    std::cout << " > Use high-precision alignment? (y/n): ";
    std::cin >> align_c;
    // cin >> で入力した後の改行文字をクリア (次のgetlineで空読みしないため)
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    std::vector<double> align_flags(6, 0.0);
    if (align_c == 'y' || align_c == 'Y') {
        getUserInputAxisList(" > Target axes (1-6, comma separated, e.g. 1,2,3): ", align_flags);
    }

    // [要件A] パラメータ書き換え
    if (is_linear) {
        // LIN動作: TcpSp (mm/s)
        updateRobotParamDouble((int)ParamKey::TcpSp, speed); 
        updateRobotParamDouble((int)ParamKey::TcpAcct, acc_time);
    } else {
        // PTP動作: TCP PTP用のパラメータがあれば更新 (今回はJspOvrr等を流用またはTcpSpRatio等を想定)
        // ここでは共通の速度オーバーライドを更新しておく
        updateRobotParamDouble((int)ParamKey::JspOvrr, speed);
    }

    // コマンド送信直前にログ開始を聞く
    askAndStartLog();
    
    // コマンドパラメータ構築
    grp_2xxx::TcpPoseCmd req{};
    req.x = static_cast<float>(target_pose[0]);
    req.y = static_cast<float>(target_pose[1]);
    req.z = static_cast<float>(target_pose[2]);
    req.a = static_cast<float>(target_pose[3]);
    req.b = static_cast<float>(target_pose[4]);
    req.c = static_cast<float>(target_pose[5]);
    req.coord_mode = 0; // BaseAbs
    req.interp_mode = is_linear ? 1 : 0; // 0:Joint, 1:Linear
    req.relax_threshold = false;
    req.shoulder_state = s;
    req.elbow_state = e;
    req.wrist_state = w;
    for(int i=0; i<6; ++i) {
        req.multi_turn[i] = static_cast<int8_t>(mt_flags[i]);
        req.high_precision_target[i] = align_flags[i];
    }

    sendCommand(static_cast<uint32_t>(CommandId::TCP_POSE_CMD), &req, sizeof(req));
}

// ---------------------------------------------------------------------
// X. Jog Inching (JOG)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteJogInching() {
    std::cout << "--- Jog Inching Command ---\n";
    showCurrentStatus();

    // 1. 座標系の選択
    double coord_in;
    if (!getUserInputDouble(" > Coord Select (1:Base, 2:Joint): ", coord_in)) return;
    uint8_t coord_select = static_cast<uint8_t>(coord_in);
    
    if (coord_select != 1 && coord_select != 2) {
        std::cout << " [Error] Tool coordinate (0) or invalid value is not supported yet.\n";
        return;
    }

    // 2. ステップ量の選択
    std::cout << "   [Step Options]\n"
              << "     1: 10.0,  2: 5.0,   3: 2.0,   4: 1.0  [mm/deg]\n"
              << "   101:  0.1, 102: 0.01                    [mm/deg]\n";
    double step_in;
    if (!getUserInputDouble(" > Step Select: ", step_in)) return;
    uint8_t step_select = static_cast<uint8_t>(step_in);

    // 3. 各軸の動作方向設定 (-1, 0, 1)
    std::vector<double> motion_vec;
    std::string prompt_str = (coord_select == 1) ? 
        " > Motion Settings X Y Z Rx Ry Rz (-1, 0, 1 space separated): " : 
        " > Motion Settings J1-J6 (-1, 0, 1 space separated): ";
    
    if (!getUserInputVector(prompt_str, 6, motion_vec)) return;

    // 4. 速度オーバーライド
    double ratio;
    if (!getUserInputDouble(" > Speed Ratio [%] (e.g. 10.0): ", ratio)) ratio = 10.0;

    // [要件A] コマンド発行前にパラメータ自体も書き換える
    // JOGインチングは内部的にPTPとして処理されるため、JspOvrrを更新する
    updateRobotParamDouble((int)ParamKey::JspOvrr, ratio);

    // コマンド送信直前にログ開始を聞く
    askAndStartLog();

    // コマンドパラメータ構築
    command::grp_2xxx::JogInchingCmd req{};
    req.coord_select = coord_select;
    req.step_select = step_select;
    for(int i = 0; i < 6; ++i) {
        // 入力されたdoubleをint8_t(-1, 0, 1)にキャストして格納
        req.motion_settings[i] = static_cast<int8_t>(motion_vec[i]);
    }

    // コマンド送信
    sendCommand(static_cast<uint32_t>(command::CommandId::JOG_INCHING_CMD), &req, sizeof(req));
}

// ---------------------------------------------------------------------
// CP Motion Commands
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteCpAddWaypoint() {
    std::cout << "--- CP Add Waypoint ---\n";
    
    int type;
    if (!getUserInputInt(" > Motion Type (0:PTP_JOINT, 1:PTP_POSE, 2:LIN): ", type)) return;

    std::vector<double> target;
    if (type == 0) {
        if (!getUserInputVector(" > Target J1-J6 [deg] (space separated): ", 6, target)) return;
    } else {
        if (!getUserInputVector(" > Target X Y Z Rx Ry Rz [mm, deg]: ", 6, target)) return;
    }

    double th_ratio;
    if (!getUserInputDouble(" > Blend Threshold Ratio (default 1.0): ", th_ratio)) th_ratio = 1.0;

    uint8_t s = 2, e = 2, w = 2;
    std::vector<double> mt_flags(6, 2.0);
    
    if (type != 0) {
        char pf_c;
        std::cout << " > Specify posture flags? (y/n) [Default: 2 (Unspecified)]: ";
        std::cin >> pf_c;
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

        if (pf_c == 'y' || pf_c == 'Y') {
            int tmp;
            if (getUserInputInt(" > Shoulder (0:Front, 1:Back, 2:Unspec): ", tmp)) s = static_cast<uint8_t>(tmp);
            if (getUserInputInt(" > Elbow    (0:Up, 1:Down, 2:Unspec): ", tmp)) e = static_cast<uint8_t>(tmp);
            if (getUserInputInt(" > Wrist    (0:NonFlp, 1:Flip, 2:Unspec): ", tmp)) w = static_cast<uint8_t>(tmp);
            getUserInputVector(" > Multi-turn MT1-MT6 (space separated, e.g. 0 0 0 0 0 0): ", 6, mt_flags);
        }
    }

    grp_2xxx::CpAddWaypointCmd req{};
    req.motion_type = static_cast<uint8_t>(type);
    for(int i = 0; i < 6; ++i) {
        req.target[i] = static_cast<float>(target[i]);
    }
    req.blend_ratio = static_cast<float>(th_ratio);
    req.coord_mode = 0;
    req.interp_mode = (type == 2) ? 1 : 0;
    req.shoulder_state = s;
    req.elbow_state = e;
    req.wrist_state = w;
    for(int i=0; i<6; ++i) {
        req.multi_turn[i] = static_cast<int8_t>(mt_flags[i]);
    }

    sendCommand(static_cast<uint32_t>(CommandId::CP_ADD_WAYPOINT_CMD), &req, sizeof(req));
}

void DebugCmdIf::ExecuteCpExecute() {
    std::cout << "--- CP Execute Command ---\n";
    askAndStartLog();

    grp_2xxx::CpExecuteCmd req{};
    for(int i=0; i<6; ++i) req.high_precision_target[i] = false;
    sendCommand(static_cast<uint32_t>(CommandId::CP_EXECUTE_CMD), &req, sizeof(req));
}

void DebugCmdIf::ExecuteCpClearWaypoint() {
    std::cout << "--- CP Clear Waypoint ---\n";
    
    int mode;
    if (!getUserInputInt(" > Mode (0: All Clear, 1: Remove Last): ", mode)) return;

    grp_2xxx::CpClearWaypointCmd req{};
    req.clear_mode = static_cast<uint8_t>(mode);
    sendCommand(static_cast<uint32_t>(CommandId::CP_CLEAR_WAYPOINT_CMD), &req, sizeof(req));
}

// ---------------------------------------------------------------------
// 5. Error Reset
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteErrorReset() {
    std::cout << "--- Error Reset Command ---\n";
    showCurrentStatus();

    char c;
    std::cout << " > Execute Error Reset? (y/n): ";
    std::cin >> c;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (c == 'y' || c == 'Y') {
        sendCommand(static_cast<uint32_t>(CommandId::ERROR_RESET_CMD)); // 引数なし
    } else {
        std::cout << " [Info] Cancelled.\n";
    }
}

// ---------------------------------------------------------------------
// 手動ブレーキ制御 (BRAKE_CTRL_CMD)
// ---------------------------------------------------------------------
void DebugCmdIf::ExecuteBrakeControl() {
    std::cout << "--- Manual Brake Control ---\n";
    showCurrentStatus();

    char mode_c;
    std::cout << " > Release any brakes? (y: Release specific axes, n: Lock ALL axes): ";
    std::cin >> mode_c;
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    grp_2xxx::BrakeCtrlCmd req{};
    if (mode_c == 'y' || mode_c == 'Y') {
        std::vector<double> release_flags(6, 0.0);
        if (getUserInputAxisList(" > Target axes to RELEASE (1-6, comma separated, e.g. 1,2,3): ", release_flags)) {
            for(int i = 0; i < 6; ++i) {
                req.brake_on_off[i] = (release_flags[i] < 0.5); // TRUE:作動(ロック), FALSE:解除
            }
        } else {
            return;
        }
    } else {
        std::cout << " [Info] Engaging ALL brakes (locking).\n";
        for(int i = 0; i < 6; ++i) req.brake_on_off[i] = true;
    }

    sendCommand(static_cast<uint32_t>(CommandId::BRAKE_CTRL_CMD), &req, sizeof(req));
}

// ---------------------------------------------------------------------
// 共通: コマンド送信
// ---------------------------------------------------------------------
bool DebugCmdIf::sendCommand(uint32_t cmd_id, const void* payload_data, size_t payload_size, uint32_t* out_trans_id) {
    auto& shm = mid::SharedMemoryWrapper::Instance();
    auto* layout = shm.GetLayout();
    if (!layout) return false;

    auto& q = layout->CmdQueue().arm_ctrl.queue;
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    uint32_t head = q.head.load();
    uint32_t tail = q.tail.load();
    uint32_t next_tail = (tail + 1) % CMD_QUEUE_CAPACITY;

    if (next_tail == head) {
        std::cout << " [Error] Command Queue Full!\n";
        return false;
    }

    uint32_t trans_id = getNextTransactionId();
    if (out_trans_id != nullptr) {
        *out_trans_id = trans_id;
    }

    q.buffer[tail].cmd_id = cmd_id;
    q.buffer[tail].transaction_id = trans_id;
    
    // ペイロードをゼロクリアしてバイナリコピー
    std::memset(q.buffer[tail].payload, 0, sizeof(q.buffer[tail].payload));
    if (payload_data != nullptr && payload_size > 0) {
        size_t copy_size = std::min(payload_size, sizeof(q.buffer[tail].payload));
        std::memcpy(q.buffer[tail].payload, payload_data, copy_size);
    }
    
    q.tail.store(next_tail);
    
    std::cout << " [Success] Command Sent (ID: 0x" << std::hex << cmd_id << std::dec 
              << ", TransID: " << trans_id << ")\n";
    return true;
}

bool DebugCmdIf::sendCommand(uint32_t cmd_id, uint32_t* out_trans_id) {
    return sendCommand(cmd_id, nullptr, 0, out_trans_id);
}

// ---------------------------------------------------------------------
// コマンド結果の表示 (Result QueueのPOP)
// ---------------------------------------------------------------------
void DebugCmdIf::ShowCommandResults() {
    auto& shm = mid::SharedMemoryWrapper::Instance();
    auto* layout = shm.GetLayout();
    if (!layout) {
        std::cout << " [Error] Shared Memory not accessible.\n";
        return;
    }

    // ロック取得 (読み出しとHead更新のため)
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    // 結果キューへの参照
    // ※ 注意: 変数名 'result_queue' は shared_spec.hpp の定義に合わせてください
    auto& q = layout->CmdQueue().arm_ctrl.result_queue;

    uint32_t head = q.head.load();
    uint32_t tail = q.tail.load();

    if (head == tail) {
        std::cout << " [Info] No new command results.\n";
        return;
    }

    std::cout << "--- Command Execution Results ---\n";
    std::cout << " CMD_ID | Result | Transaction ID \n";
    std::cout << "--------|--------|----------------\n";

    while (head != tail) {
        const auto& res = q.buffer[head];
        std::cout << " 0x" << std::hex << std::setw(4) << std::setfill('0') << res.target_cmd_id 
                  << " | " << std::dec << std::setw(6) << std::setfill(' ') << res.result_code
                  << " | (TransID: " << res.transaction_id << ")";

        // レジスタアクセス結果ならペイロードをキャストして表示
        if (res.target_cmd_id == static_cast<uint32_t>(CommandId::REG_SYNC_READ_REQ)) {
            auto* p = reinterpret_cast<const grp_2xxx::RegSyncReadRes*>(res.payload);
            std::cout << " | Vals: ";
            for(int i=0; i<6; ++i) std::cout << p->read_data[i] << " ";
        } else if (res.target_cmd_id == static_cast<uint32_t>(CommandId::REG_READ_REQ)) {
            auto* p = reinterpret_cast<const grp_2xxx::RegReadRes*>(res.payload);
            std::cout << " | Val: " << p->read_data;
        } else if (res.message[0] != '\0') {
            std::cout << " | Msg: " << res.message;
        }
        std::cout << "\n";

        head = (head + 1) % CMD_QUEUE_CAPACITY;
    }

    // 更新したHeadを書き戻す (Pop完了)
    q.head.store(head);
    std::cout << "---------------------------------\n";
}

// ---------------------------------------------------------------------
// シーケンス制御コマンド
// ---------------------------------------------------------------------
void DebugCmdIf::CmdSeq(const std::string& filename, bool loop, bool ignore_errors) {
    if (seqExecutor_) {
        // 開始前に古い結果をクリアしておく
        ClearCommandResults();
        // 開始処理 (別スレッド起動)
        seqExecutor_->Start(filename, loop, ignore_errors); // [変更]
    }
}

void DebugCmdIf::CmdAbort() {
    if (seqExecutor_) {
        // 中断フラグを立てるのみ
        seqExecutor_->Abort();
    }
}

bool DebugCmdIf::IsSequenceRunning() const {
    return (seqExecutor_ && seqExecutor_->IsRunning());
}

void DebugCmdIf::ClearCommandResults() {
    auto& shm = mid::SharedMemoryWrapper::Instance();
    auto* layout = shm.GetLayout();
    if (!layout) return;

    // ロック取得
    boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);

    auto& q = layout->CmdQueue().arm_ctrl.result_queue;

    uint32_t head = q.head.load();
    uint32_t tail = q.tail.load();

    if (head != tail) {
        // 表示せずに、Headを一気にTailまで進める (全て読み捨て)
        q.head.store(tail);
        std::cout << " [Info] Cleared pending command results.\n";
    }
}

// ---------------------------------------------------------------------
// パラメータ設定 (独立化)
// ---------------------------------------------------------------------
void DebugCmdIf::SetVelocity(double val) {
    std::cout << " [Seq] Speed Ratio set to: " << val << " %\n";
    updateRobotParamDouble((int)ParamKey::JspOvrr, val);
}

void DebugCmdIf::SetSpeed(double val) {
    std::cout << " [Seq] Speed set to: " << val << " [mm/s] \n";
    updateRobotParamDouble((int)ParamKey::TcpSp, val);
}

void DebugCmdIf::SetAccTime(double val) {
    std::cout << " [Seq] Acc Time set to: " << val << " s\n";
    updateRobotParamDouble((int)ParamKey::JAcct, val);
}

void DebugCmdIf::SetTcpAccTime(double val) {
    std::cout << " [Seq] Tcp Acc Time set to: " << val << " s\n";
    updateRobotParamDouble((int)ParamKey::TcpAcct, val);
}

void DebugCmdIf::SetCpRange(double val) {
    std::cout << " [Seq] CP Range set to: " << val << " [mm]\n";
    updateRobotParamDouble((int)ParamKey::CpRngTh, val);
}

// ---------------------------------------------------------------------
// スクリプトからのコマンド実行
// ---------------------------------------------------------------------
bool DebugCmdIf::ExecuteFromScript(const std::vector<std::string>& tokens, uint32_t& out_cmd_id, bool& out_needs_wait) {
    if (tokens.empty()) return true;

    std::string cmd = tokens[0];
    out_needs_wait = false;

    // --- MVJ (Move Joint) ---
    // CSV: MVJ, j1, j2, j3, j4, j5, j6
    if (cmd == "MVJ") {
        if (tokens.size() < 1 + JOINT_NUM_RC) {
            std::cerr << " [Seq] Error: MVJ needs 6 args.\n";
            return false;
        }

        std::vector<double> target_deg(JOINT_NUM_RC);
        try {
            for(int i=0; i<JOINT_NUM_RC; ++i) target_deg[i] = std::stod(tokens[1+i]);
        } catch (...) { return false; }

        grp_2xxx::JointAngleCmd req{};
        for(int i=0; i<JOINT_NUM_RC; ++i) {
            req.angles[i] = static_cast<float>(target_deg[i]);
            req.high_precision_target[i] = false;
        }
        req.relax_threshold = false;

        uint32_t cmdId = static_cast<uint32_t>(CommandId::JOINT_ANGLE_CMD);
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        out_needs_wait = true;
        return true;
    }

    // --- MVT (Move TCP) or MVL (Move Linear)---
    // CSV: MVT or MVL, x, y, z, rx, ry, rz
    else if (cmd == "MVT" || cmd == "MVL") {
        if (tokens.size() < 1 + 6) return false;
        std::vector<double> target_pose(6);
        try {
            for(int i=0; i<6; ++i) target_pose[i] = std::stod(tokens[1+i]);
        } catch (...) { return false; }

        // 1. コマンドパラメータ構築
        grp_2xxx::TcpPoseCmd req{};
        for(int i=0; i<6; ++i) {
            // XYZABC の順
            float val = static_cast<float>(target_pose[i]);
            if(i==0) req.x = val; else if(i==1) req.y = val; else if(i==2) req.z = val;
            else if(i==3) req.a = val; else if(i==4) req.b = val; else if(i==5) req.c = val;
        }
        req.coord_mode = 0; 
        req.interp_mode = (cmd == "MVL") ? 1 : 0; 
        req.relax_threshold = false;
        req.shoulder_state = 2; 
        req.elbow_state = 2; 
        req.wrist_state = 2;
        for(int i=0; i<6; ++i) { 
            req.multi_turn[i] = 2; 
            req.high_precision_target[i] = false; 
        }

        // トークンが多い場合は S, E, W をパース (計10トークン以上)
        if (tokens.size() >= 10) {
            try {
                req.shoulder_state = static_cast<uint8_t>(std::stoi(tokens[7]));
                req.elbow_state    = static_cast<uint8_t>(std::stoi(tokens[8]));
                req.wrist_state    = static_cast<uint8_t>(std::stoi(tokens[9]));
            } catch (...) { std::cerr << " [Seq] Warn: Failed to parse S,E,W.\n"; }
        }
        // さらにトークンが多い場合は多回転(MT1~MT6)もパース (計16トークン以上)
        if (tokens.size() >= 16) {
            try {
                for(int i=0; i<6; ++i) {
                    req.multi_turn[i] = static_cast<int8_t>(std::stoi(tokens[10+i]));
                }
            } catch (...) { std::cerr << " [Seq] Warn: Failed to parse MT.\n"; }
        }

        uint32_t cmdId = static_cast<uint32_t>(CommandId::TCP_POSE_CMD); 
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        out_needs_wait = true;
        return true;
    }

    // --- CP_ADD (WayPoint追加) ---
    // CSV: CP_ADD, <type(0/1/2)>, <v1>, <v2>, <v3>, <v4>, <v5>, <v6>, [th_ratio]
    else if (cmd == "CP_ADD") {
        if (tokens.size() < 8) return false;
        grp_2xxx::CpAddWaypointCmd req{};
        uint8_t mode = static_cast<uint8_t>(std::stod(tokens[1]));
        req.motion_type = (mode == 2) ? 1 : mode;
        for(int i=0; i<6; ++i) req.target[i] = static_cast<float>(std::stod(tokens[2+i]));
        req.blend_ratio = (tokens.size() >= 9) ? static_cast<float>(std::stod(tokens[8])) : 1.0f;
        req.interp_mode = (mode == 2) ? 1 : 0;
        req.coord_mode = 0; 
        req.shoulder_state = 2; 
        req.elbow_state = 2; 
        req.wrist_state = 2;
        for(int i=0; i<6; ++i) req.multi_turn[i] = 2;
        // トークンが多い場合は S, E, W をパース (th_ratioも含めて計12トークン以上)
        if (tokens.size() >= 12) {
            try {
                req.shoulder_state = static_cast<uint8_t>(std::stoi(tokens[9]));
                req.elbow_state    = static_cast<uint8_t>(std::stoi(tokens[10]));
                req.wrist_state    = static_cast<uint8_t>(std::stoi(tokens[11]));
            } catch (...) { std::cerr << " [Seq] Warn: Failed to parse S,E,W for CP.\n"; }
        }
        // さらにトークンが多い場合は多回転(MT1~MT6)もパース (計18トークン以上)
        if (tokens.size() >= 18) {
            try {
                for(int i=0; i<6; ++i) {
                    req.multi_turn[i] = static_cast<int8_t>(std::stoi(tokens[12+i]));
                }
            } catch (...) { std::cerr << " [Seq] Warn: Failed to parse MT for CP.\n"; }
        }

        uint32_t cmdId = static_cast<uint32_t>(CommandId::CP_ADD_WAYPOINT_CMD);
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        out_needs_wait = false;
        return true;
    }

    // --- CP_EXEC (CP実行) ---
    // CSV: CP_EXEC
    else if (cmd == "CP_EXEC") {
        grp_2xxx::CpExecuteCmd req{};
        for(int i=0; i<6; ++i) req.high_precision_target[i] = false;
        uint32_t cmdId = static_cast<uint32_t>(CommandId::CP_EXECUTE_CMD);
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        out_needs_wait = true;
        return true;
    }

    // --- CP_CLR (WayPointクリア) ---
    // CSV: CP_CLR, <mode(0/1)>
    else if (cmd == "CP_CLR") {
        if (tokens.size() < 2) return false;
        grp_2xxx::CpClearWaypointCmd req{};
        req.clear_mode = static_cast<uint8_t>(std::stod(tokens[1]));
        uint32_t cmdId = static_cast<uint32_t>(CommandId::CP_CLEAR_WAYPOINT_CMD);
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        out_needs_wait = false;
        return true;
    }
    
    // --- パラメータ設定 ---
    else if (cmd == "SET_VEL") {
        if (tokens.size() < 2) return false;
        try { SetVelocity(std::stod(tokens[1])); } catch (...) { return false; }
        return true;
    }
    else if (cmd == "SET_SPD") {
        if (tokens.size() < 2) return false;
        try { SetSpeed(std::stod(tokens[1])); } catch (...) { return false; }
        return true;
    }
    else if (cmd == "SET_ACC") {
        if (tokens.size() < 2) return false;
        try { SetAccTime(std::stod(tokens[1])); } catch (...) { return false; }
        return true;
    }
    else if (cmd == "SET_TCPACC") {
        if (tokens.size() < 2) return false;
        try { SetTcpAccTime(std::stod(tokens[1])); } catch (...) { return false; }
        return true;
    }
    else if (cmd == "SET_CP_RANGE") {
        if (tokens.size() < 2) return false;
        try { SetCpRange(std::stod(tokens[1])); } catch (...) { return false; }
        return true;
    }
    
    // --- SERVO (ON/OFF) ---
    // CSV: SERVO, ON or SERVO, OFF
    else if (cmd == "SERVO") {
        if (tokens.size() < 2) return false;
        std::string mode = tokens[1];
        
        grp_2xxx::ServoOnOff req{};
        req.on_off = (mode == "ON" || mode == "on" || mode == "1");
        uint32_t cmdId = static_cast<uint32_t>(CommandId::ARM_SERVO_CMD);
        uint32_t trans_id = 0;
        sendCommand(cmdId, &req, sizeof(req), &trans_id);
        out_cmd_id = trans_id;  // 発行されたトランザクションIDを返す
        return true;
    }

    // ---------------------------------------------------------------------
    // DLOG (Data Log 操作)
    // CSV: DLOG, ST (Start) / ED (End/Stop) / DP (Dump)
    // ---------------------------------------------------------------------
    else if (cmd == "DLOG") {
        if (tokens.size() < 2) return false;
        std::string action = tokens[1];
        
        if (action == "ST" || action == "st") {
            if (logStartCallback_) logStartCallback_();
        } 
        else if (action == "ED" || action == "ed") {
            if (logStopCallback_) logStopCallback_();
        } 
        else if (action == "DP" || action == "dp") {
            if (logDumpCallback_) logDumpCallback_();
        } 
        else {
            std::cout << " [Seq] Unknown DLOG action: " << action << "\n";
            return false;
        }
        return true;
    }

    return false;
}

// ---------------------------------------------------------------------
// 結果待ち合わせ
// ---------------------------------------------------------------------
bool DebugCmdIf::WaitForResult(uint32_t target_trans_id, 
                               std::function<bool()> abort_check, 
                               int32_t& out_code,
                               std::string& out_msg,
                               std::vector<uint8_t>* out_payload) {
    auto& shm = SharedMemoryWrapper::Instance();
    auto* layout = shm.GetLayout();
    if (!layout) return false;

    const int POLL_MS = 10;
    out_code = -1; // 初期値
    out_msg.clear();
    if (out_payload) out_payload->clear();

    while (true) {
        if (abort_check()) return false;

        bool found = false;

        {
            // ロック取得
            boost::interprocess::scoped_lock<boost::interprocess::interprocess_mutex> lock(layout->Header().mutex);
            auto& q = layout->CmdQueue().arm_ctrl.result_queue;

            uint32_t head = q.head.load();
            uint32_t tail = q.tail.load();

            // キューにデータがある間ループ
            while (head != tail) {
                const auto& res = q.buffer[head];
                uint32_t next_head = (head + 1) % CMD_QUEUE_CAPACITY;

                // ターゲットIDと一致するか確認
                if (res.transaction_id == target_trans_id) {
                    found = true;
                    out_code = res.result_code;
                    
                    // 要求されていればペイロード全体をバイナリコピー
                    if (out_payload) {
                        out_payload->assign(res.payload, res.payload + sizeof(res.payload));
                    }
                    
                    // バイナリデータ時の文字化け防止対策
                    if (res.message[0] != '\0') {
                        bool is_printable = true;
                        // 先頭の数文字をチェックし、印字不可能なバイナリ値が含まれていないか確認
                        for(int i = 0; i < 10 && res.message[i] != '\0'; ++i) {
                            if (static_cast<unsigned char>(res.message[i]) < 32 || 
                                static_cast<unsigned char>(res.message[i]) > 126) {
                                is_printable = false;
                                break;
                            }
                        }

                        if (is_printable) {
                            // 文字列として安全な場合のみコピー (旧message領域は120byte)
                            char msg_buf[128] = {0};
                            std::strncpy(msg_buf, res.message, 120);
                            msg_buf[120] = '\0';
                            out_msg = std::string(msg_buf);
                        } else {
                            // バイナリ構造体が入っていると判定
                            out_msg = "[Binary Payload Attached]";
                        }
                    }

                    // 見つかったのでHeadを進めて(Popして)ループを抜ける
                    head = next_head;
                    break;
                }
                
                // 一致しない場合（古い結果など）は読み捨てる
                head = next_head;
            }

            // 更新したHeadを書き戻す (Pop完了)
            q.head.store(head);
        }

        if (found) {
            if (out_code == 0) {
                // 成功
                return true;
            } else {
                // エラー
                std::cerr << " [Seq] Cmd Error (Code " << out_code << "): " << out_msg << "\n";
                return false;
            }
        }

        // まだ結果が来ていない -> 待機
        std::this_thread::sleep_for(std::chrono::milliseconds(POLL_MS));
    }
}

// ---------------------------------------------------------------------
// 共通: パラメータ書き換え (ParameterManager利用)
// ---------------------------------------------------------------------
void DebugCmdIf::updateRobotParamDouble(int param_key_id, double value, int index) {
    // ParamKey型へのキャスト
    ParamKey key = static_cast<ParamKey>(param_key_id);
    
    // 1. ParameterManager のローカルキャッシュを更新
    if (ParameterManager::Instance().WriteDouble(key, value, index)) {
        
        // 2. 更新されたパラメータを共有メモリ(マスター)へ書き戻す
        mid::SharedMemoryWrapper::Instance().SetParamsToShm(
            ParameterManager::Instance().GetRobotParams(),
            ParameterManager::Instance().GetSystemParams()
        );

        std::cout << " [Param] Updated ParamID:" << param_key_id << " to " << value << " (Synced to SHM)\n";
    } else {
        std::cout << " [Param] Failed to update ParamID:" << param_key_id << "\n";
    }
}

// ---------------------------------------------------------------------
// 入力補助
// ---------------------------------------------------------------------
bool DebugCmdIf::getUserInputDouble(const std::string& prompt, double& out_val) {
    std::cout << prompt;
    if (std::cin >> out_val) {
        // 入力後の改行文字をクリアしないと次の入力でスキップされる可能性があるが、
        // 呼び出し元で行う設計にするか、ここで clear しておく。
        // ここでは連続入力に対応するため改行までは捨てないが、
        // コマンド処理終了時に ignore することにする。
        return true;
    }
    std::cin.clear();
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    return false;
}

bool DebugCmdIf::getUserInputVector(const std::string& prompt, int count, std::vector<double>& out_vec) {
    // プロンプト文言を少し親切に変更 (任意)
    std::string new_prompt = prompt;
    if (new_prompt.find("space separated") != std::string::npos) {
        new_prompt.replace(new_prompt.find("space separated"), 15, "comma/space separated");
    }
    std::cout << new_prompt;
    
    out_vec.clear();

    std::string line;
    // 1行まるごと入力を受け取る
    if (!std::getline(std::cin >> std::ws, line)) {
        return false;
    }

    // カンマをスペースに置換 (CSV形式のコピペ対応)
    std::replace(line.begin(), line.end(), ',', ' ');

    std::stringstream ss(line);
    double val;
    for (int i = 0; i < count; ++i) {
        if (ss >> val) {
            out_vec.push_back(val);
        } else {
            // 数値が足りない、または解釈できない文字が含まれていた場合
            std::cout << " [Error] Invalid Input format. Expected " << count << " values.\n";
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------------
// 軸リストの入力補助 (例: "1, 2, 3" -> [1.0, 1.0, 1.0, 0.0, 0.0, 0.0])
// ---------------------------------------------------------------------
bool DebugCmdIf::getUserInputAxisList(const std::string& prompt, std::vector<double>& out_flags) {
    out_flags.assign(6, 0.0); // 6軸分を0.0で初期化
    std::cout << prompt;
    
    std::string line;
    if (!std::getline(std::cin, line)) {
        return false;
    }

    // カンマをスペースに置換
    std::replace(line.begin(), line.end(), ',', ' ');
    std::stringstream ss(line);
    
    int axis;
    while (ss >> axis) {
        if (axis >= 1 && axis <= 6) {
            out_flags[axis - 1] = 1.0;
        } else {
            std::cout << " [Warn] Invalid axis ignored: " << axis << "\n";
        }
    }
    return true;
}

void DebugCmdIf::askAndStartLog() {
    if (!logStartCallback_) return; // コールバック未登録なら何もしない

    char c;
    std::cout << " > Start Data Log? (y/n): ";
    std::cin >> c;
    // バッファクリア (次の入力に影響しないように)
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

    if (c == 'y' || c == 'Y') {
        std::cout << " [Info] Triggering Data Log...\n";
        logStartCallback_(); // 登録された関数(cmdDlogStart)を実行
    }
}

bool DebugCmdIf::getUserInputInt(const std::string& prompt, int& out_val) {
    std::cout << prompt;
    if (std::cin >> out_val) {
        return true;
    }
    std::cin.clear();
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    return false;
}

// ---------------------------------------------------------------------
// トランザクションID発行ヘルパー
// ---------------------------------------------------------------------
uint32_t DebugCmdIf::getNextTransactionId() {
    uint32_t current_id = transactionIdCounter_;
    
    // 最大値(UINT32_MAX: 4294967295)に達したら0に戻す
    if (transactionIdCounter_ == std::numeric_limits<uint32_t>::max()) {
        transactionIdCounter_ = 0;
    } else {
        transactionIdCounter_++;
    }
    
    return current_id;
}

} // namespace robot_control::app