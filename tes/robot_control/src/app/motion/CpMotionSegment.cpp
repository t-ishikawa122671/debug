#include "app/motion/CpMotionSegment.hpp"
#include "app/motion/PtpMotionSegment.hpp"
#include "app/motion/LinMotionSegment.hpp"
#include "app/kinematics/Kinematics.hpp"
#include "app/kinematics/Converter.hpp"
#include <iostream>
#include <cmath>

namespace robot_control::app::motion {

using namespace kinematics;

CpMotionSegment::CpMotionSegment(const JointVector& start_angles, 
                                 const std::vector<WayPoint>& waypoints, 
                                 const JointVector& max_vels_rad)
    : maxVelsRad(max_vels_rad) 
{
    buildSegments(start_angles, waypoints);
}

void CpMotionSegment::buildSegments(const JointVector& start_angles, const std::vector<WayPoint>& waypoints) {
    JointVector current_angles = start_angles;
    TcpPose current_pose;
    PoseFlags current_flags;
    Kinematics::Instance().ForwardKinematics(current_angles, current_pose, current_flags);

    for (const auto& wp : waypoints) {
        SegmentConfig config;
        config.type = wp.type;
        config.blend_threshold = wp.blend_threshold;

        // 基準となる中継点の状態を記録（不変）
        config.startPoint.Position = current_angles;
        config.startPoint.CurrentPose = current_pose;
        for (int i = 0; i < JOINT_NUM_RC; ++i) {
            config.startPoint.Velocity[i] = 0.0;
            config.startPoint.Acceleration[i] = 0.0;
        }
        config.startPoint.IsValid = true;

        JointVector start_vels_zero = {0};
        double start_vel_lin_zero = 0.0;

        if (wp.type == MotionType::PTP_JOINT) {
            config.segment = std::make_unique<PtpMotionSegment>(
                current_angles, wp.angles, wp.speed_ratio, wp.acc_time, maxVelsRad, start_vels_zero, wp.jerk_time
            );
            config.target_pose = current_pose; // PTP_JOINT時は厳密には使われない
            PoseFlags dummy_flags;
            Kinematics::Instance().ForwardKinematics(wp.angles, config.target_pose, dummy_flags);
            current_angles = wp.angles;
            
        } else if (wp.type == MotionType::PTP_POSE) {
            JointVector goal_angles;
            Kinematics::Instance().InverseKinematics(wp.pose, current_angles, wp.pose_flags, goal_angles);
            config.segment = std::make_unique<PtpMotionSegment>(
                current_angles, goal_angles, wp.speed_ratio, wp.acc_time, maxVelsRad, start_vels_zero, wp.jerk_time
            );
            config.target_pose = wp.pose;
            current_angles = goal_angles;
            
        } else if (wp.type == MotionType::LIN) {
            config.segment = std::make_unique<LinMotionSegment>(
                current_angles, wp.pose, wp.max_vel, wp.acc_time, start_vel_lin_zero, wp.jerk_time
            );
            JointVector goal_angles;
            PoseFlags continuous_flags;
            Kinematics::Instance().InverseKinematics(wp.pose, current_angles, continuous_flags, goal_angles);
            config.target_pose = wp.pose;
            current_angles = goal_angles;
        }

        totalDuration += config.segment->GetTotalDuration();
        segments.push_back(std::move(config));
    }
}

MotionState CpMotionSegment::GetPoint(double t, const MotionState& prev_state, double prev_t) const {
    if (segments.empty()) return prev_state;

    // 過去の状態をコピーして未来の状態のベースにする
    MotionState next_state = prev_state;

#if 0
    // ==========================================================
    // 【時間デバッグ用ログ】時間が逆行・停止した(再計算された)ことを検知
    // ==========================================================
    static double debug_last_t = -1.0;
    if (!next_state.cp_state.initialized)
    {
        debug_last_t = -1.0;
    }
    if (t < debug_last_t) {
        std::cout << "\n[CP Debug] ⚠ TIME ROLLBACK DETECTED: t changed from " 
                  << debug_last_t << " -> " << t << " (prev_t: " << prev_t << ")" << std::endl;
    } else if (t == debug_last_t && t > 0.0) {
        // 同じ時間で呼ばれた場合は上位のリトライ処理等の可能性
    }
    debug_last_t = t;
#endif

    // --- CP専用状態の初期化 (初回のみ) ---
    if (!next_state.cp_state.initialized) {
        next_state.cp_state.initialized = true;
        next_state.cp_state.current_index = 0;
        next_state.cp_state.is_blending.assign(segments.size(), false);
        next_state.cp_state.start_t.assign(segments.size(), 0.0);
        next_state.cp_state.segment_points.resize(segments.size());
        for (size_t i = 0; i < segments.size(); ++i) {
            next_state.cp_state.segment_points[i] = segments[i].startPoint;
        }
    }

    size_t currentIndex = next_state.cp_state.current_index;

    // 既に全区間が終了している場合、最終姿勢を返す
    if (currentIndex >= segments.size()) {
        auto& last = segments.back();
        MotionState last_state = next_state;
        last_state.pt = next_state.cp_state.segment_points.back();
        MotionState final_state = last.segment->GetPoint(last.segment->GetTotalDuration(), last_state, last.segment->GetTotalDuration());
        final_state.status.is_finished = true;
        return final_state;
    }

    auto& current = segments[currentIndex];

    double local_t1 = t - next_state.cp_state.start_t[currentIndex];
    if (local_t1 < 0.0) local_t1 = 0.0;

    double prev_local_t1 = prev_t - next_state.cp_state.start_t[currentIndex];
    if (prev_local_t1 < 0.0) prev_local_t1 = 0.0;

    // --- 第1走者の計算 ---
    // 子セグメントには、そのセグメントの過去の点を持たせたダミーのStateを渡す
    MotionState child1_prev_state = next_state;
    child1_prev_state.pt = next_state.cp_state.segment_points[currentIndex];
    
    MotionState child1_next_state = current.segment->GetPoint(local_t1, child1_prev_state, prev_local_t1);
    
    // 計算結果を自分自身の配列と、全体の出力座標(pt)に保存
    next_state.cp_state.segment_points[currentIndex] = child1_next_state.pt;
    next_state.pt = child1_next_state.pt;
    next_state.status.primary_phase = child1_next_state.status.primary_phase;

    // PTPの場合のFK補完
    if (current.type == MotionType::PTP_JOINT || current.type == MotionType::PTP_POSE) {
        Kinematics::Instance().ForwardKinematics(next_state.pt.Position, next_state.pt.CurrentPose, next_state.pt.CurrentPoseFlags);
    }

    // --- 1. ブレンド開始判定 ---
    if (currentIndex + 1 < segments.size() && !next_state.cp_state.is_blending[currentIndex]) {
        double distance_to_goal = calculateTcpDistance(next_state.pt.CurrentPose, current.target_pose);
        bool decelerating = (next_state.status.primary_phase == MotionPhase::DECELERATING);
        bool start_blend_condition = false;

        // 閾値が 0 (または極小) の場合は減速判定のみで発火させる
        if (current.blend_threshold <= 1e-6) {
            start_blend_condition = decelerating;
        } else {
            // 閾値が設定されている場合は従来の AND 条件
            start_blend_condition = (distance_to_goal <= current.blend_threshold) && decelerating;
        }
#if 0
        // ==========================================================
        // 【デバッグ用ログ追加】処理は変えず、約0.1秒(20周期)ごとに状態を出力
        static int debug_counter1 = 0;
        if (++debug_counter1 >= 20) {
            std::cout << "[CP Debug] Seg: " << currentIndex 
                      << " | abs_t: " << t << " | loc_t1: " << local_t1
                      << " | Dist: " << distance_to_goal 
                      << " (Thresh: " << current.blend_threshold << ")"
                      << " | Decel: " << (decelerating ? "YES" : "NO") 
                      << " | Condition: " << (start_blend_condition ? "MET" : "WAIT") << std::endl;
            debug_counter1 = 0;
        }
        // ==========================================================
#endif
        // 条件を満たしたらバトンパス開始
        if (start_blend_condition) {
            next_state.cp_state.is_blending[currentIndex] = true;
            // 第2走者の開始時刻(start_t)を、現在の絶対時刻(t)に固定する
            next_state.cp_state.start_t[currentIndex + 1] = t;
            std::cout << "\n[CpMotion] >>> Blend Started: Seg " << currentIndex << " -> " << currentIndex + 1 
                      << " (Dist: " << distance_to_goal << " m)" 
                      << "\n           >>> [Time Info] abs_t: " << t << ", Seg" << currentIndex+1 << " start_t locked at: " << next_state.cp_state.start_t[currentIndex + 1] << std::endl;
        }
    }

    // --- 2. ブレンド合成処理 ---
    if (next_state.cp_state.is_blending[currentIndex]) {
        auto& next = segments[currentIndex + 1];

        // 第2走者のローカル時間も、絶対時刻と開始時刻から逆算
        double local_t2 = t - next_state.cp_state.start_t[currentIndex + 1];
        if (local_t2 < 0.0) local_t2 = 0.0; // まだ開始時刻に達していなければ0になる

        double prev_local_t2 = prev_t - next_state.cp_state.start_t[currentIndex + 1];
        if (prev_local_t2 < 0.0) prev_local_t2 = 0.0;

#if 0
        // ブレンド中の時間経過ログ（間引き出力）
        static int debug_counter2 = 0;
        if (++debug_counter2 >= 20) {
            std::cout << "[CP Blending] abs_t: " << t 
                      << " | Seg " << currentIndex << " loc_t1: " << local_t1 
                      << " | Seg " << currentIndex+1 << " loc_t2: " << local_t2 << std::endl;
            debug_counter2 = 0;
        }
#endif

        // 第2走者の絶対位置計算
        MotionState child2_prev_state = next_state;
        child2_prev_state.pt = next_state.cp_state.segment_points[currentIndex + 1];
        
        MotionState child2_next_state = next.segment->GetPoint(local_t2, child2_prev_state, prev_local_t2);

        // 第2走者がPTPの場合、FKでCurrentPoseを計算しておく
        if (next.type == MotionType::PTP_JOINT || next.type == MotionType::PTP_POSE) {
            Kinematics::Instance().ForwardKinematics(child2_next_state.pt.Position, child2_next_state.pt.CurrentPose, child2_next_state.pt.CurrentPoseFlags);
        }
        next_state.cp_state.segment_points[currentIndex + 1] = child2_next_state.pt;

        // 第2走者の始点(0.0)の位置を取得し、変位量を計算
        MotionState dummy_start_prev = next_state;
        dummy_start_prev.pt = next.startPoint;
        MotionState dummy_start_next = next.segment->GetPoint(0.0, dummy_start_prev, 0.0);
        
        TrajectoryPoint pt2_displacement = calculateDisplacement(child2_next_state.pt, dummy_start_next.pt);

        // 空間のルールに従って足し合わせる
        if (current.type == MotionType::LIN && next.type == MotionType::LIN) {
            next_state.pt = blendTcpSpace(next_state.pt, pt2_displacement);
        } else {
            next_state.pt = blendJointSpace(next_state.pt, pt2_displacement);
        }
    }

    // --- 3. メイン区間の終了判定と交代 ---
    if (current.segment->IsFinished(child1_next_state)) {
        int finished_idx = currentIndex;
        if (next_state.cp_state.is_blending[currentIndex]) {
            next_state.cp_state.current_index++; // バトンパス完了。次をメイン区間に昇格
            std::cout << "[CpMotion] <<< Blend Complete. Main shifted: Seg " << finished_idx << " -> " << next_state.cp_state.current_index 
                      << " (loc_t1 was: " << local_t1 << ", abs_t: " << t << ")" << std::endl;
        } else if (currentIndex + 1 == segments.size()) {
            next_state.cp_state.current_index++; // 全ての軌道が完了
            std::cout << "[CpMotion] <<< All Segments Finished. Last Seg: " << finished_idx 
                      << " (loc_t1 was: " << local_t1 << ", abs_t: " << t << ")" << std::endl;
        } else {
            // 閾値が小さすぎる等でブレンド条件を満たさずに停止した場合、強制的に次へ
            next_state.cp_state.current_index++;
            if (currentIndex + 1 < segments.size()) {
                next_state.cp_state.start_t[currentIndex + 1] = t;
            }
            std::cout << "[CpMotion] <<< Blend Forced Complete (No overlap). Main shifted: Seg " << finished_idx << " -> " << next_state.cp_state.current_index 
                      << "\n           <<< [Time Info] Next Seg start_t forced to: " << t << std::endl;
        }
    }

    // ステータス更新
    next_state.status.is_blending = next_state.cp_state.is_blending[currentIndex];
    next_state.status.current_segment_index = next_state.cp_state.current_index;
    if (next_state.status.is_blending && currentIndex + 1 < segments.size()) {
        MotionState tmp_state; // フェーズ取得用
        tmp_state.pt = next_state.cp_state.segment_points[currentIndex + 1];
        double t2 = t - next_state.cp_state.start_t[currentIndex + 1];
        auto s2 = segments[currentIndex + 1].segment->GetPoint(t2 > 0 ? t2 : 0.0, tmp_state, 0.0);
        next_state.status.secondary_phase = s2.status.primary_phase;
    } else {
        next_state.status.secondary_phase = MotionPhase::INIT;
    }

    // ==========================================================
    // 最終的な出力軌道に対する安全チェック（フェールセーフ）
    // ==========================================================
    
    // 1. IK計算エラーの伝播チェック (LINのブレンド時などに発生)
    if (!next_state.pt.IsValid) {
        next_state.status.primary_phase = MotionPhase::ERROR;
        std::cerr << "[CpMotion] Error: Trajectory calculation failed (IK invalid)!" << std::endl;
        return next_state;
    }

    // 2. 関節可動域（ソフトウェアリミット）のチェック
    auto limit_result = Kinematics::Instance().CheckJointLimits(next_state.pt.Position);
    if (!limit_result.IsValid) {
        next_state.status.primary_phase = MotionPhase::ERROR;
        next_state.pt.IsValid = false; // 無効な軌道としてマーク
        
        // どの軸が、どういう値でリミットに引っかかったのかを詳細にログ出力
        std::cerr << "[CpMotion] Error: Joint limit exceeded during motion!\n"
                  << "  -> Joint ID: " << limit_result.ErrorJointId << "\n"
                  << "  -> Current : " << limit_result.CurrentValDeg << " [deg]\n"
                  << "  -> Limit   : [" << limit_result.MinLimitDeg << " to " 
                  << limit_result.MaxLimitDeg << "] [deg]" << std::endl;
        return next_state;
    }

    next_state.status.is_finished = (next_state.cp_state.current_index >= segments.size());

    return next_state;
}

double CpMotionSegment::GetTotalDuration() const {
    // 厳密な時間はブレンドのオーバーラップ量によるため、最大時間（直列実行時の合計）を返す
    return totalDuration;
}

// ==========================================
// ヘルパー関数の実装
// ==========================================
double CpMotionSegment::calculateJointDistance(const JointVector& cur, const JointVector& tgt) const {
    // 関節空間は最大のズレ（チェビシェフ距離）を採用
    double max_dist = 0.0;
    for(int i = 0; i < JOINT_NUM_RC; ++i) {
        max_dist = std::max(max_dist, std::abs(tgt[i] - cur[i]));
    }
    return max_dist;
}

double CpMotionSegment::calculateTcpDistance(const TcpPose& cur, const TcpPose& tgt) const {
    // 直線補間はユークリッド距離
    double dx = tgt[0] - cur[0];
    double dy = tgt[1] - cur[1];
    double dz = tgt[2] - cur[2];
    return std::sqrt(dx*dx + dy*dy + dz*dz);
}

TrajectoryPoint CpMotionSegment::calculateDisplacement(const TrajectoryPoint& cur, const TrajectoryPoint& start) const {
    TrajectoryPoint disp;
    for(int i = 0; i < JOINT_NUM_RC; ++i) {
        disp.Position[i] = cur.Position[i] - start.Position[i];
        disp.Velocity[i] = cur.Velocity[i];         // 変位の微分は速度そのまま
        disp.Acceleration[i] = cur.Acceleration[i]; 
    }
    for(int i = 0; i < 3; ++i) {
        disp.CurrentPose[i] = cur.CurrentPose[i] - start.CurrentPose[i];
    }
    
    // 姿勢変位: current - start (回転の差分)
    auto& conv = Converter::Instance();
    Vector3 r_cur = {cur.CurrentPose[3], cur.CurrentPose[4], cur.CurrentPose[5]};
    Vector3 r_start = {start.CurrentPose[3], start.CurrentPose[4], start.CurrentPose[5]};
    Vector3 r_disp = conv.SubAxisAngle(r_start, r_cur);
    
    disp.CurrentPose[3] = r_disp[0];
    disp.CurrentPose[4] = r_disp[1];
    disp.CurrentPose[5] = r_disp[2];
    
    disp.TcpVel = cur.TcpVel;
    return disp;
}

TrajectoryPoint CpMotionSegment::blendJointSpace(const TrajectoryPoint& pt1, const TrajectoryPoint& pt2_disp) const {
    TrajectoryPoint res = pt1;
    for(int i = 0; i < JOINT_NUM_RC; ++i) {
        res.Position[i] += pt2_disp.Position[i];
        res.Velocity[i] += pt2_disp.Velocity[i];
        res.Acceleration[i] += pt2_disp.Acceleration[i];
    }
    // TCP姿勢を整合させるためFKを解く
    Kinematics::Instance().ForwardKinematics(res.Position, res.CurrentPose, res.CurrentPoseFlags);
    return res;
}

TrajectoryPoint CpMotionSegment::blendTcpSpace(const TrajectoryPoint& pt1, const TrajectoryPoint& pt2_disp) const {
    TrajectoryPoint res = pt1;
    // TCP並進成分の加算
    for(int i = 0; i < 3; ++i) {
        res.CurrentPose[i] += pt2_disp.CurrentPose[i];
        res.TcpVel[i] += pt2_disp.TcpVel[i];
    }
    
    // TCP回転成分の加算
    auto& conv = Converter::Instance();
    Vector3 r1 = {pt1.CurrentPose[3], pt1.CurrentPose[4], pt1.CurrentPose[5]};
    Vector3 r2_disp = {pt2_disp.CurrentPose[3], pt2_disp.CurrentPose[4], pt2_disp.CurrentPose[5]};
    Vector3 r_res = conv.AddAxisAngle(r1, r2_disp);
    
    res.CurrentPose[3] = r_res[0];
    res.CurrentPose[4] = r_res[1];
    res.CurrentPose[5] = r_res[2];

    // TCPが確定したので、IKを1回だけ解いて関節角度を得る
    JointVector sol;
    PoseFlags continuous_flags;
    if (Kinematics::Instance().InverseKinematics(res.CurrentPose, pt1.Position, continuous_flags, sol)) {
        res.Position = sol;
        res.IsValid = true;
    } else {
        res.IsValid = false;
    }
    
    // 関節速度・加速度も合成
    for(int i = 0; i < JOINT_NUM_RC; ++i) {
        res.Velocity[i] += pt2_disp.Velocity[i];
        res.Acceleration[i] += pt2_disp.Acceleration[i];
    }
    return res;
}

} // namespace robot_control::app::motion