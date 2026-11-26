#ifndef HWA_PG_POSEGRAPH_H
#define HWA_PG_POSEGRAPH_H

#include "hwa_pg_types.h"
#include "hwa_pg_database.h"
#include <Eigen/Dense>
#include <cstdint>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <tuple>
#include <vector>

namespace hwa_pg {

// Pose graph with loop closure detection and fast relocalization support.
//
// Follows the VINS-Mono architecture:
//   - BRIEF descriptors (VINS BriefExtractor: FAST + DVision::BRIEF),
//   - DBoW2 query-then-add loop detection,
//   - descriptor matching + PnP RANSAC verification (VINS KeyFrame::findConnection),
//   - pose graph optimization,
// all executed in a dedicated worker thread so the FGO main thread is never
// blocked. The relocalization result is published under a mutex and can be
// polled by the sliding window.
class PGPoseGraph {
public:
    explicit PGPoseGraph(const PGConfig& cfg = PGConfig());
    ~PGPoseGraph();
    PGPoseGraph(const PGPoseGraph&) = delete;
    PGPoseGraph& operator=(const PGPoseGraph&) = delete;

    void setCamera(const Eigen::Matrix3d& R_cb, const Eigen::Vector3d& t_cb,
        Eigen::Vector4d cam_instrinsics, Eigen::Vector4d cam_distortion_coeffs, std::string cam_distortion_model);
    void setVocabularyPath(const std::string& p) { cfg_.vocabulary_path = p; }
    void setBriefPattern(const std::string& p) { cfg_.brief_pattern = p; }
    // Loop-closure detection / pose-graph re-optimization switch.  The worker
    // thread is created unconditionally; with loop closure disabled the
    // vocabulary is never loaded and detectLoop() is never called, so the pose
    // graph keeps collecting keyframes (and exporting the .pg trajectory) while
    // performing no loop detection and no 4DoF optimization.
    void setLoopClosureEnabled(bool on) { cfg_.loop_closure = on; }
    // BRIEF/PnP inlier count required before a loop edge is accepted.
    void setMinLoopNum(int n);
    // VINS-Mono FAST_RELOCALIZATION switch. When false, the graph still runs
    // loop detection and 4DoF optimization, but no relocalization payload is
    // published to the sliding window.
    void setFastRelocalization(bool on) { cfg_.fast_relocalization = on; }
    // VINS-style keyframe thinning: skip the first `skip_first` keyframes, then
    // only accept a keyframe when translation >= min_disp (m) or yaw change
    // >= min_yaw_deg (deg) from the last accepted pose-graph keyframe.
    void setKeyframeThinning(int skip_first, double min_disp, double min_yaw_deg);
    // Cap the pending raw-keyframe queue (drop oldest when full).
    void setMaxRawQueue(size_t n) { cfg_.max_raw_queue = n; }
    // Bound the retained pose-graph keyframes (and DBoW entries). Oldest
    // keyframes are pruned once the window is full so db.query() and
    // optimizeGraph() stay bounded in cost.
    void setMaxPoseGraphSize(size_t n) { cfg_.max_pg_keyframes = n; }

    void undistortPoints(
        const std::vector<cv::KeyPoint>& pts_in,
        const cv::Vec4d& intrinsics,
        const std::string& distortion_model,
        const cv::Vec4d& distortion_coeffs,
        std::vector<cv::KeyPoint>& pts_out,
        const cv::Matx33d& rectification_matrix = cv::Matx33d::eye(),
        const cv::Vec4d& new_intrinsics = cv::Vec4d(1, 1, 0, 0));
    // Push a raw keyframe; loop detection / BRIEF / optimization run in the
    // background worker thread. The returned ticket can be passed to
    // waitForKeyFrameProcessed() to close the enqueue/detect race.
    std::uint64_t addKeyFrame(const RawKeyFrame& raw);

    // Atomically consume the latest completed relocalization event. A result is
    // delivered exactly once, including the corrected old keyframe pose
    // (`prev_relo_*` in VINS-Mono) and a monotonically increasing sequence.
    bool takeReloResult(double& time,
                        Eigen::Vector3d& raw_old_pos,
                        Eigen::Matrix3d& raw_old_rot,
                        Eigen::Vector3d& corrected_old_pos,
                        Eigen::Matrix3d& corrected_old_rot,
                        std::vector<std::pair<double, Eigen::Vector2d>>& obs,
                        std::uint64_t& sequence);

    // Wait until the worker has completed (including any loop optimization)
    // the raw keyframe carrying `ticket`.
    bool waitForKeyFrameProcessed(std::uint64_t ticket, int timeout_ms);

    // Two-phase relocalization handshake: the worker announces a detected loop
    // before running the 4DoF optimization and publishes the corrected old
    // keyframe afterwards. New code should wait on the keyframe ticket above;
    // these accessors remain for diagnostics and compatibility.
    bool isReloPending() const;
    // Wait up to timeout_ms (<=0: forever) until the pending anchor is
    // published. Returns true when a relocalization result is available.
    bool waitForReloReady(int timeout_ms) const;

    // VIO(raw) -> PG(corrected) 4DoF drift (world-z yaw rotation + translation),
    // recomputed after every 4DoF optimizeGraph from the newest keyframe
    // (corrected pos/rot vs its raw vio pos/rot). Newly inserted keyframes are
    // initialized in the corrected map frame with this drift. Returns false
    // (identity) before the first loop optimization.
    bool getDrift(double& yaw_deg, Eigen::Vector3d& t) const;

    // The same drift expressed directly in ECEF, for consumers that hold ECEF
    // poses (the published / visualised VIO odometry):
    //     p' = dR * p + dt ,   R' = dR * R
    // VINS-Mono applies exactly this drift to its published pose
    // (drift_correct_r / drift_correct_t in visualization.cpp); the estimator
    // state and the .ins trajectory stay in the raw VIO frame.
    bool getDriftTransform(Eigen::Matrix3d& dR_ecef, Eigen::Vector3d& dt_ecef) const;

    // VINS PoseGraph::updateKeyFrameLoop(): the estimator sends back the
    // optimized relative pose between the relocalized frame and the old loop
    // keyframe. It is NOT the estimator's drift_correct_r/t. The pose graph
    // updates the loop edge and recomputes its own raw -> corrected drift.
    bool updateRelocalizationConstraint(double loop_time,
                                        const Eigen::Vector3d& relative_t,
                                        const Eigen::Quaterniond& relative_q,
                                        double relative_yaw);

    size_t size() const;

    // Thread-safe snapshot of the current pose-graph state for visualization:
    //   positions  - current optimized keyframe positions (kf->pos, order ==
    //                kfs_ order; these are updated by optimizeGraph),
    //   loop_pairs - loop-closure pairs as keyframe ids (indices into the
    //                returned position list).
    // The GLFW renderer redraws the whole pose-graph path and all loop lines
    // from this snapshot every frame, so poses corrected by the 4DoF
    // optimization automatically move the already-drawn trajectory.
    bool getPoseGraphSnapshot(std::vector<Eigen::Vector3d>& positions,
                              std::vector<std::pair<int, int>>& loop_pairs) const;

    // Thread-safe export of the keyframe pose pairs (optimized vs raw VIO).
    // External consumers such as the lidar global map use this to follow the
    // 4DoF correction that optimizeGraph applies on every loop closure.
    bool getKeyframePoses(std::vector<PGKeyframePose>& out) const;

    // 4DoF correction of the pose-graph keyframe closest to `time`:
    //     dR = rot * vio_rot^T ,  dt = pos - dR * vio_pos        (ECEF)
    // i.e.  R_corrected = dR * R_raw ,  t_corrected = dR * t_raw + dt
    // which is the same model the lidar global map applies.  A consumer that
    // stores raw poses uses this to place a *new* entry directly in the
    // corrected frame instead of re-matching its whole map every time the pose
    // graph inserts a keyframe.  Returns false when no keyframe lies within
    // `time_tol`, i.e. the epoch has no correction of its own yet.
    bool getPoseCorrectionAt(double time, Eigen::Matrix3d& dR, Eigen::Vector3d& dt,
                             double time_tol = 0.25) const;

    // Monotonic counter bumped when the optimized keyframe poses actually
    // change, i.e. when optimizeGraph() re-solves after a loop closure.  It is
    // deliberately NOT bumped on keyframe insertion: a newly stored map entry
    // picks up the correction of its own epoch through getPoseCorrectionAt(),
    // so consumers only have to re-match their map when the correction of the
    // epochs they already stored can have changed.
    size_t poseVersion() const { std::lock_guard<std::mutex> lk(m_queue_); return pose_version_; }

    // Program-end final dump: stops/drains the background worker (idempotent)
    // and returns the FINAL optimized pose-graph trajectory as (keyframe time,
    // optimized ECEF position) pairs, in keyframe order.
    bool getPoseGraphFinalTrajectory(std::vector<std::pair<double, Eigen::Vector3d>>& out);

    // Same drain-then-dump, but each keyframe keeps its ATTITUDE: the .pg file
    // needs it because the evaluation shifts the body trajectory to the prism
    // by rotating trans_B2Prism with the attitude of that very epoch.
    //   rot / pos          : optimized (map-frame) pose   -> the one to export
    //   vio_rot / vio_pos  : raw VIO snapshot             -> kept for reference
    bool getPoseGraphFinalPoses(std::vector<PGKeyframePose>& out);

    // The fixed session-local ENU frame the 4DoF yaw is expressed in:
    // C_ecef_local maps ECEF -> local (z = local up), p0 = its ECEF origin.
    // Needed to turn a keyframe's ECEF body attitude into the same
    // [pitch, roll, yaw] the INS writes into the .ins file.
    bool getLocalFrame(Eigen::Matrix3d& C_ecef_local, Eigen::Vector3d& p0_ecef) const;

private:
    PGConfig cfg_;
    PGDatabase db_;
    std::vector<std::shared_ptr<PGKeyFrame>> kfs_;
    std::vector<std::tuple<int, int, Eigen::Matrix4d>> loop_edges_;   // (i, j, T_i_j)

    // worker thread
    std::thread worker_;
    mutable std::mutex m_queue_;
    std::condition_variable cv_;
    std::queue<std::pair<std::uint64_t, RawKeyFrame>> raw_queue_;
    bool stop_ = false;
    bool worker_stopped_ = false;
    bool vocab_attempted_ = false;
    std::uint64_t next_raw_ticket_ = 0;
    std::uint64_t processed_raw_ticket_ = 0;
    size_t pose_version_ = 0;      ///< bumped when optimizeGraph() moves the poses
    int skip_first_done_ = 0;
    bool last_pg_pose_valid_ = false;
    Eigen::Vector3d last_pg_pos_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d last_pg_rot_ = Eigen::Matrix3d::Identity();

    // relocalization result (published by the worker)
    mutable std::mutex m_relo_;
    mutable std::condition_variable relo_cv_;
    bool relo_pending_ = false;         // loop found, anchor not published yet
    double relo_time_ = 0.0;
    Eigen::Vector3d relo_old_pos_ = Eigen::Vector3d::Zero();   // old kf pose (ECEF)
    Eigen::Matrix3d relo_old_rot_ = Eigen::Matrix3d::Identity();
    std::vector<std::pair<double, Eigen::Vector2d>> relo_obs_; // (feature id, old kf normalized obs)
    bool relo_found_ = false;
    std::uint64_t relo_sequence_ = 0;

    // raw -> corrected drift (worker-maintained under m_queue_)
    bool drift_valid_ = false;
    double drift_yaw_deg_ = 0.0;
    Eigen::Vector3d drift_t_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d drift_dR_ecef_ = Eigen::Matrix3d::Identity();
    Eigen::Vector3d drift_dt_ecef_ = Eigen::Vector3d::Zero();

    // the corrected (post-optimizeGraph) old-frame anchor, so the FGO side can
    // reproduce VINS `prev_relo_r/t`; guarded by m_relo_ like the raw anchor.
    Eigen::Vector3d relo_ref_pos_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d relo_ref_rot_ = Eigen::Matrix3d::Identity();

    // Fixed session-local ENU frame (z = local up at the first accepted
    // keyframe). The 4DoF yaw and the raw->corrected drift are expressed in
    // this frame so "yaw" is a rotation about local up, not about the ECEF
    // z-axis (which is what VINS-Mono assumes and what makes 4DoF valid).
    bool local_frame_init_ = false;
    Eigen::Vector3d local_p0_ecef_ = Eigen::Vector3d::Zero();
    Eigen::Matrix3d local_C_e_ = Eigen::Matrix3d::Identity();   // ECEF -> local

    void workerLoop();
    // Stop the worker thread (drains the pending queue). Idempotent.
    void stopWorker();
    // Apply the current raw->corrected drift to a raw VIO pose (worker only).
    void applyPoseDrift(Eigen::Matrix3d& R, Eigen::Vector3d& p) const;

    // VINS KeyFrame construction: FAST corners + BRIEF, window BRIEF at tracked
    // features, normalized coordinates.
    std::shared_ptr<PGKeyFrame> buildKeyFrame(const RawKeyFrame& raw);

    // VINS PoseGraph::detectLoop: query then add, filter candidates.
    int detectLoop(const std::shared_ptr<PGKeyFrame>& kf);

    // VINS KeyFrame::findConnection: window-BRIEF matching + PnP RANSAC.
    bool findConnection(const std::shared_ptr<PGKeyFrame>& cur,
                        const std::shared_ptr<PGKeyFrame>& old_kf);

    // Publish the final relocalization result with the old-frame pose that was
    // just corrected by optimizeGraph (worker thread only).
    void publishReloResult(const std::shared_ptr<PGKeyFrame>& old_kf);

    // 6DOF SE3 pose graph optimization (first node fixed).
    void optimizeGraph();

    // Drop the oldest keyframes (and their DBoW entries) once the pose-graph
    // window exceeds max_pg_keyframes. Keeps keyframe ids dense and aligned
    // with the kfs_ vector. Worker thread only.
    void pruneKeyframes();
};

} // namespace hwa_pg

#endif
