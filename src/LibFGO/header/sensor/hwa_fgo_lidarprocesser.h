#ifndef hwa_fgo_lidar_processer_h
#define hwa_fgo_lidar_processer_h

#include "hwa_set_base.h"
#include "hwa_set_proc.h"
#include "hwa_base_Time.h"
#include "hwa_base_TimeCost.h"
#include "hwa_base_posetrans.h"
#include "hwa_base_filter.h"
#include "hwa_base_allpar.h"
#include "hwa_base_iof.h"
#include "hwa_base_eigendef.h"
#include "hwa_lidar_base.h"
#include "hwa_lidar_data.h"
#include "hwa_lidar_coder.h"
#include "hwa_lidar_feature.h"
#include "hwa_lidar_globalmap.h"
#include "hwa_fgo_baseprocesser.h"
#include "hwa_fgo_factor_lidar_feature.h"
#include "hwa_fgo_lidar_debug.h"
#include "hwa_fgo_factor_initial_pose.h"

#include <ceres/cost_function.h>

#include <deque>
#include <cstdint>
#include <fstream>
#include <functional>
#include <set>
#include <unordered_set>
#include <vector>

using namespace hwa_lidar;

namespace hwa_fgo
{
    struct LidarFeatureSourceSupport
    {
        int keyframe_id = -1;
        std::vector<Eigen::Vector3d> support_points;
    };

    /// A merged plane patch in the Submap / solver frame.
    struct LidarPlaneFeature
    {
        int id = -1;
        size_t map_version = 0;
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d sqrt_information = Eigen::Matrix3d::Identity();
        int support_count = 0;
        double extent = 0.0;
        double fit_rms = 0.0;
        std::vector<Eigen::Vector3d> support_points;
        std::vector<LidarFeatureSourceSupport> source_support;
        std::vector<int> source_keyframe_ids;
    };

    /// A merged line segment in the Submap / solver frame.
    struct LidarLineFeature
    {
        int id = -1;
        size_t map_version = 0;
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        Eigen::Vector3d direction = Eigen::Vector3d::UnitX();
        Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
        Eigen::Matrix<double, 6, 6> sqrt_information =
            Eigen::Matrix<double, 6, 6>::Identity();
        int support_count = 0;
        double length = 0.0;
        double fit_rms = 0.0;
        std::vector<Eigen::Vector3d> support_points;
        std::vector<LidarFeatureSourceSupport> source_support;
        std::vector<int> source_keyframe_ids;
    };

    /**
     * @brief FGO lidar measurement processor.
     *
     * Pipeline of one lidar epoch:
     *
     *   sweep file
     *     -> feature extraction        (Velodyne ring-LOAM / Livox k-NN)
     *     -> motion compensation       (IMU pre-integration of the window)
     *     -> patch / segment extraction
     *     -> structure association     (current feature <-> Submap feature)
     *     -> structure factors         (one factor per matched Submap feature)
     *
     * Like the UWB processor the lidar does **not** insert its own states.  A
     * completed sweep is deskewed onto an unmatched sliding-window node whose
     * time lies inside the sweep's real point-time interval.
     *
     * The Submap is built from pose-graph-corrected keyframes in the existing
     * local ENU solver frame.  Surface and edge feature points are first merged
     * into patches / segments (the MSF planar-patch idea), then matched to the
     * current sweep.  A matched reference structure contributes one factor,
     * rather than one residual per source point.
     */
    class lidarprocesser : public baseprocesser, public lidar_base
    {
    public:
        explicit lidarprocesser(const baseprocesser& B, base_data* data = nullptr);
        explicit lidarprocesser(std::shared_ptr<set_base> gset, std::string site,
                                base_log spdlog = nullptr, base_data* data = nullptr,
                                base_time _beg = FIRST_TIME, base_time _end = LAST_TIME);
        ~lidarprocesser();

        /// @return LIDAR_MEAS when at least one residual was produced.
        int  ProcessOneEpoch() override;

        bool _init() override;
        bool _time_valid(base_time inst) override;
        bool load_data() override;

        void _addResidualBlocks(ceres::Problem& problem) override;
        void _addMarginInfo() override;
        void slide_window() override;
        void _fgo_vector_to_double() override;
        void _fgo_double_to_vector() override;

        int  surfObservationCount() const { return static_cast<int>(_plane_obs.size()); }
        int  edgeObservationCount() const { return static_cast<int>(_line_obs.size()); }
        bool estimateExtrinsic() const { return _estimate_extrinsic; }
        Eigen::Vector3d estimatedExtrinsicTranslation() const
        {
            return Eigen::Vector3d(
                _para_ex[0], _para_ex[1], _para_ex[2]);
        }
        Eigen::Matrix3d estimatedExtrinsicRotation() const
        {
            return Eigen::Quaterniond(
                _para_ex[6], _para_ex[3],
                _para_ex[4], _para_ex[5])
                .normalized().toRotationMatrix();
        }
        double solverTimeLimit() const { return _solver_time_limit; }
        size_t mapVersion() const { return _map_version; }

        /// Capture/evaluate the LiDAR diagnostic chain around one Ceres solve.
        int beginOptimizationDiagnostics();
        void endOptimizationDiagnostics(
            const ceres::Solver::Summary& summary, bool converged);
        void recordOptimizationSummary(
            const ceres::Solver::Summary& summary, bool converged);
        int diagnosticLevel() const { return _diag_level; }

        // ---- global mapping --------------------------------------------
        /**
         * @brief Refresh the global-map poses from the pose graph.
         * Called by the FGO layer whenever the pose graph published a new
         * optimization result; the map re-merges its stored local clouds with
         * the corrected poses, so the already accumulated geometry moves.
         */
        /// @return number of map keyframes whose pose actually changed (0 when
        /// the pose graph did not move anything).  Used by the FGO loop to
        /// decide whether the GLFW preview has to be re-emitted.
        size_t updateMapCorrections(const std::vector<map_kf_pose>& pg_kfs);

        /**
         * @brief Hand over the pose of window node 0 before the window slides.
         *
         * fgo_workers::slide_window() calls the INS worker first, which is the
         * one that actually shifts the window arrays; by the time this worker
         * is asked to slide, the leaving pose is gone.  The FGO layer therefore
         * passes it down explicitly.
         *
         * The velocity is only used by the heading diagnostic: after the slide
         * the window arrays already hold the NEXT node, so _fgo_info->_Vs[0]
         * would no longer belong to the pose that is being placed.
         */
        void setLeavingKeyframePose(const SO3& R_e_b, const Triple& t_e_b,
                                    const Triple& v_e_b = Triple::Zero())
        {
            _leave_R = R_e_b;
            _leave_t = t_e_b;
            _leave_V = v_e_b;
            _leave_valid = true;
        }

        /**
         * @brief Install the query that returns the 4DoF correction of an epoch.
         *
         * The FGO layer owns the pose graph and hands the query down, so a map
         * keyframe is stored directly in the corrected frame.  Without it the
         * whole map would have to be re-matched every time the pose graph
         * inserts a keyframe, just to keep the entries stored in between (which
         * are already in the corrected frame) consistent.
         */
        void setPoseCorrectionProvider(std::function<bool(double, SO3&, Triple&)> fn)
        {
            _pose_correction = std::move(fn);
        }

        /// Merge, colour and write the global cloud to 'path'.
        bool saveGlobalMap(const std::string& path) const;

        /**
         * @brief Take the cloud queued for the incremental GLFW preview.
         *
         * Every '_map_display_period'-th map keyframe its ECEF cloud is copied
         * aside here; the FGO loop hands it to the viewer.  Returns false when
         * nothing is pending.
         */
        bool takeMapDisplayCloud(std::vector<Triple>& out);

        /**
         * @brief Ask for a full re-emission of the preview cloud.
         *
         * The incremental preview appends one cloud per displayed keyframe, so
         * the points it already holds never move when a pose-graph correction
         * rewrites the keyframe poses.  After such a correction the FGO loop
         * calls this; the next takeMapDisplayCloud() then returns the WHOLE
         * decimated set with 'replace = true', i.e. the viewer must clear its
         * cloud before appending it.
         */
        void requestMapDisplayRefresh() { _map_display_refresh = true; }

        /// Same as the 1-argument overload, but reports whether the payload has
        /// to REPLACE the viewer's cloud instead of being appended to it.
        bool takeMapDisplayCloud(std::vector<Triple>& out, bool& replace);

        size_t mapKeyframeCount() const { return _global_map.keyframeCount(); }
        size_t mapPointCount() const { return _global_map.storedPointCount(); }
        bool   mapCorrected() const { return _global_map.corrected(); }
        const std::string& globalMapOutputPath() const { return _global_map_output; }

    private:
        /// One matched plane patch belonging to one sliding-window node.
        struct LidarPlaneObs
        {
            int node = -1;
            int factor_id = -1;
            int current_feature_id = -1;
            int reference_feature_id = -1;
            int merged_current_count = 1;
            double node_time = 0.0;
            size_t map_version = 0;
            SO3 raw_R_e_b = SO3::Identity();
            Triple raw_t_e_b = Triple::Zero();
            Eigen::Vector3d centroid_l = Eigen::Vector3d::Zero();
            Eigen::Vector3d normal_l = Eigen::Vector3d::UnitZ();
            Eigen::Vector3d reference_centroid =
                Eigen::Vector3d::Zero();
            Eigen::Vector3d reference_normal =
                Eigen::Vector3d::UnitZ();
            Eigen::Matrix3d sqrt_information = Eigen::Matrix3d::Identity();
            Eigen::Matrix<double, 4, 4> relative_sqrt_information =
                Eigen::Matrix<double, 4, 4>::Identity();
            int reference_source_node = -1;
            Eigen::Vector3d reference_centroid_source =
                Eigen::Vector3d::Zero();
            Eigen::Vector3d reference_normal_source =
                Eigen::Vector3d::UnitZ();
            std::vector<int> reference_source_nodes;
        };

        /// One matched line segment belonging to one sliding-window node.
        struct LidarLineObs
        {
            int node = -1;
            int factor_id = -1;
            int current_feature_id = -1;
            int reference_feature_id = -1;
            int merged_current_count = 1;
            double node_time = 0.0;
            size_t map_version = 0;
            SO3 raw_R_e_b = SO3::Identity();
            Triple raw_t_e_b = Triple::Zero();
            double current_length = 0.0;
            double reference_length = 0.0;
            double association_perpendicular = 0.0;
            double overlap_ratio = 0.0;
            double direction_angle_deg = 0.0;
            Eigen::Vector3d centroid_l = Eigen::Vector3d::Zero();
            Eigen::Vector3d direction_l = Eigen::Vector3d::UnitX();
            Eigen::Vector3d reference_centroid =
                Eigen::Vector3d::Zero();
            Eigen::Vector3d reference_direction =
                Eigen::Vector3d::UnitX();
            Eigen::Matrix<double, 6, 6> sqrt_information =
                Eigen::Matrix<double, 6, 6>::Identity();
            int reference_source_node = -1;
            Eigen::Vector3d reference_centroid_source =
                Eigen::Vector3d::Zero();
            Eigen::Vector3d reference_direction_source =
                Eigen::Vector3d::UnitX();
            std::vector<int> reference_source_nodes;
        };

        ceres::CostFunction* _createPlaneFactor(
            const LidarPlaneObs& obs, bool relative_source) const;
        ceres::CostFunction* _createLineFactor(
            const LidarLineObs& obs, bool relative_source) const;

    /// One sweep as it came from the sensor: raw points, per-point time and
    /// ring.  It is kept per map keyframe so the complete sweep can be
    /// re-deskewed before features are extracted when the window refines the
    /// trajectory (see _redeskewMapKeyframe).
        struct pending_sweep
        {
            CloudPtr cloud;
            double t_beg = 0.0;
            double t_lo = 0.0;                          ///< absolute point-time envelope
            double t_hi = 0.0;
            std::vector<double> t_sec;                  ///< dataset time column
            std::vector<int> rings;                     ///< dataset ring column
            LIDAR_POINT_TIME_KIND kind = LPT_UNKNOWN;
        };

        /// Keyframe contributed to the local feature map.
        struct MapKeyFrame
        {
            int node = -1;                  ///< window index, -1 once slid out
            double time = 0.0;
            SO3 R_e_b = SO3::Identity();    ///< frozen pose (used when node < 0)
            Triple t_e_b = Triple::Zero();
            std::vector<Triple> surf;       ///< body-frame plane points
            std::vector<Triple> edge;       ///< body-frame edge points
            CloudPtr cloud;                 ///< full sweep, lidar frame at t_ref
            /// Edge + plane feature points of the same sweeps, already in the
            /// lidar frame at t_ref (same frame as 'cloud', so the same pose
            /// transform applies).  Filled only while
            /// <lidar><global_map_points>features</global_map_points> asks for
            /// the sparse LIO-SAM-style map, in which case THIS cloud - not the
            /// full sweep - is handed to lidar_global_map.  The association map
            /// (dense) keeps using 'cloud', so the estimator is unaffected.
            CloudPtr feats;
            /// Reference (body) pose that 'cloud' was compensated against.
            ///
            /// lidar_deskew() expresses its result in the lidar frame of the
            /// reference epoch *as that pose was estimated at compensation
            /// time*.  The sliding window keeps refining the pose afterwards,
            /// so the frame has to be re-anchored before the cloud is handed
            /// to the map - otherwise every keyframe is displaced by the
            /// change of its own reference pose, which turns into duplicated /
            /// rotated copies of the scene.
            SO3    R_ref_used = SO3::Identity();
            Triple t_ref_used = Triple::Zero();
            bool   has_ref_used = false;
            /// Raw sweeps of this keyframe.  While they are still covered by
            /// the pose window the motion compensation is redone from them, so
            /// the stored geometry follows the refined trajectory instead of
            /// staying frozen at the pose that was valid when the batch
            /// arrived.  Empty after a fold that hit the retention cap.
            std::vector<pending_sweep> raws;
            bool   raws_lost = false;       ///< cap hit: do not re-deskew this one

        };

        // ---- pipeline --------------------------------------------------
        bool _readSweep(CloudPtr& cloud,
                        std::vector<double>* t_sec = nullptr,
                        LIDAR_POINT_TIME_KIND* t_kind = nullptr,
                        std::vector<int>* rings = nullptr);

        bool _interpolateBodyPose(double t, SO3& R_e_b, Triple& t_e_b);
        /// Deskew the complete sweep, then extract edge/surface features from
        /// the compensated range image.  This is the imageProjection ->
        /// featureExtraction order used by LIO-SAM.
        bool _prepareSweep(const pending_sweep& sweep,
                           double t_ref,
                           const lidar_pose_lookup& lookup,
                           lidar_feature_set& features,
                           double& max_deskew_move,
                           double& chain_error,
                           double& deskew_ms,
                           double& extract_ms);
        bool _poseOfMapKeyframe(const MapKeyFrame& kf, SO3& R_e_b, Triple& t_e_b) const;
        bool _poseOfSubmapKeyframe(const MapKeyFrame& kf,
                                   SO3& R_s_b, Triple& t_s_b) const;

        /// Re-express a compensated cloud from the reference pose it was
        /// compensated against (A, a) onto the reference pose that is valid
        /// now (B, b).  Rigid in the lidar frame, so no re-integration of the
        /// sweep is needed:
        ///   p_w  = A (R_bl p + t_bl) + a
        ///   p'   = R_bl^T [ B^T (p_w - b) - t_bl ]
        CloudPtr _reanchorCloud(const CloudPtr& in,
                                const SO3& A, const Triple& a,
                                const SO3& B, const Triple& b) const
        {
            if (!in)
                return in;

            CloudPtr out(new CloudType());
            out->reserve(in->size());
            const SO3 R_bl_T = _R_bl.transpose();

            for (const PointType& p : in->points)
            {
                const Triple p_b = _R_bl * Triple(p.x, p.y, p.z) + _t_bl;
                const Triple p_w = A * p_b + a;
                const Triple q   = R_bl_T * (B.transpose() * (p_w - b) - _t_bl);

                PointType o = p;
                o.x = static_cast<float>(q.x());
                o.y = static_cast<float>(q.y());
                o.z = static_cast<float>(q.z());
                out->push_back(o);
            }

            out->width = static_cast<uint32_t>(out->size());
            out->height = 1;
            return out;
        }

        /// Voxel key of a world point (placement self-check below).
        static uint64_t _voxelKey(const Eigen::Vector3d& p, double leaf)
        {
            const double inv = 1.0 / leaf;
            const int64_t i = static_cast<int64_t>(std::floor(p.x() * inv));
            const int64_t j = static_cast<int64_t>(std::floor(p.y() * inv));
            const int64_t k = static_cast<int64_t>(std::floor(p.z() * inv));
            return (static_cast<uint64_t>(i & 0x1FFFFF) << 42) |
                   (static_cast<uint64_t>(j & 0x1FFFFF) << 21) |
                   static_cast<uint64_t>(k & 0x1FFFFF);
        }

        /// World-frame voxels of every map point inserted so far, used to check
        /// whether consecutive keyframes land on top of each other.
        std::unordered_set<uint64_t> _placed_voxels;

        /// Same, but holding only the keyframe inserted immediately before:
        /// comparing against it isolates the frame-to-frame rotation error from
        /// the accumulated drift of the whole map.
        std::unordered_set<uint64_t> _prev_voxels;
        /// Rebuild the plane/line reference features of the association
        /// Submap.  Positions use the pose-graph-corrected keyframe poses and
        /// all features in one build share _map_version.
        void _buildLocalMap(const Triple& p_cur, double t_cur);
        std::vector<LidarPlaneFeature> _extractPlaneFeatures(
            const std::vector<Triple>& seeds,
            const std::vector<int>& source_nodes,
            size_t map_version);
        std::vector<LidarLineFeature> _extractLineFeatures(
            const std::vector<Triple>& seeds,
            const std::vector<int>& source_nodes,
            size_t map_version);
        void _diagnoseLidarFactors(const char* stage);
        void _logFeatureGeometry(const char* kind,
                                 const LidarPlaneFeature& feature,
                                 double node_time) const;
        void _logFeatureGeometry(const char* kind,
                                 const LidarLineFeature& feature,
                                 double node_time) const;

        /// True when the keyframe still owns a live sliding-window pose.
        bool _isLiveMapKeyframe(const MapKeyFrame& kf) const
        {
            return kf.node >= 0 && kf.node < _fgo_info->rover_count;
        }
        int _associate(const std::vector<LidarPlaneFeature>& current_planes,
                       const std::vector<LidarLineFeature>& current_lines,
                       int node, const SO3& R_s_b, const Triple& t_s_b);
        void _pushMapKeyframe(int node, double time,
                              const std::vector<Triple>& surf_b,
                              const std::vector<Triple>& edge_b,
                              const CloudPtr& cloud_lidar,
                              const CloudPtr& feature_lidar,
                              const std::vector<pending_sweep>& raws);
        /// Fold a batch into the previous map keyframe instead of creating a new
        /// one (motion gate, see ProcessOneEpoch).  The cloud and the features
        /// are re-expressed onto the reference pose of that entry, so no point is
        /// lost and the placement stays rigid.
        void _foldIntoMapKeyframe(const SO3& R_e_b, const Triple& t_e_b,
                                  const std::vector<Triple>& surf_b,
                                  const std::vector<Triple>& edge_b,
                                  const CloudPtr& cloud_lidar,
                                  const CloudPtr& feature_lidar,
                                  const std::vector<pending_sweep>& raws);
        /// Redo the motion compensation of a pending keyframe with the current
        /// window trajectory.  Returns false when its sweeps are no longer
        /// covered by the window (the stored geometry is then kept as it is).
        bool _redeskewMapKeyframe(MapKeyFrame& kf);
        /// Store a map keyframe, applying the pose-graph correction of its epoch.
        void _mapInsertKeyframe(double time, const SO3& R_wl, const Triple& t_wl,
                                const CloudPtr& cloud,
                                const CloudPtr& feature_lidar);
        void _initExtrinsicBlock();
        void _loadExtrinsicPriorConfiguration(set_lidar* lset);
        void _initGlobalMap(set_lidar* lset);

        // ---- input -----------------------------------------------------
        lidar_data* _lidardata = nullptr;
        lidarPath   _lidar_path;
        LidarFrame  _lidarframe;

        // ---- feature extraction / compensation -------------------------
        lidar_feature_extractor* _extractor = nullptr;   ///< owned
        LIDAR_SCAN_TYPE _scan_type = LIDAR_VELODYNE;
        lidar_feature_config _feat_cfg;
        SO3    _R_bl = SO3::Identity();   ///< body <- lidar  (= R_lidar_imu)
        Triple _t_bl = Triple::Zero();    ///< lidar origin in the body frame
        bool   _use_lidar_factor = false;
        bool   _estimate_extrinsic = false;
        /// Verbose diagnostics switch, read from <lidar><lidar_debug> (0/1,
        /// default 0).  It gates both the per-evaluate dump of the lidar
        /// factors (through hwa_fgo::lidar_debug_enabled()) and the per-epoch /
        /// per-keyframe prints of this processor, so a normal run only shows
        /// the startup lines and the warnings.
        bool   _debug_info = false;
        int    _diag_level = 0;

        // ---- map -------------------------------------------------------
        std::deque<MapKeyFrame> _map_kfs;
        int    _map_kf_size = 20;
        double _map_search_radius = 0.5;
        /// Map-keyframe motion gate
        /// (<lidar><keyframe_trans_thresh> / <keyframe_rot_thresh>): a new map
        /// keyframe is only created when the platform moved at least this much
        /// since the previous one, otherwise the batch is folded into it.  The
        /// gate uses the ESTIMATED motion, so it cannot see a pure attitude
        /// drift - that needs the absolute / loop constraints.
        double _map_trans_thresh = 1.0;         ///< [m]
        double _map_rot_thresh_rad = 0.17453292519943295;
        /// Diagnostics of the raw-retention / re-deskew path.
        long   _redeskew_total = 0;
        long   _fold_total = 0;
        std::vector<LidarPlaneFeature> _submap_planes;
        std::vector<LidarLineFeature> _submap_lines;
        size_t _map_version = 0;
        size_t _submap_build_seq = 0;
        int _next_plane_id = 0;
        int _next_line_id = 0;
        int _next_factor_id = 0;

        // ---- residuals -------------------------------------------------
        std::vector<LidarPlaneObs> _plane_obs;
        std::vector<LidarLineObs> _line_obs;
        double _plane_position_sigma = 0.2;
        double _line_position_sigma = 0.4;
        double _plane_angle_sigma = 0.03;
        double _line_angle_sigma = 0.03;
        double _solver_time_limit = 0.04;

        // ---- association diagnostics (reset once per LiDAR batch) -------
        // Why a plane/edge feature did NOT become an observation, plus how
        // far the accepted ones sit from their fitted map plane.  With the
        // one-shot association of this factor these counters are the only way
        // to tell "no map yet / gate too tight / not planar / plane fit bad"
        // apart - see the "rej ..." / "res ..." fields of the batch line.
        int _assoc_q_surf = 0, _assoc_rej_surf_normal = 0,
            _assoc_rej_surf_offset = 0, _assoc_rej_surf_footprint = 0,
            _assoc_cap_dropped = 0;
        int _assoc_q_edge = 0, _assoc_rej_edge_dir = 0,
            _assoc_rej_edge_dist = 0, _assoc_rej_edge_overlap = 0;
        int _assoc_folded_surf = 0, _assoc_folded_edge = 0;
        int _assoc_matched_surf = 0, _assoc_matched_edge = 0;
        double _assoc_gate_max = 0.0;
        int    _assoc_res_n = 0;
        double _assoc_res_abs = 0.0;
        double _assoc_res_max = 0.0;

        struct DiagNodeSnapshot
        {
            Triple p = Triple::Zero();
            SO3 R = SO3::Identity();
            double time = 0.0;
        };
        long _diag_solve_id = 0;
        long _runtime_solve_id = 0;
        std::vector<DiagNodeSnapshot> _diag_pre_nodes;
        Triple _diag_pre_t_bl = Triple::Zero();
        SO3 _diag_pre_R_bl = SO3::Identity();
        std::ofstream _diag_factor_csv;
        bool _diag_csv_ready = false;
        std::ofstream _runtime_csv;
        bool _runtime_csv_ready = false;
        int _last_plane_candidates = 0;
        int _last_line_candidates = 0;
        int _last_plane_matched = 0;
        int _last_line_matched = 0;
        int _last_plane_factors_new = 0;
        int _last_line_factors_new = 0;
        int _last_ref_plane = 0;
        int _last_ref_line = 0;

        // ---- extrinsic parameter block (lidar -> body) -----------------
        double _para_ex[SIZE_POSE];
        Eigen::Vector3d _init_t_bl = Eigen::Vector3d::Zero();
        Eigen::Quaterniond _init_q_bl = Eigen::Quaterniond::Identity();
        Eigen::Vector3d _extrinsic_rotation_sigma =
            Eigen::Vector3d::Constant(0.001);
        Eigen::Vector3d _extrinsic_translation_sigma =
            Eigen::Vector3d::Constant(0.01);

        // ---- global mapping --------------------------------------------
        lidar_global_map _global_map;
        bool   _build_global_map = false;
        /// <lidar><global_map_points>features</global_map_points>: store only
        /// the edge/plane points of each keyframe in the global map (the point
        /// set LIO-SAM writes to GlobalMap.pcd) instead of the full sweeps.
        /// Output only - the scan-to-map association keeps the full keys.
        bool   _map_points_features = false;
        std::string _global_map_output = "map/global_map.pcd";
        SO3    _leave_R = SO3::Identity();  ///< pose of node 0 before the slide
        Triple _leave_t = Triple::Zero();
        Triple _leave_V = Triple::Zero();   ///< ECEF velocity of that same node
        bool   _leave_valid = false;
        /// Epoch -> pose-graph 4DoF correction (provided by the FGO layer).
        std::function<bool(double, SO3&, Triple&)> _pose_correction;

        // ---- incremental GLFW cloud preview -----------------------------
        int    _map_display_period = 10;   ///< show every N-th map keyframe
        size_t _map_kf_insertions = 0;     ///< map keyframes stored so far

        // ---- per-epoch timing breakdown (printed with <lidar><lidar_debug>1).
        // Wall-clock milliseconds accumulated inside one ProcessOneEpoch() call.
        // `place` is the (debug-only) map placement self-check, a subset of
        // `insert`.
        double _t_extract = 0.0;   ///< feature extraction of this epoch's sweeps
        double _t_deskew = 0.0;    ///< motion compensation of those sweeps
        double _t_submap = 0.0;    ///< association submap assembly + KD-tree build
        double _t_assoc = 0.0;     ///< kNN association of the features
        double _t_insert = 0.0;    ///< map keyframe insertion (global map)
        double _t_place = 0.0;     ///< ... of which the placement self-check
        double _t_redeskew = 0.0;  ///< re-deskew of the pending keyframes
        long   _epoch_timing_n = 0;///< epochs since start (rate limit + stats)
        /// Global-map indices of the keyframes whose cloud is in the viewer; the
        /// preview is rebuilt from them after a pose-graph correction.
        std::vector<size_t> _map_display_kfs;
        std::vector<Triple> _map_display_pending;
        bool   _map_display_ready = false;
        bool   _map_display_refresh = false;

        /// Sweeps received but not yet compensated.  The pose lookup only
        /// reaches the newest window node (the last vision keyframe), so a
        /// sweep has to wait until the window covers its end before the point
        /// times can be interpolated.
        std::deque<pending_sweep> _pending_sweeps;
        /// Nodes already matched by one sweep.  Keyed by stable node time
        /// because sliding-window node indices are remapped after every slide.
        std::set<double> _lidar_mounted_node_times;

        /// Maximum age of a sweep that has not found an eligible sliding-window
        /// node.  Expired sweeps are discarded instead of being attached outside
        /// their scan interval or with a clamped pose.
        double _deskew_max_wait = 0.5;
        bool   _deskew_warned = false;
        /// One-shot warning when the per-point time column had to be shifted or
        /// discarded (it would otherwise silently disable the motion
        /// compensation, see ProcessOneEpoch()).
        bool   _time_col_warned = false;

        /// LiDAR/IMU time offset [s] from the XML (<dt_lidar_imu>).  It is
        /// handed to lidar_data::load() exactly like dt_cam0_imu is handed to
        /// the image loader: a raw LiDAR stamp t corresponds to the IMU time
        /// t + dt, so the frame is selected at the right epoch and its
        /// timestamp already carries the correction.
        double _dt_lidar_imu = 0.0;

        /// Diagnostics for _interpolateBodyPose(): how many pose queries were
        /// answered from the IMU pre-integration vs from the degenerate
        /// fallback (which keeps the rotation of the interval start, i.e. it
        /// turns the attitude into a staircase).
        long _pose_queries = 0;
        long _pose_fallbacks = 0;
        /// Pose queries that fell outside the sliding window and were clamped to
        /// its oldest / newest node.  A left-clamped query returns the oldest
        /// node's pose for every point older than the window, which rotates that
        /// part of the sweep by the motion between the point time and _Time[0]:
        /// a turn-rate-proportional deskew error that is invisible to the
        /// within-batch chain check.  Reported per LiDAR batch as
        /// `window_clamp=<L>L/<R>R`.
        long _pose_clamp_left = 0;
        long _pose_clamp_right = 0;
        /// Largest IMU-vs-optimized endpoint residual that the pose
        /// interpolation had to ramp out over one node interval [deg].
        ///
        /// `_interpolateBodyPose()` anchors the IMU pre-integration at node i,
        /// so integrating it to the end of the interval reaches
        /// R_i * delta_q, which differs from the optimized R_j by the residual
        /// of the IMU factor (printed as `imu_vs_opt`).  Feeding the raw delta
        /// to the deskew makes the interpolated trajectory jump by that angle
        /// at every node epoch, which appears in the map as the same wall being
        /// rotated between keyframes.  The values are reported per LiDAR batch.
        double _endpoint_rot_deg = 0.0;
        double _endpoint_pos_m = 0.0;

        /// Legacy <lidar_proc_freq> value, retained only for configuration and
        /// log compatibility.  Sweep ingestion is no longer rate-limited here.
        double _lidar_proc_freq = 2.0;

        bool _first_sweep = true;
    };
}

#endif
