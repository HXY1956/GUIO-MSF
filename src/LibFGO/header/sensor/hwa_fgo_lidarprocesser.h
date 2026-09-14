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
#include "hwa_fgo_factor_lidar_plane.h"
#include "hwa_fgo_factor_lidar_edge.h"
#include "hwa_fgo_factor_initial_pose.h"

#include <deque>
#include <functional>
#include <vector>

using namespace hwa_lidar;

namespace hwa_fgo
{
    /**
     * @brief FGO lidar measurement processor.
     *
     * Pipeline of one lidar epoch:
     *
     *   sweep file
     *     -> feature extraction        (Velodyne ring-LOAM / Livox k-NN)
     *     -> motion compensation       (IMU pre-integration of the window)
     *     -> data association          (local feature map of recent keyframes)
     *     -> residual / Jacobian       (analytic, see the factor headers)
     *
     * Like the UWB processor the lidar does **not** insert its own states: the
     * measurements are attached to the *vision keyframe nodes* of the sliding
     * window.  Every sweep is deskewed onto the most recent vision keyframe and
     * the resulting feature points are stored in that keyframe's body frame.
     *
     * The map plane / line is held in ECEF and rebuilt once per lidar epoch
     * from the map keyframes evaluated at their current window estimates, so
     * the factors are linearized against the association geometry of that
     * epoch (the LIO-SAM / VINS-Fusion scheme).
     */
    class lidarprocesser : public baseprocesser, public lidar_base
    {
    public:
        explicit lidarprocesser(const baseprocesser& B, base_data* data = nullptr);
        explicit lidarprocesser(std::shared_ptr<set_base> gset, std::string site,
                                base_log spdlog = nullptr, base_data* data = nullptr,
                                base_time _beg = FIRST_TIME, base_time _end = LAST_TIME);
        ~lidarprocesser();

        int  ProcessOneEpoch() override { return ProcessOneEpoch(-1, -1.0); }

        /**
         * @brief Full FGO epoch: extract, compensate, associate.
         *
         * @param[in] vis_node  sliding-window index of the vision keyframe the
         *                      sweep is attached to (-1 when vision is absent)
         * @param[in] vis_time  that keyframe's time
         * @return LIDAR_MEAS when at least one residual was produced
         */
        int  ProcessOneEpoch(int vis_node, double vis_time);

        bool _init() override;
        bool _time_valid(base_time inst) override;
        bool load_data() override;

        void _addResidualBlocks(ceres::Problem& problem) override;
        void _addMarginInfo() override;
        void slide_window() override;
        void _fgo_vector_to_double() override;
        void _fgo_double_to_vector() override;

        int  surfObservationCount() const { return static_cast<int>(_surf_obs.size()); }
        int  edgeObservationCount() const { return static_cast<int>(_edge_obs.size()); }
        bool estimateExtrinsic() const { return _estimate_extrinsic; }

        // ---- global mapping --------------------------------------------
        /**
         * @brief Refresh the global-map poses from the pose graph.
         * Called by the FGO layer whenever the pose graph published a new
         * optimization result; the map re-merges its stored local clouds with
         * the corrected poses, so the already accumulated geometry moves.
         */
        void updateMapCorrections(const std::vector<map_kf_pose>& pg_kfs);

        /**
         * @brief Hand over the pose of window node 0 before the window slides.
         *
         * fgo_workers::slide_window() calls the INS worker first, which is the
         * one that actually shifts the window arrays; by the time this worker
         * is asked to slide, the leaving pose is gone.  The FGO layer therefore
         * passes it down explicitly.
         */
        void setLeavingKeyframePose(const SO3& R_e_b, const Triple& t_e_b)
        {
            _leave_R = R_e_b;
            _leave_t = t_e_b;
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

        size_t mapKeyframeCount() const { return _global_map.keyframeCount(); }
        size_t mapPointCount() const { return _global_map.storedPointCount(); }
        bool   mapCorrected() const { return _global_map.corrected(); }
        const std::string& globalMapOutputPath() const { return _global_map_output; }

    private:
        /// One point-to-plane observation of one keyframe node.
        struct LidarSurfObs
        {
            int node = -1;                  ///< sliding-window node
            Eigen::Vector3d p_l = Eigen::Vector3d::Zero();  ///< lidar frame, t_node
            Eigen::Vector3d n_w = Eigen::Vector3d::UnitZ();
            double d_w = 0.0;
            double sqrt_info = 100.0;
        };

        /// One point-to-line observation of one keyframe node.
        struct LidarEdgeObs
        {
            int node = -1;
            Eigen::Vector3d p_l = Eigen::Vector3d::Zero();
            Eigen::Vector3d A_w = Eigen::Vector3d::Zero();
            Eigen::Vector3d B_w = Eigen::Vector3d::Zero();
            double sqrt_info = 100.0;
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
        };

        // ---- pipeline --------------------------------------------------
        bool _readSweep(CloudPtr& cloud,
                        std::vector<double>* t_sec = nullptr,
                        LIDAR_POINT_TIME_KIND* t_kind = nullptr);

        /// One sweep waiting for the pose window to cover its end.
        struct pending_sweep
        {
            CloudPtr cloud;
            double t_beg = 0.0;
            std::vector<double> t_sec;                  ///< dataset time column
            LIDAR_POINT_TIME_KIND kind = LPT_UNKNOWN;
        };
        bool _interpolateBodyPose(double t, SO3& R_e_b, Triple& t_e_b);
        bool _poseOfMapKeyframe(const MapKeyFrame& kf, SO3& R_e_b, Triple& t_e_b) const;
        void _buildLocalMap();
        int  _associate(const lidar_feature_set& comp, int node);
        void _pushMapKeyframe(int node, double time,
                              const std::vector<Triple>& surf_b,
                              const std::vector<Triple>& edge_b,
                              const CloudPtr& cloud_lidar);
        /// Store a map keyframe, applying the pose-graph correction of its epoch.
        void _mapInsertKeyframe(double time, const SO3& R_wl, const Triple& t_wl,
                                const CloudPtr& cloud);
        void _initExtrinsicBlock();
        void _initGlobalMap(set_lidar* lset);

        // ---- input -----------------------------------------------------
        lidar_data* _lidardata = nullptr;
        lidarPath   _lidar_path;
        LidarFrame  _lidarframe;

        // ---- feature extraction / compensation -------------------------
        lidar_feature_extractor* _extractor = nullptr;   ///< owned
        LIDAR_SCAN_TYPE _scan_type = LIDAR_VELODYNE;
        lidar_feature_config _feat_cfg;
        SO3    _R_bl = SO3::Identity();   ///< body <- lidar  (R_lidar_imu^T)
        Triple _t_bl = Triple::Zero();    ///< lidar origin in the body frame
        bool   _use_lidar_factor = false;
        bool   _estimate_extrinsic = false;

        // ---- map -------------------------------------------------------
        std::deque<MapKeyFrame> _map_kfs;
        int    _map_kf_size = 20;
        double _map_search_radius = 0.5;
        int    _knn = 5;

        CloudPtr _map_surf_cloud;                       ///< local map, ECEF
        CloudPtr _map_edge_cloud;
        pcl::KdTreeFLANN<PointType> _kd_surf;
        pcl::KdTreeFLANN<PointType> _kd_edge;

        // ---- residuals -------------------------------------------------
        std::vector<LidarSurfObs> _surf_obs;
        std::vector<LidarEdgeObs> _edge_obs;
        double _surf_sqrt_info = 100.0;
        double _edge_sqrt_info = 100.0;

        // ---- extrinsic parameter block (lidar -> body) -----------------
        double _para_ex[SIZE_POSE];
        Eigen::Vector3d _init_t_bl = Eigen::Vector3d::Zero();
        Eigen::Quaterniond _init_q_bl = Eigen::Quaterniond::Identity();

        // ---- global mapping --------------------------------------------
        lidar_global_map _global_map;
        bool   _build_global_map = false;
        std::string _global_map_output = "map/global_map.pcd";
        SO3    _leave_R = SO3::Identity();  ///< pose of node 0 before the slide
        Triple _leave_t = Triple::Zero();
        bool   _leave_valid = false;
        /// Epoch -> pose-graph 4DoF correction (provided by the FGO layer).
        std::function<bool(double, SO3&, Triple&)> _pose_correction;

        // ---- incremental GLFW cloud preview -----------------------------
        int    _map_display_period = 10;   ///< show every N-th map keyframe
        size_t _map_kf_insertions = 0;     ///< map keyframes stored so far
        std::vector<Triple> _map_display_pending;
        bool   _map_display_ready = false;

        /// Sweeps received but not yet compensated.  The pose lookup only
        /// reaches the newest window node (the last vision keyframe), so a
        /// sweep has to wait until the window covers its end before the point
        /// times can be interpolated.
        std::deque<pending_sweep> _pending_sweeps;

        /// A stalled pose window (standstill / too little parallax -> no new
        /// vision keyframe) must not starve the lidar for ever: after this
        /// many seconds the oldest sweep is released anyway (with a warning,
        /// because its deskew falls back to the clamped pose).
        double _deskew_max_wait = 0.5;
        bool   _deskew_warned = false;

        /// Processing rate limit of the sweeps [Hz].  The sensor may deliver
        /// more sweeps than are useful for the map (10 Hz vs a 2 Hz need): the
        /// extra files are dropped without being read.  <= 0 -> every sweep.
        double _lidar_proc_freq = 2.0;
        double _last_processed_t = 0.0;

        bool _first_sweep = true;
    };
}

#endif
