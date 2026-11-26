#ifndef hwa_fgo_vis_processer_h
#define hwa_fgo_vis_processer_h

#include "hwa_pg_posegraph.h"
#include "hwa_pg_relo_factor.h"

#include "hwa_set_base.h"
#include "hwa_set_proc.h"
#include "hwa_base_Time.h"
#include "hwa_base_TimeCost.h"
#include "hwa_base_posetrans.h"
#include "hwa_base_filter.h"
#include "hwa_base_allpar.h"
#include "hwa_base_iof.h"
#include "hwa_base_eigendef.h"
#include "hwa_vis_coder_stereousb.h"
#include "hwa_vis_base.h"
#include "hwa_vis_data.h"
#include "hwa_vis_coder.h"
#include "hwa_fgo_baseprocesser.h"
#include "hwa_fgo_factor_feature_projection.h"
#include "hwa_fgo_factor_feature_projection_td.h"
#include "hwa_fgo_factor_feature_projection_right.h"
#include "hwa_fgo_factor_extrinsic_prior.h"

#include <filesystem>
#include <limits>
#include <set>
#include <cstdlib>

using namespace hwa_vis;
#define NUM_OF_CAM 2

namespace hwa_pg {
    struct PGKeyFrame;
    struct RawKeyFrame;
}

namespace hwa_fgo {
    class visprocesser : public baseprocesser, public vis_base {
    public:
        explicit visprocesser(const baseprocesser& B, int ID, base_data* data = nullptr);
        explicit visprocesser(std::shared_ptr<set_base> gset, std::string site, int ID, base_log spdlog = nullptr, base_data* data = nullptr, base_time _beg = FIRST_TIME, base_time _end = LAST_TIME);
        ~visprocesser();

        void _write_calib();
        bool align_vins();
        void align_feedback();
        void load_imuobs();
        void removeFailures();
        void initializeDepth();
        void resetDepth();

        hwa_pg::RawKeyFrame buildRawKeyFrame();
        int currentPGNodeIndex() const;
        void updatePoseGraph();
        void _reloWindowDriftUpdate();
        void collectVisualFeatureMap(std::vector<std::pair<double, Eigen::Vector3d>>& live, std::vector<std::pair<double, Eigen::Vector3d>>& all, bool& replace);
        bool loop_closure(int cam_group_id) {
            return dynamic_cast<set_vis*>(_gset.get())->loop_closure(cam_group_id);
        }
        bool getPoseGraphPath(std::vector<Eigen::Vector3d>& positions, std::vector<std::pair<int, int>>& loop_pairs) const
        {
            if (!posegraph_) return false;
            return posegraph_->getPoseGraphSnapshot(positions, loop_pairs);
        }
        bool getPoseGraphFinalTrajectory(std::vector<std::pair<double, Eigen::Vector3d>>& out)
        {
            if (!posegraph_) return false;
            return posegraph_->getPoseGraphFinalTrajectory(out);
        }
        bool getPoseGraphFinalPoses(std::vector<hwa_pg::PGKeyframePose>& out)
        {
            if (!posegraph_) return false;
            return posegraph_->getPoseGraphFinalPoses(out);
        }
        bool getPoseGraphLocalFrame(Eigen::Matrix3d& C_ecef_local, Eigen::Vector3d& p0_ecef) const
        {
            if (!posegraph_) return false;
            return posegraph_->getLocalFrame(C_ecef_local, p0_ecef);
        }
        bool getPoseGraphDrift(double& yaw_deg, Eigen::Vector3d& t) const
        {
            if (!posegraph_) return false;
            return posegraph_->getDrift(yaw_deg, t);
        }
        bool getPoseGraphDriftTransform(Eigen::Matrix3d& dR, Eigen::Vector3d& dt) const
        {
            if (!posegraph_) return false;
            return posegraph_->getDriftTransform(dR, dt);
        }
        bool getPoseGraphKeyframePoses(std::vector<hwa_pg::PGKeyframePose>& out) const
        {
            if (!posegraph_) return false;
            return posegraph_->getKeyframePoses(out);
        }
        bool getPoseGraphCorrectionAt(
            double time, Eigen::Matrix3d& dR, Eigen::Vector3d& dt,
            double time_tol = std::numeric_limits<double>::max()) const
        {
            if (!posegraph_) return false;
            return posegraph_->getPoseCorrectionAt(time, dR, dt, time_tol);
        }
        size_t poseGraphVersion() const
        {
            return posegraph_ ? posegraph_->poseVersion() : 0;
        }
        bool getReloWindowDrift(Eigen::Matrix3d& dR_ecef, Eigen::Vector3d& dt_ecef) const
        {
            if (!_relo_drift_valid_) return false;
            dR_ecef = _relo_drift_dR_;
            dt_ecef = _relo_drift_dt_;
            return true;
        }
        void setAbsolutePositionProvider(std::function<bool(double, Eigen::Vector3d&, double&)> fn)
        {
            _abs_pos_provider = std::move(fn);
        }
        void save_frame(const cv::Mat& _frame) {
            std::filesystem::path save_dir = std::filesystem::current_path() / "tracked_image";
            std::ostringstream oss;
            double time = dTime() - dt_cam0_imu;
            oss << std::fixed << std::setprecision(2) << time;
            std::string filename = oss.str();

            filename.erase(filename.find('.'), 1);
            filename += "0000";

            std::filesystem::path save_path = save_dir / (filename + ".png");
            if (!_frame.empty()) {
                cv::imwrite(save_path.string(), _frame);
            }
        }

        bool addFeatureObservations() override;
        int ProcessOneEpoch() override;
        void AddData(base_data* data) override { imgdata = dynamic_cast<vis_data*>(data); };
        bool _init() override { return false; };
        void _addResidualBlocks(ceres::Problem& problem) override;
        void _addRelocalizationFactors(ceres::Problem& problem);
        void _addMarginInfo() override;
        void slide_window() override;
        void appendInitializationFrame();
        bool _time_valid(base_time inst) override;
        bool load_data() override;
        void _fgo_double_to_vector() override;
        void _fgo_vector_to_double() override;

    private:
        void _ensureBiasStorageCapacity();
        void _init_posegraph();
        void _init_extrinsic_prior();
        void alignVinsYawFromAbsoluteMotion();
        SO3 ric[NUM_OF_CAM];
        Triple tic[NUM_OF_CAM];   // transform form camera to imu
        // ---- camera-IMU extrinsic prior (hwa_fgo_factor_extrinsic_prior.h) --
        bool _ex_prior_enabled = false;
        Eigen::Quaterniond _ex_prior_rot;    // anchor, configured extrinsic
        Triple _ex_prior_t;                  // anchor, configured extrinsic
        Triple _ex_prior_sigma_rot;          // 1-sigma [rad]
        Triple _ex_prior_sigma_t;            // 1-sigma [m]

        vis_data* imgdata = nullptr;
        Triple initCamPos;
        std::string _site;

        struct vis_map_point {
            double anchor_time = 0.0;
            Eigen::Vector3d raw_ecef = Eigen::Vector3d::Zero();
        };
        /// feature id -> landmark.  Deliberately NEVER pruned: a landmark whose
        /// frame slid out of the sliding window stays fixed in the GLFW map.
        std::map<double, vis_map_point> _vis_map_points;
        /// pose-graph version the stored landmarks were corrected with
        size_t _vis_map_pg_version = 0;
        std::unique_ptr<hwa_pg::PGPoseGraph> posegraph_;
        bool _loop_closure_enabled = false;
        bool _fast_relocalization = false;
        bool relo_active_ = false;
        /// Epoch -> absolute position [ECEF] + 1-sigma [m] (see above).
        std::function<bool(double, Eigen::Vector3d&, double&)> _abs_pos_provider;
        double relo_time_ = 0.0;
        Eigen::Vector3d relo_old_pos_ = Eigen::Vector3d::Zero();    // raw old kf pose in ECEF
        Eigen::Matrix3d relo_old_rot_ = Eigen::Matrix3d::Identity();
        std::vector<std::pair<double, Eigen::Vector2d>> relo_obs_;  // (feature id, old kf normalized obs)
        // Free old-view pose in the current window frame. It is initialized
        // from the relocalized current node, not from the historical raw pose.
        double relo_old_pose_[7] = {0, 0, 0, 0, 0, 0, 1};
        std::uint64_t _last_relo_sequence_ = 0;
        // ---- change #2/#3 state (see _reloWindowDriftUpdate) ------------------
        bool _relo_prev_valid_ = false;    // the next solve contains a relo factor
        Eigen::Vector3d _relo_prev_pos_ = Eigen::Vector3d::Zero();   // window frame, pre-solve
        Eigen::Matrix3d _relo_prev_rot_ = Eigen::Matrix3d::Identity();
        Eigen::Vector3d _relo_ref_pos_ = Eigen::Vector3d::Zero();    // PG-corrected anchor [ECEF]
        Eigen::Matrix3d _relo_ref_rot_ = Eigen::Matrix3d::Identity();
        long _relo_drift_updates_ = 0;
        bool _relo_drift_valid_ = false;
        Eigen::Matrix3d _relo_drift_dR_ = Eigen::Matrix3d::Identity();
        Eigen::Vector3d _relo_drift_dt_ = Eigen::Vector3d::Zero();
        base_iof* _fcalib = nullptr;
        int cam_group_id;
        bool mIsFirstImg;
        int imu_frequency;
        int _imgproc_count = 0;
        std::ofstream TimeCostDebugOutFile;
        bool TimeCostDebugStatus = false;
		bool time_lock = false;
        double _initial_last_time = 0;
    };
}
#endif
