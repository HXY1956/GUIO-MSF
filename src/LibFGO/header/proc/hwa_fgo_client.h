#ifndef hwa_fgo_client_h
#define hwa_fgo_client_h

#include "hwa_set_all.h"
#include "hwa_set_proc.h"
#include "hwa_base_allproc.h"
#include "hwa_fgo_baseprocesser.h"
#include "hwa_fgo_insprocesser.h"
#include "hwa_fgo_visprocesser.h"
#include "hwa_fgo_uwbprocesser.h"
#include "hwa_fgo_trackprocesser.h"
#include "hwa_fgo_gnssprocesser.h"
#include "hwa_fgo_lidarprocesser.h"
#include "hwa_fgo_margprocesser.h"
#include "hwa_fgo_zuptprocesser.h"
#include "hwa_fgo_nhcprocesser.h"

#include "hwa_base_globaltrans.h"

#include <deque>

namespace hwa_fgo
{
    // ================================================================
    // Absolute-frame alignment support (VIO_FIRST)
    //
    // The pure-VIO initialization leaves the sliding window in the
    // INS/ECEF-like frame used by the mechanization: roll/pitch are
    // gravity aligned, but the yaw still carries whatever heading the
    // initial attitude had, and the origin carries the initial position
    // error.  To close that gap we accumulate, over a horizon much longer
    // than the sliding window itself,
    //   - the VIO window node snapshots (pose + the IMU pre-integration
    //     that covers the interval ending at the node), and
    //   - the absolute position track produced by the UWB solver (indoor)
    //     or by the GNSS PVT filter (outdoor).
    // The VIO trajectory is then re-integrated (interpolated) onto the
    // absolute epochs and the resulting 4-DOF (yaw + translation)
    // transform is applied to the whole window.
    // ================================================================
    enum ABS_ALIGN_SRC
    {
        ABS_ALIGN_NONE = 0,   ///< no absolute sensor -> keep VIO-only behaviour
        ABS_ALIGN_GNSS,       ///< OUTDOOR + UseGnss
        ABS_ALIGN_UWB         ///< INDOOR  + UseUwb
    };

    /// Snapshot of one VIO sliding-window node plus the pre-integration of
    /// the interval (previous node, this node].
    struct align_vio_node
    {
        double t = 0.0;                                   ///< node time [sow+dsec]
        Triple P = Triple::Zero();                        ///< IMU position (VIO frame)
        SO3 R = SO3::Identity();                          ///< body -> VIO frame
        Triple V = Triple::Zero();                        ///< IMU velocity (VIO frame)

        // ---- pre-integration snapshot (valid when dt > 0) -------------
        double dt = 0.0;                                  ///< integrated duration
        Triple dp = Triple::Zero();
        Triple dv = Triple::Zero();
        Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
        Triple linearized_ba = Triple::Zero();
        Triple linearized_bg = Triple::Zero();
        Triple linearized_acc = Triple::Zero();
        Triple linearized_gyr = Triple::Zero();
        std::vector<double> dt_buf;
        std::vector<Triple> acc_buf;
        std::vector<Triple> gyr_buf;
    };

    /// One absolute position epoch (GNSS PVT solution or UWB tag solution).
    struct align_abs_sample
    {
        double t = 0.0;
        Triple pos = Triple::Zero();   ///< ECEF antenna/tag position
        double sigma = 1.0;            ///< 1-sigma [m]
    };

    // ================================================================
    // fgo_workers
    //   Data/worker layer shared by the initializer and the tracker.
    //   It owns every sensor worker plus the sliding-window estimation
    //   primitives, so both initial_alignment (initialization) and
    //   fgo_client (recursive trajectory estimation) operate on exactly
    //   the same window/INS state.
    // ================================================================
    class fgo_workers {

    public:
        explicit fgo_workers(std::string site, std::string site_base, base_time beg, base_time end,
                             std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data);

    protected:

        baseprocesser baseworker;
        std::unique_ptr<gnssprocesser> gnssworker = nullptr;
        std::unique_ptr<insprocesser> insworker = nullptr;
        std::unique_ptr<uwbprocesser> uwbworker = nullptr;
        std::unique_ptr<trackprocesser> trackworker = nullptr;
        std::unique_ptr<lidarprocesser> lidarworker = nullptr;
        std::map<int, std::unique_ptr<visprocesser>> visworker;
        std::unique_ptr<margprocesser> margworker = nullptr;
        std::unique_ptr<zuptprocesser> zuptworker = nullptr;
        std::unique_ptr<nhcprocesser> nhcworker = nullptr;
        std::vector<baseprocesser*> all_workers;
        size_t _lidar_map_pg_version = 0;   ///< pose-graph version last synced

    protected:

        bool UseLidar;
        bool UseGnss;
        bool UseVis;
        bool UseUwb;
        bool UseIns = true;
        bool UseNhc;
        bool UseOdo;
        bool UseZupt;
        bool UseHgt;
        base_log _spdlog;

    protected:

        IGN_TYPE _ign_type;
        MEAS_TYPE Flag;
        int irc = 0;
        MEAS_INFO measinfo;
        base_posdata::data_pos posdata;
        std::set<MEAS_TYPE> _Meas_Type;
        // False only while the IC-GVINS style INS_FIRST refinement is still
        // running: the unified window stays absolute-only (GNSS/UWB+INS) and
        // visual reprojection factors are switched on by
        // initial_alignment::_enableVisualFactors().
        bool _vis_factors_active = true;
        // Lifecycle flag shared with the console control thread; checked by
        // both the initialization loops and the tracking loop.
        std::atomic<bool> running{ true };

        bool _coarse_aligned = false;
        bool _fine_aligned = false;

    protected:

        // ---- sliding-window estimation primitives -----------------------
        void _vector_to_double();
        void _double_to_vector();
        bool gnssOutlierLoop(bool high_effort);
        bool solveProblem(bool high_effort = false);
        void uwbPosteriorOptimization();
        bool optimization(bool high_effort);
        void marginalizaiton();
        void slide_window();

        bool _factorsEnabled(baseprocesser* worker)
        {
            if (!_vis_factors_active && worker && worker->_get_node_type() == VIS_NODE)
                return false;
            return true;
        }
        bool new_node() {
            return baseworker.new_node_inserted();
        }
        void reset() {
            baseworker.reset_status();
        }
        bool _time_to_margin() {
            return baseworker._time_to_margin();
        }
        /// Sliding-window/INS state shared by every worker.
        fgo_info* _info() const { return baseworker.info(); }
        /// Re-merge the lidar global map with the latest pose-graph poses.
        void _syncLidarMapFromPoseGraph(bool force = false);
        void _feedBack();

        // ---- measurement dispatch ---------------------------------------
        void _processMeasTypes();
        void write2file();

    };

    // ================================================================
    // initial_alignment
    //   Runs the complete system initialization BEFORE the tracking
    //   loop starts: worker init + time synchronization + coarse
    //   alignment (VIO_FIRST: pure VIO; INS_FIRST: GNSS/UWB absolute),
    //   followed by the IC-GVINS style absolute-window refinement that
    //   finally enables the visual factors.  Everything happens on the
    //   fgo_workers data, so when initializeSystem() returns the stream
    //   is ready for fgo_client::ProcessBatchFB()'s estimation loop.
    // ================================================================
    class initial_alignment : public fgo_workers {

    public:
        explicit initial_alignment(std::string site, std::string site_base, base_time beg, base_time end,
                                   std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data);

        bool initializeSystem();

    protected:
        int _init();
        void PreTimeSynchronization();
        bool align_process();
        void merge_init();
        bool _getMeas();

    private:
        bool _isVioFirst() const { return _init_strategy == "VIO_FIRST"; }
        bool _isInsFirst() const { return _init_strategy == "INS_FIRST"; }

        bool _driveUntilAligned();
        bool _runInsFirstRefinement();
		bool _anchor_alignment();
        bool _insFirstWindowStep();
        bool _vioFirstWindowStep();
        bool _vioRelativeWindowStep();
        void _enableVisualFactors();
        int _absNodeCount();

        // ---- VIO_FIRST absolute-frame alignment -------------------------
        void _snapshotVioTrack();
        void _upsertVioTrack(const align_vio_node& n);
        void _collectAbsoluteTrack();
        bool _sampleAbsolute(double t, Triple& pos, double& sigma, double& epoch);
        bool _interpVioTag(double t, Triple& tag) const;
        bool _estimateAbsoluteAlignment(SO3& R, Triple& t,
                                        double& psi_deg, double& span, double& cond,
                                        double& rms, int& used, int& rejected);
        void _applyAbsoluteAlignment(const SO3& R, const Triple& t);

    private:
        std::string _init_strategy;
        START_ENV startenv;
        ALIGN_TYPE _align_type = NONE;
		bool _anchor_aligned = false;   
        int first_window_solves = 0;
        int max_align_iterations = 20;
        static const int kInsFirstMinWindowSolves = 2;   // converged windows
        static const int kInsFirstMinAbsNodes = 6;       // GNSS/UWB nodes in window

        // ---- VIO_FIRST absolute-frame alignment state -------------------
        ABS_ALIGN_SRC _abs_src = ABS_ALIGN_NONE;
        bool _vio_inited = false;           ///< align_vins() succeeded once
        bool _abs_aligned = false;          ///< world transform already applied
        double _abs_interval = 1.0;         ///< nominal absolute sampling period [s]
        double _next_abs_epoch = -1.0;      ///< next absolute epoch to sample
        double _abs_start_time = -1.0;      ///< first absolute epoch collected
        double _abs_last_log = -1.0;        ///< throttles the waiting message
        double _align_min_baseline = 3.0;   ///< required horizontal excitation [m]
        Triple _abs_lever = Triple::Zero(); ///< IMU -> antenna/tag lever arm
        size_t _align_last_try = 0;         ///< tracks size at the last solve attempt
        std::deque<align_vio_node> _vio_track;
        std::deque<align_abs_sample> _abs_track;
    };

    // ================================================================
    // fgo_client
    //   Recursive trajectory-estimation loop only.  The while loop below
    //   never performs alignment/initialization; it starts after
    //   initial_alignment::initializeSystem() has converged.
    // ================================================================
    class fgo_client : public initial_alignment {
    public:
        explicit fgo_client(std::string site, std::string site_base, base_time beg, base_time end,
                            std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data);
        ~fgo_client();

        fgo_client(const fgo_client&) = delete;
        fgo_client& operator=(const fgo_client&) = delete;
        fgo_client(fgo_client&&) = default;
        fgo_client& operator=(fgo_client&&) = default;

        int ProcessBatchFB();
        void writePoseGraphFinalFile();
        void writeLidarMapFinalFile();
        void prtState() const {
            baseworker.printSlidingWindowStates();
        }

    private:
        void controlThread();
        std::thread _control_thread;
    };
}

#endif
