#include "hwa_fgo_client.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace hwa_fgo {
    namespace {
        // ---- VIO_FIRST absolute-frame alignment tuning ------------------
        const double kAlignMinSigma      = 0.05;   ///< floor on a sample sigma [m]
        const double kAlignHuberKnee     = 2.0;    ///< IRLS knee (normalized)
        const double kAlignHardReject    = 6.0;    ///< IRLS hard rejection (normalized)
        const int    kAlignMinSamples    = 5;      ///< absolute epochs needed
        const int    kAlignRelaxSamples  = 3;      ///< epochs after kAlignMaxWait
        const double kAlignMaxWait       = 60.0;   ///< s before the gate is relaxed
        const double kAlignRelaxBaseline = 1.0;    ///< relaxed horizontal lever arm [m]
        const double kAlignLogPeriod     = 5.0;    ///< s between "still waiting" logs
        const size_t kAlignMaxAbsTrack   = 2000;   ///< samples kept (absolute)
        const size_t kAlignMaxVioTrack   = 4000;   ///< samples kept (VIO history)
        const double kAlignGapClamp      = 120.0;  ///< s, clamp after a long gap
    }

    bool initial_alignment::_getMeas()
    {
        _Meas_Type.clear(); Flag = NO_MEAS;

        double ins_crt = insworker->Time().sow() + insworker->Time().dsec();

        if (UseVis) visworker[0]->load_imuobs();

        if (!_coarse_aligned && _isVioFirst() && UseVis) {
            if (UseVis && visworker[0]->_time_valid(insworker->Time()) && visworker[0]->load_data() && visworker[0]->timecheck()) {
                _Meas_Type.insert(MEAS_TYPE::VIS_MEAS);
            }
            return _Meas_Type.size() > 0;
        }

        if (UseGnss && gnssworker && gnssworker->_time_valid(insworker->Time()) && gnssworker->load_data() && gnssworker->timecheck()) {
            _Meas_Type.insert(MEAS_TYPE::GNSS_MEAS);
        }

        if (UseUwb && uwbworker && uwbworker->independentMode() && uwbworker->_time_valid(insworker->Time()) && uwbworker->load_data() && uwbworker->timecheck())
        {
            _Meas_Type.insert(MEAS_TYPE::UWB_MEAS);
        }

        if (UseVis && _vis_factors_active && visworker[0]->_time_valid(insworker->Time()) && visworker[0]->load_data() && visworker[0]->timecheck()) {
            _Meas_Type.insert(MEAS_TYPE::VIS_MEAS);
        }

        if (UseLidar && _coarse_aligned && _vis_factors_active && lidarworker->_time_valid(insworker->Time()) && lidarworker->load_data() && lidarworker->timecheck()) {
            _Meas_Type.insert(MEAS_TYPE::LIDAR_MEAS);
        }

        MEAS_TYPE meas_type = insworker->meas_state();
        if (double_eq(std::fabs(ins_crt - int(ins_crt)), 0.0))
        {
            if (UseZupt && meas_type == ZUPT_MEAS) {
                zuptworker->insert(insworker->Time());
            }
            else if (UseNhc && meas_type == NHC_MEAS) {
                nhcworker->insert(insworker->Time());
            }
            else
            {
                baseworker.motion_insert(insworker->Time(), MOTION_TYPE::m_default);
            }
        }

        if (double_eq(fabs(ins_crt - int(ins_crt)), 0.001) && insworker->MimuMeas())
        {
            _Meas_Type.insert(MEAS_TYPE::R_MIMU_MEAS);
            _Meas_Type.insert(MEAS_TYPE::P_MIMU_MEAS);
        }

        return _Meas_Type.size() > 0;
    }
    // ================================================================
    // initial_alignment : full pre-loop initialization
    // ================================================================
    initial_alignment::initial_alignment(std::string site, std::string site_base, base_time _beg, base_time _end,
        std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data)
        : fgo_workers(site, site_base, _beg, _end, gset, spdlog, data)
    {
        set_ign* ign = dynamic_cast<set_ign*>(gset.get());
        _init_strategy = ign->init_strategy();
        startenv = str2startenv(ign->start_env());
        _align_type = ign->align_type();

        if (startenv == START_ENV::INDOOR && UseUwb)
            _abs_src_for_factors = ABS_ALIGN_UWB;
        else if (startenv == START_ENV::OUTDOOR && UseGnss)
            _abs_src_for_factors = ABS_ALIGN_GNSS;

        if (_isVioFirst())
        {
            if (startenv == START_ENV::INDOOR && UseUwb)
                _abs_src = ABS_ALIGN_UWB;
            else if (startenv == START_ENV::OUTDOOR && UseGnss)
                _abs_src = ABS_ALIGN_GNSS;

            if (_abs_src == ABS_ALIGN_UWB && uwbworker)
            {
                _abs_lever = uwbworker->get_lever();
                _abs_interval = std::max(uwbworker->sampleInterval(), 1e-3);
            }
            else if (_abs_src == ABS_ALIGN_GNSS && gnssworker)
            {
                _abs_lever = gnssworker->get_lever();
                _abs_interval = 1.0;
            }

            const double pd = ign->pos_dist();
            if (pd > 0.0)
                _align_min_baseline = std::max(pd, 1.0);

            if (_abs_src == ABS_ALIGN_NONE)
            {
                std::cout << "[ALIGN] VIO_FIRST without an absolute source "
                    "(INDOOR+UWB / OUTDOOR+GNSS both unavailable): falling back "
                    "to the legacy translation-only anchor alignment"
                    << std::endl;
            }
            else
            {
                std::cout << "[ALIGN] VIO_FIRST world-frame alignment armed: "
                    << "source=" << (_abs_src == ABS_ALIGN_UWB ? "UWB" : "GNSS")
                    << " rate=" << std::fixed << std::setprecision(2)
                    << _abs_interval << " s"
                    << " min_baseline=" << _align_min_baseline << " m"
                    << std::endl;
            }
        }

        if (_isInsFirst() && UseVis)
        {
            _vis_factors_active = false;
            std::cout << "[INIT] INS_FIRST: visual reprojection factors start "
                "disabled; absolute-window refinement runs first"
                << std::endl;
        }
    }

    bool initial_alignment::initializeSystem()
    {
        if (_init() != 1) {
            if (_spdlog) SPDLOG_LOGGER_INFO(_spdlog, "gipn_client", "initialize ipn_client filter failed!!! ");
            return false;
        }
        this->PreTimeSynchronization();

        const bool local_window_requested = _info()->_local_window;
        _info()->_local_window = local_window_requested && !UseGnss;
        if (local_window_requested && UseGnss)
        {
            std::cout << "[LOCAL][WARN] <fgo><local_window>true</local_window> "
                         "is unsupported while GNSS is enabled; staying in ECEF"
                      << std::endl;
        }
        if (_info()->_local_window)
            std::cout << "[LOCAL] sliding window in local ENU + 4-DoF global "
                         "block (yaw + anchor); ECEF only through the block"
                      << std::endl;
        else
            std::cout << "[LOCAL] sliding window stays in ECEF (GNSS DD factors "
                         "are not converted to the local frame yet)"
                      << std::endl;

        if (_init_strategy.empty())
        {
            if (_align_type != NONE)
            {
                std::cerr << "[INIT] unsupported legacy Alignment Type without "
                    "InitStrategy; use InitStrategy=\"VIO_FIRST\" "
                    "(GVINS-style) or \"INS_FIRST\" (IC-GVINS-style) "
                    "in <integration><Alignment>" << std::endl;
                return false;
            }
            _coarse_aligned = true;
            insworker->set_solver_flag(NON_LINEAR);
            merge_init();
            return true;
        }

        if (_isVioFirst() && !UseVis)
        {
            std::cerr << "[INIT] VIO_FIRST requires vision enabled "
                "(<Vision Type=\"ON\">)" << std::endl;
            return false;
        }

        std::cerr << "[INIT] strategy=" << _init_strategy
            << " startenv=" << (startenv == OUTDOOR ? "OUTDOOR" : "INDOOR")
            << " UseVis=" << UseVis
            << " UseLidar=" << UseLidar
            << " UseGnss=" << UseGnss
            << " UseUwb=" << UseUwb << std::endl;

        if (!_driveUntilAligned())
            return false;

        if (_isInsFirst() && !_vis_factors_active)
        {
            if (!_runInsFirstRefinement())
                return false;
        }

        return true;
    }

    int initial_alignment::_init()
    {
        if ((UseIns && !insworker->_init()) || (UseGnss && !gnssworker->_init())
            || (UseUwb && !uwbworker->_init()) || (UseLidar && !lidarworker->_init()))
        {
            if (_spdlog) SPDLOG_LOGGER_INFO(_spdlog, std::string("t_gipn_client:  ") + "initialize ipn_client filter failed!!! ");
            return -1;
        }
        return 1;
    }

    void initial_alignment::PreTimeSynchronization() {

        switch (startenv) {

        case INDOOR:

            if (UseUwb) {

                if (insworker->_beg() < uwbworker->_beg()) {
                    insworker->erase_bef(uwbworker->_beg());
                }
                else
                {
                    uwbworker->ProcessBatch(uwbworker->Time(), insworker->Time());
                    uwbworker->timesynchronization(insworker->Time());
                }
            }

            if (UseGnss)
                gnssworker->timesynchronization(insworker->Time());

            break;

        case OUTDOOR:

            if (UseGnss) {

                if (insworker->_beg() < gnssworker->_beg()) {
                    insworker->erase_bef(gnssworker->_beg());
                    gnssworker->set_obs(gnssworker->_beg(), gnssworker->_end());
                }
                else
                {
                    gnssworker->gnss_proc_pvtflt::processBatch(gnssworker->Time(), insworker->Time(), false);
                    gnssworker->timesynchronization(insworker->Time());
                }
            }

            if (UseUwb)
                uwbworker->timesynchronization(insworker->Time());

            break;
        }
    }

#pragma optimize("", off)

    bool initial_alignment::_driveUntilAligned()
    {
        if (_coarse_aligned)
            return true;

        while (running.load() && first_window_solves < max_align_iterations)
        {
            if (insworker->Time() > insworker->_end())
                break;

            insworker->load_data();
            insworker->ProcessOneEpoch();
            _getMeas();
            _processMeasTypes();

            if (!_coarse_aligned && align_process())
            {
                _coarse_aligned = true;
                //merge_init();
            }

            if (!_coarse_aligned)
            {
                if (_time_to_margin())
                {
                    if (_vio_inited)
                        _vioRelativeWindowStep();
                    else
                        slide_window();
                }

                continue;
            }

            if (_abs_src == ABS_ALIGN_NONE) {
                _fine_aligned = true;
                if (_time_to_margin())
                    slide_window();
                return true;
            }

            if (_time_to_margin())
            {
                if (_isInsFirst())
                    _fine_aligned = _insFirstWindowStep();
                else
                    _fine_aligned = _vioFirstWindowStep();

                if (_fine_aligned)
                    return true;
            }
        }

        return false;
    }

    bool initial_alignment::_runInsFirstRefinement()
    {
        while (running.load())
        {
            if (insworker->Time() > insworker->_end())
                break;

            insworker->load_data();
            insworker->ProcessOneEpoch();

            _getMeas();
            _processMeasTypes();

            if (_time_to_margin())
            {
                if (_insFirstWindowStep())
                    return true;
            }
        }

        return false;
    }

    bool initial_alignment::_insFirstWindowStep()
    {
        bool init_converged = this->optimization(true);
        int init_abs_nodes = _absNodeCount();   // pre-marginalization

        this->marginalizaiton();
        this->slide_window();
        this->feed_back();

        first_window_solves++;

        if (init_converged &&
            init_abs_nodes >= kInsFirstMinAbsNodes &&
            first_window_solves >= kInsFirstMinWindowSolves)
        {
            _enableVisualFactors();
            return true;
        }

        std::cout << "[INIT] INS_FIRST still refining: "
            << "converged=" << init_converged
            << " abs_nodes=" << init_abs_nodes
            << "/" << kInsFirstMinAbsNodes
            << " solves=" << first_window_solves
            << std::endl;

        return false;
    }

    bool initial_alignment::_vioFirstWindowStep()
    {
        // Once the absolute-frame alignment has locked the world transform the
        // legacy single-point anchor pull would undo it, so it is skipped.
        if (!_abs_aligned && !_anchor_aligned)
            _anchor_aligned = _anchor_alignment();

        std::cout << "[INIT] START VIS_FIRST Refining \n";

        bool init_converged = this->optimization(false);

        this->marginalizaiton();
        this->slide_window();
        this->feed_back();

        first_window_solves++;

        std::cout << "[INIT] VIS_FIRST still refining: "
            << "converged=" << init_converged
            << " solves=" << first_window_solves
            << std::endl;

        return init_converged;
    }

    // Keeps the sliding window properly optimized while the VIO is still
    // expressed in its own relative frame and the absolute track used for the
    // world alignment is being accumulated.
    //
    // Deliberately no marginalization here: a prior would be linearized in the
    // relative frame and would then have to follow the world transform.  The
    // first marginalization is therefore built right after the alignment, in
    // the world frame.
    bool initial_alignment::_vioRelativeWindowStep()
    {
        this->optimization(false);
        this->slide_window();
        this->feed_back();
        return true;
    }

    bool initial_alignment::_anchor_alignment() {

        Triple _dt;
        bool flag = false;

        if (startenv == INDOOR && UseUwb && uwbworker)
            flag = uwbworker->_anchor_alignment(_dt);
        else if (startenv == OUTDOOR && UseGnss && gnssworker)
            flag = gnssworker->_anchor_alignment(_dt);

        if (!flag)
            return false;

        baseworker._refine_frame_pose(SO3::Identity(), _dt);

        if (UseVis) {
            visworker[0]->resetDepth();
            visworker[0]->initializeDepth();
        }

        return true;
    }

    void initial_alignment::_enableVisualFactors()
    {
        _vis_factors_active = true;

        if (UseUwb && uwbworker)
            uwbworker->setIndependentMode(false);

        if (UseVis && visworker.find(0) != visworker.end() && visworker[0])
        {
            visworker[0]->resetDepth();
            visworker[0]->initializeDepth();
        }
    }

    int initial_alignment::_absNodeCount()
    {
        int n = 0;
        if (UseGnss && gnssworker)
            n += static_cast<int>(gnssworker->_node_index_copy().size());
        if (UseUwb && uwbworker && uwbworker->independentMode())
            n += static_cast<int>(uwbworker->_node_index_copy().size());
        return n;
    }

    // ================================================================
    // VIO_FIRST absolute-frame alignment
    //
    // The pure-VIO window lives in the INS/ECEF-like frame: roll and pitch
    // are gravity aligned, but the yaw still carries the heading of the
    // configured initial attitude and the origin carries the initial
    // position error (LibVIS::visualInitialAlign() re-anchors the visual
    // frame to the INS attitude, so the residual misalignment is a rotation
    // about the local vertical plus a translation).  Both are unobservable
    // from VIO alone and are recovered here from the absolute track.
    // ================================================================

    void initial_alignment::_upsertVioTrack(const align_vio_node& n)
    {
        // Entries are stored in increasing time order and the window only
        // moves forward, so the matching slot is always at or near the tail.
        for (auto it = _vio_track.rbegin(); it != _vio_track.rend(); ++it)
        {
            if (std::fabs(it->t - n.t) < 1e-6) { *it = n; return; }
            if (it->t < n.t) { _vio_track.insert(it.base(), n); return; }
        }
        _vio_track.push_front(n);
    }

    void initial_alignment::_snapshotVioTrack()
    {
        if (!UseVis)
            return;

        if (_vio_track.size() > 0 && fabs(_info()->_Time[_info()->rover_count - 1] - _vio_track.rbegin()->t) < 1e-4)
            return;

        for (int i = 0; i < _info()->rover_count; i++)
        {
            align_vio_node n;
            n.t = _info()->_Time[i];
            n.P = _info()->_Ps[i];
            n.R = _info()->_Rs[i];
            n.V = _info()->_Vs[i];

            // Reuse the raw IMU samples already stored for this node: they
            // never change once the node has been created, so they only have
            // to be copied once.
            for (auto it = _vio_track.rbegin(); it != _vio_track.rend(); ++it)
            {
                if (std::fabs(it->t - n.t) < 1e-6)
                {
                    n.dt_buf = it->dt_buf;
                    n.acc_buf = it->acc_buf;
                    n.gyr_buf = it->gyr_buf;
                    break;
                }
                if (it->t < n.t) break;
            }

            IntegrationBase* pre = _info()->_pre_integrations[i];
            if (pre && pre->sum_dt > 0.0)
            {
                n.dt = pre->sum_dt;
                n.dp = pre->delta_p;
                n.dv = pre->delta_v;
                n.dq = pre->delta_q;
                n.linearized_ba = pre->linearized_ba;
                n.linearized_bg = pre->linearized_bg;
                n.linearized_acc = pre->linearized_acc;
                n.linearized_gyr = pre->linearized_gyr;

                if (n.dt_buf.size() != pre->dt_buf.size())
                {
                    n.dt_buf = pre->dt_buf;
                    n.acc_buf = pre->acc_buf;
                    n.gyr_buf = pre->gyr_buf;
                }
            }

            _upsertVioTrack(n);
        }

        while (_vio_track.size() > kAlignMaxVioTrack)
            _vio_track.pop_front();
    }

    bool initial_alignment::_sampleAbsolute(double t, Triple& pos, double& sigma,
                                            double& epoch)
    {
        if (!insworker)
            return false;

        base_time target(insworker->Time().gwk(), t);

        if (_abs_src == ABS_ALIGN_UWB && UseUwb && uwbworker)
            return uwbworker->sampleAbsPosition(target, pos, sigma, epoch);

        if (_abs_src == ABS_ALIGN_GNSS && UseGnss && gnssworker)
            return gnssworker->sampleAbsPosition(target, pos, sigma, epoch);

        return false;
    }

    void initial_alignment::_collectAbsoluteTrack()
    {
        if (_abs_src == ABS_ALIGN_NONE || !insworker)
            return;

        const double crt = insworker->Time().sow() + insworker->Time().dsec();
        if (crt <= 0.0)
            return;

        if (_next_abs_epoch < 0.0)
        {
            _next_abs_epoch = crt;
            _abs_start_time = crt;
        }

        // Never try to back-fill a huge gap (the filters are sequential).
        if (crt - _next_abs_epoch > kAlignGapClamp)
            _next_abs_epoch = crt - kAlignGapClamp;

        while (_next_abs_epoch <= crt + 1e-9 && running.load())
        {
            Triple pos = Triple::Zero();
            double sigma = 1.0;
            double epoch = _next_abs_epoch;

            if (_sampleAbsolute(_next_abs_epoch, pos, sigma, epoch))
            {
                align_abs_sample s;
                s.t = epoch;
                s.pos = pos;
                s.sigma = std::max(sigma, kAlignMinSigma);
                _abs_track.push_back(s);
                while (_abs_track.size() > kAlignMaxAbsTrack)
                    _abs_track.pop_front();
            }

            _next_abs_epoch = (epoch > _next_abs_epoch)
                ? epoch + _abs_interval
                : _next_abs_epoch + _abs_interval;
        }

        if (!_abs_aligned &&
            (_abs_last_log < 0.0 || crt - _abs_last_log > kAlignLogPeriod))
        {
            _abs_last_log = crt;
            std::cout << "[ALIGN] accumulating absolute track: samples="
                << _abs_track.size()
                << " waited=" << std::fixed << std::setprecision(1)
                << (crt - _abs_start_time) << " s"
                << " (yaw needs horizontal excitation)" << std::endl;
        }
    }

    bool initial_alignment::_interpVioTag(double t, Triple& tag) const
    {
        const std::deque<align_vio_node>& track = _vio_track;
        if (track.size() < 2)
            return false;

        for (size_t j = 1; j < track.size(); j++)
        {
            const align_vio_node& a = track[j - 1];
            const align_vio_node& b = track[j];

            const double dur = (b.dt > 0.0) ? b.dt : (b.t - a.t);
            if (dur <= 0.0)
                continue;
            if (t < a.t - 1e-4 || t > a.t + dur + 1e-4)
                continue;

            Triple P = a.P;
            Triple V = a.V;
            SO3 R = a.R;

            if (b.dt > 0.0 && !b.dt_buf.empty())
            {
                // Re-integrate the IMU samples of interval (a, b] up to t,
                // which is exact at both ends of the interval:
                //   P(t) = P_a + V_a*D - 0.5*g*D^2 + R_a * delta_p(D)
                IntegrationBase partial(b.linearized_acc, b.linearized_gyr,
                                        b.linearized_ba, b.linearized_bg);
                partial.init_ins(_info()->_acc_n, _info()->_acc_w,
                                 _info()->_gyr_n, _info()->_gyr_w,
                                 _info()->_gravity);

                const double target = t - a.t;
                double acc = 0.0;
                for (size_t i = 0; i < b.dt_buf.size(); i++)
                {
                    if (acc + b.dt_buf[i] > target + 1e-9)
                        break;
                    partial.push_back(b.dt_buf[i], b.acc_buf[i], b.gyr_buf[i]);
                    acc += b.dt_buf[i];
                }

                const double D = std::min(acc, std::max(target, 0.0));

                // ---- endpoint correction ---------------------------------
                // The pre-integration is anchored at node a, so integrating it
                // to the end of the interval reaches a.R * delta_q, which
                // differs from the optimized b.R by the IMU-factor residual.
                // Without correcting it the sampled VIO track jumps at every
                // node, which biases the 4-DOF yaw fit; ramp the residual out
                // so that both ends of the interval are reproduced exactly.
                const double alpha =
                    std::min(std::max((t - a.t) / dur, 0.0), 1.0);
                const Eigen::Quaterniond q_a(a.R);
                const Eigen::Quaterniond q_b(b.R);
                const Eigen::Quaterniond q_full(b.dq.normalized());
                const Eigen::Quaterniond q_res =
                    (q_full.conjugate() * q_a.conjugate() * q_b).normalized();

                Eigen::Quaterniond q_out =
                    q_a * Eigen::Quaterniond(partial.delta_q).normalized() *
                    Eigen::Quaterniond::Identity().slerp(alpha, q_res);
                q_out.normalize();
                R = q_out.toRotationMatrix();

                const Triple p_pred_end = a.P + a.V * dur
                                          - 0.5 * _info()->_gravity * dur * dur
                                          + a.R * b.dp;
                const Triple dp_res = b.P - p_pred_end;
                P = a.P + a.V * D
                    - 0.5 * _info()->_gravity * D * D
                    + a.R * partial.delta_p
                    + alpha * dp_res;
                V = a.V - _info()->_gravity * D + a.R * partial.delta_v
                    + alpha * (b.V - (a.V - _info()->_gravity * dur + a.R * b.dv));
            }
            else
            {
                // Fall back to a smooth interpolation when the interval has no
                // IMU samples (should not happen for a settled window).
                const double alpha =
                    std::min(std::max((t - a.t) / dur, 0.0), 1.0);
                P = (1.0 - alpha) * a.P + alpha * b.P;
                V = (1.0 - alpha) * a.V + alpha * b.V;
                const Eigen::Quaterniond qa(a.R);
                const Eigen::Quaterniond qb(b.R);
                R = qa.slerp(alpha, qb).normalized().toRotationMatrix();
            }

            tag = P + R * _abs_lever;
            return true;
        }

        return false;
    }

    bool initial_alignment::_estimateAbsoluteAlignment(SO3& Rwv, Triple& twv,
        double& psi_deg, double& span, double& cond, double& rms,
        int& used, int& rejected)
    {
        psi_deg = 0.0; span = 0.0; cond = 0.0; rms = 0.0;
        used = 0; rejected = 0;
        Rwv = SO3::Identity();
        twv = Triple::Zero();

        // Only redo the fit when a new absolute epoch has arrived: the loop
        // runs at IMU rate and the answer cannot change in between.
        if (_abs_track.size() == _align_last_try)
            return false;
        _align_last_try = _abs_track.size();

        const int n = static_cast<int>(_abs_track.size());
        if (n < 2)
            return false;

        // ---- 1. sample the VIO trajectory at the absolute epochs -------
        std::vector<Eigen::Vector3d> vio, abs;
        std::vector<double> w0;
        vio.reserve(n); abs.reserve(n); w0.reserve(n);

        for (int k = 0; k < n; k++)
        {
            Eigen::Vector3d tag;
            if (!_interpVioTag(_abs_track[k].t, tag))
                continue;
            if (!tag.allFinite() || !_abs_track[k].pos.allFinite())
                continue;

            vio.push_back(tag);
            abs.push_back(_abs_track[k].pos);

            const double s = std::max(_abs_track[k].sigma, kAlignMinSigma);
            w0.push_back(1.0 / (s * s));
        }

        const int m = static_cast<int>(vio.size());
        if (m < 2)
            return false;

        // ---- 2. horizontal excitation gate (yaw observability) --------
        Triple mean_abs = Triple::Zero();
        for (int k = 0; k < m; k++)
            mean_abs += abs[k];
        mean_abs /= static_cast<double>(m);

        const SO3 Cne = Cen(Cart2Geod(mean_abs, false));   // local ENU -> ECEF
        const SO3 Cen_t = Cne.transpose();                 // ECEF -> local ENU

        std::vector<Eigen::Vector2d> abs_h(m), vio_h(m);
        for (int k = 0; k < m; k++)
        {
            abs_h[k] = (Cen_t * (abs[k] - mean_abs)).head<2>();
            vio_h[k] = (Cen_t * vio[k]).head<2>();
        }

        for (int i = 0; i < m; i++)
            for (int j = i + 1; j < m; j++)
                span = std::max(span, (abs_h[i] - abs_h[j]).norm());

        double waited = 0.0;
        if (_abs_start_time > 0.0)
            waited = (insworker->Time().sow() + insworker->Time().dsec())
                     - _abs_start_time;
        const bool relaxed = waited > kAlignMaxWait;

        const int need_samples = relaxed ? kAlignRelaxSamples : kAlignMinSamples;
        const double need_baseline =
            relaxed ? kAlignRelaxBaseline : _align_min_baseline;

        if (m < need_samples || span < need_baseline)
        {
            const double now = insworker->Time().sow() + insworker->Time().dsec();
            if (_abs_last_log < 0.0 || now - _abs_last_log > kAlignLogPeriod)
            {
                _abs_last_log = now;
                std::cout << "[ALIGN] waiting for absolute excitation: samples="
                    << m << "/" << need_samples
                    << " span=" << std::fixed << std::setprecision(2) << span
                    << "/" << need_baseline << " m"
                    << " waited=" << std::setprecision(1) << waited << " s"
                    << (relaxed ? "  (gate relaxed)" : "")
                    << std::endl;
            }
            return false;
        }

        // ---- 3. weighted 2-D Procrustes on the horizontal components ---
        std::vector<double> w(w0);
        double psi = 0.0;
        Eigen::Vector2d mu_v = Eigen::Vector2d::Zero();
        Eigen::Vector2d mu_a = Eigen::Vector2d::Zero();

        for (int iter = 0; iter < 4; iter++)
        {
            double sw = 0.0;
            mu_v.setZero();
            mu_a.setZero();
            for (int k = 0; k < m; k++)
            {
                sw += w[k];
                mu_v += w[k] * vio_h[k];
                mu_a += w[k] * abs_h[k];
            }
            if (!(sw > 0.0))
                return false;
            mu_v /= sw;
            mu_a /= sw;

            double s_xx = 0.0, s_xy = 0.0, s_yx = 0.0, s_yy = 0.0;
            for (int k = 0; k < m; k++)
            {
                const Eigen::Vector2d u = vio_h[k] - mu_v;
                const Eigen::Vector2d v = abs_h[k] - mu_a;
                s_xx += w[k] * u.x() * v.x();
                s_xy += w[k] * u.x() * v.y();
                s_yx += w[k] * u.y() * v.x();
                s_yy += w[k] * u.y() * v.y();
            }
            // psi such that Rz(psi) * u ~= v
            psi = std::atan2(s_xy - s_yx, s_xx + s_yy);

            const SO3 Rz = base_att_trans::q2mat(
                base_att_trans::a2qua(Triple(0.0, 0.0, psi)));
            Rwv = Cne * Rz * Cen_t;

            Triple num = Triple::Zero();
            double den = 0.0;
            for (int k = 0; k < m; k++)
            {
                num += w[k] * (abs[k] - Rwv * vio[k]);
                den += w[k];
            }
            twv = num / den;

            if (iter == 3)
                break;

            bool changed = false;
            for (int k = 0; k < m; k++)
            {
                const double s = std::sqrt(1.0 / w0[k]);
                const double e = (abs[k] - (Rwv * vio[k] + twv)).norm() /
                                 std::max(s, kAlignMinSigma);
                double wk = w0[k];
                if (e > kAlignHardReject)
                    wk = 0.0;
                else if (e > kAlignHuberKnee)
                    wk = w0[k] * (kAlignHuberKnee / e);

                if (std::fabs(wk - w[k]) > 1e-12 * w0[k])
                    changed = true;
                w[k] = wk;
            }
            if (!changed)
                break;
        }

        // ---- 4. diagnostics -------------------------------------------
        // cond = sqrt(sum |r_k|^2) over the horizontal VIO samples about their
        // centroid, i.e. the denominator of the yaw variance
        //   sigma_psi ~= sigma_abs / cond  [rad].
        Eigen::Vector2d c_v = Eigen::Vector2d::Zero();
        double swc = 0.0;
        for (int k = 0; k < m; k++)
        {
            if (w[k] <= 0.0) continue;
            c_v += w[k] * vio_h[k];
            swc += w[k];
        }
        if (swc > 0.0)
            c_v /= swc;

        double sum_r2 = 0.0, fit2 = 0.0, sigma_sum = 0.0;
        int counted = 0;
        for (int k = 0; k < m; k++)
        {
            if (w[k] <= 0.0)
            {
                rejected++;
                continue;
            }
            const Eigen::Vector2d u = vio_h[k] - c_v;
            sum_r2 += u.squaredNorm();

            const double res = (abs[k] - (Rwv * vio[k] + twv)).norm();
            fit2 += res * res;
            sigma_sum += std::max(std::sqrt(1.0 / w0[k]), kAlignMinSigma);
            counted++;
        }

        if (counted <= 0)
            return false;

        const double sigma_typ = sigma_sum / static_cast<double>(counted);
        cond = std::sqrt(sum_r2);
        rms = std::sqrt(fit2 / static_cast<double>(counted));
        psi_deg = psi * 180.0 / 3.141592653589793;
        used = counted;

        // Refuse to lock the world frame when the VIO and absolute tracks
        // disagree far beyond the absolute noise: a wrong yaw is worse than
        // staying in the relative frame.
        const double rms_gate = std::max(5.0 * sigma_typ, 3.0);
        if (rms > rms_gate)
        {
            const double now = insworker->Time().sow() + insworker->Time().dsec();
            if (_abs_last_log < 0.0 || now - _abs_last_log > kAlignLogPeriod)
            {
                _abs_last_log = now;
                std::cout << "[ALIGN] fit rejected: rms=" << std::fixed
                    << std::setprecision(3) << rms << " m exceeds gate "
                    << rms_gate << " m (VIO and absolute tracks disagree)"
                    << std::endl;
            }
            return false;
        }

        if (cond > 1e-6)
        {
            std::cout << "[ALIGN] yaw condition: sigma_abs=" << std::fixed
                << std::setprecision(3) << sigma_typ
                << " m, lever=" << cond << " m -> sigma_yaw="
                << (sigma_typ / cond) * 180.0 / 3.141592653589793 << " deg"
                << std::endl;
        }

        return true;
    }

    void initial_alignment::_applyAbsoluteAlignment(const SO3& R, const Triple& t)
    {
        if (_abs_aligned)
            return;
        if (_info()->rover_count <= 0)
            return;

        // Rigidly re-express the whole sliding window in the world frame.
        baseworker._refine_frame_pose(R, t);

        // Keep the VIO history in the same (now world-aligned) frame.
        for (auto& v : _vio_track)
        {
            v.P = R * v.P + t;
            v.R = R * v.R;
            v.V = R * v.V;
        }

        // Push the aligned window back into the INS mechanization, otherwise
        // the very next _set_frame_pose() would insert a node expressed in the
        // pre-alignment frame.  (flag=false => do not override the position.)
        base_posdata::data_pos dummy;
        dummy.pos.setZero();
        if (insworker)
            insworker->_feed_back(dummy, false);

        _abs_aligned = true;

        // The absolute track is not needed any more.
        _abs_track.clear();
    }

    bool initial_alignment::align_process() {

        Flag = NO_MEAS;

        auto try_gnss = [&]() {
            if (UseGnss && gnssworker->_time_valid(insworker->Time()) && gnssworker->load_data())
                Flag = gnssworker->_getPOS(insworker->Time(), posdata, measinfo);
            };
        auto try_uwb = [&]() {
            if (UseUwb && uwbworker->_time_valid(insworker->Time()) && uwbworker->load_data())
                Flag = uwbworker->_getPOS(insworker->Time(), posdata, measinfo);
            };

        bool ok = false;

        if (_isVioFirst() && UseVis) {
            // The pure-VIO initialization runs once.  Re-running it (it re-does
            // the global SFM and re-anchors the visual frame to the INS
            // attitude) would both be wasteful and keep resetting the window
            // while the absolute track is still filling up; from here on the
            // window is simply optimized by _vioRelativeWindowStep().
            if (!_vio_inited)
            {
                if (!visworker[0]->align_vins())
                    return false;

                _vio_inited = true;
                std::cout << "[INIT] VIO_FIRST: pure-VIO initialization done; "
                    "window keeps running relative-only while the absolute "
                    "track accumulates" << std::endl;
            }

            ok = _vio_inited;

            // Keep the VIO history up to date, then extend the absolute track
            // (GNSS or UWB) by every epoch that has become available since the
            // last call.  Both buffers live far longer than the sliding window.
            _snapshotVioTrack();

            if (_abs_src != ABS_ALIGN_NONE)
                _collectAbsoluteTrack();

            if (ok && _abs_src != ABS_ALIGN_NONE && !_abs_aligned)
            {
                SO3 Rwv = SO3::Identity();
                Triple twv = Triple::Zero();
                double psi_deg = 0.0, span = 0.0, cond = 0.0, rms = 0.0;
                int used = 0, rejected = 0;

                if (_estimateAbsoluteAlignment(Rwv, twv, psi_deg, span, cond,
                                               rms, used, rejected))
                {
                    _applyAbsoluteAlignment(Rwv, twv);
                    std::cout << "[ALIGN] VIO_FIRST world frame locked: "
                        << "yaw=" << std::fixed << std::setprecision(3)
                        << psi_deg << " deg"
                        << " samples=" << used
                        << " span=" << std::setprecision(2) << span << " m"
                        << " cond=" << cond << " m"
                        << " rms=" << rms << " m"
                        << " rejected=" << rejected
                        << std::endl;

                    if (UseVis && visworker.find(0) != visworker.end() && visworker[0])
                    {
                        visworker[0]->resetDepth();
                        visworker[0]->initializeDepth();
                    }
                }
                else
                {
                    // Stay in the VIO relative frame (and keep the absolute
                    // factors out of the window) until the absolute track
                    // carries enough horizontal excitation for a yaw.
                    ok = false;
                }
            }
        }

        else if (_isInsFirst()) {

            if (UseIns)
                insworker->_getPOS(posdata);

            if (startenv == START_ENV::OUTDOOR)
            {
                try_gnss();
                if (Flag == NO_MEAS) try_uwb();
            }
            else
            {
                try_uwb();
                if (Flag == NO_MEAS) try_gnss();
            }

            if (Flag != NO_MEAS)
                ok = insworker->align_pva(posdata.pos);
        }

        if (ok) {
            std::cerr << "Alignment finished successfully" << std::endl;
            std::cerr << "TimeStamp: " << insworker->Time().sow() + insworker->Time().dsec() << "\n";
            insworker->_coarse_aligned = true;
            insworker->set_solver_flag(NON_LINEAR);

            if (_isInsFirst() && UseUwb && uwbworker)
                uwbworker->setIndependentMode(true);
        }

        return ok;
    }

#pragma optimize("", on)

    void initial_alignment::merge_init() {

        if (UseGnss && startenv == OUTDOOR)
            insworker->merge_init(gnssworker->get_site_pos(), gnssworker->get_lever());

        if (UseUwb && startenv == INDOOR)
            insworker->merge_init(uwbworker->get_site_pos(), uwbworker->get_lever());
    }
}
