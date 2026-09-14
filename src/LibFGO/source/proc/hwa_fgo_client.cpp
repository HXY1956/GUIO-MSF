#include "hwa_fgo_client.h"
#include <fstream>
using namespace hwa_set;
using namespace hwa_gnss;
using namespace hwa_uwb;
using namespace hwa_vis;
using namespace std;

namespace hwa_fgo {
    // ================================================================
    // fgo_workers : shared workers + estimation primitives
    // ================================================================
    fgo_workers::fgo_workers(std::string site, std::string site_base, base_time _beg, base_time _end,
        std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data)
        : _spdlog(spdlog)
    {
        _ign_type = dynamic_cast<set_ign*>(gset.get())->_ign_type_();
        UseGnss = dynamic_cast<set_ign*>(gset.get())->GNSS() && (_ign_type == IGN_TYPE::IGN_DEFAULT || _ign_type == IGN_TYPE::GUVI_TCI || _ign_type == IGN_TYPE::GVI_TCI || _ign_type == IGN_TYPE::GI_TCI || _ign_type == IGN_TYPE::GI_LCI || _ign_type == IGN_TYPE::GLVI_TCI || _ign_type == IGN_TYPE::GLI_TCI || _ign_type == IGN_TYPE::GULVI_TCI);
        UseUwb = dynamic_cast<set_ign*>(gset.get())->UWB() && (_ign_type == IGN_TYPE::IGN_DEFAULT || _ign_type == IGN_TYPE::UVI_TCI || _ign_type == IGN_TYPE::UI_LCI || _ign_type == IGN_TYPE::UI_TCI || _ign_type == IGN_TYPE::ULI_TCI || _ign_type == IGN_TYPE::ULVI_TCI || _ign_type == IGN_TYPE::GUI_TCI || _ign_type == IGN_TYPE::GUVI_TCI || _ign_type == IGN_TYPE::GULVI_TCI);
        UseVis = dynamic_cast<set_ign*>(gset.get())->VISION() && (_ign_type == IGN_TYPE::IGN_DEFAULT || _ign_type == IGN_TYPE::VIO_TCI || _ign_type == IGN_TYPE::VIO_LCI || _ign_type == IGN_TYPE::UVI_TCI || _ign_type == IGN_TYPE::ULVI_TCI || _ign_type == IGN_TYPE::GVI_TCI || _ign_type == IGN_TYPE::GUVI_TCI || _ign_type == IGN_TYPE::GLVI_TCI || _ign_type == IGN_TYPE::GULVI_TCI);
        UseLidar = dynamic_cast<set_ign*>(gset.get())->LIDAR() && (_ign_type == IGN_TYPE::IGN_DEFAULT || _ign_type == IGN_TYPE::LIO_TCI || _ign_type == IGN_TYPE::LVI_TCI || _ign_type == IGN_TYPE::ULI_TCI || _ign_type == IGN_TYPE::ULVI_TCI || _ign_type == IGN_TYPE::GLVI_TCI || _ign_type == IGN_TYPE::GLI_TCI || _ign_type == IGN_TYPE::GULVI_TCI);
        UseOdo = dynamic_cast<set_ign*>(gset.get())->Odo();
        UseNhc = dynamic_cast<set_ign*>(gset.get())->NHC();
        UseZupt = dynamic_cast<set_ign*>(gset.get())->ZUPT();
        UseHgt = dynamic_cast<set_ign*>(gset.get())->Hgt();

        baseworker = baseprocesser(gset, spdlog, site, _beg, _end);

        margworker = std::make_unique<margprocesser>(baseworker);
        all_workers.push_back(margworker.get());

        if (UseIns) {
            insworker = std::make_unique<insprocesser>(baseworker, data->operator[](base_data::ID_TYPE::IMUDATA));
            all_workers.push_back(insworker.get());
        }

        if (UseUwb) {
            uwbworker = std::make_unique<uwbprocesser>(baseworker, data->operator[](base_data::ID_TYPE::UWBDATA));
            all_workers.push_back(uwbworker.get());
        }

        if (UseLidar) {
            lidarworker = std::make_unique<lidarprocesser>(baseworker, data->operator[](base_data::ID_TYPE::LIDARDATA));
            all_workers.push_back(lidarworker.get());
        }

        if (UseGnss) {
            gnssworker = std::make_unique<gnssprocesser>(baseworker, site, site_base, gset, spdlog, data);
            all_workers.push_back(gnssworker.get());
        }

        if (UseVis)
            for (int i = 0; i < dynamic_cast<set_vis*>(gset.get())->num_of_cam_group(); i++) {
                visworker[i] = std::make_unique<visprocesser>(baseworker, i, data->operator[](base_data::ID_TYPE::CAMDATA));
                all_workers.push_back(visworker[i].get());
            }

        if (UseZupt) {
            zuptworker = std::make_unique<zuptprocesser>(baseworker);
            all_workers.push_back(zuptworker.get());
        }

        if (UseNhc) {
            nhcworker = std::make_unique<nhcprocesser>(baseworker);
            all_workers.push_back(nhcworker.get());
        }

        // A map keyframe has to be stored in the corrected (pose-graph) frame.
        // The pose graph lives here, so the lidar worker gets a query for the
        // 4DoF correction of an epoch: that keeps new entries in sync without
        // re-matching the whole map after every keyframe insertion.
        if (UseLidar && lidarworker && UseVis &&
            visworker.find(0) != visworker.end() && visworker[0])
        {
            visprocesser* vp = visworker[0].get();
            lidarworker->setPoseCorrectionProvider(
                [vp](double t, SO3& dR, Triple& dt) {
                    return vp->getPoseGraphCorrectionAt(t, dR, dt);
                });
        }
    }

    void fgo_workers::_vector_to_double() {
        for (auto worker : all_workers) {
            worker->_fgo_vector_to_double();
        }
    }

    void fgo_workers::_double_to_vector() {
        for (auto worker : all_workers) {
            worker->_fgo_double_to_vector();
        }
    }

    bool fgo_workers::gnssOutlierLoop(bool high_effort) {
        std::pair<string, int>  outlier = make_pair(" ", -1);
        bool converged = false;

        TicToc t_opt;

        do
        {
            _vector_to_double();
            ceres::Problem problem;
            gnssworker->_remove_outlier_sat(outlier);

            for (auto worker : all_workers) {
                if (_factorsEnabled(worker))
                    worker->_addResidualBlocks(problem);
            }

            ceres::Solver::Options options;
            options.minimizer_progress_to_stdout = true;
            options.linear_solver_type = ceres::DENSE_SCHUR;
            options.trust_region_strategy_type =
                high_effort ? ceres::LEVENBERG_MARQUARDT : ceres::DOGLEG;
            options.max_num_iterations = high_effort ? 30 : 5;
            //options.num_threads = std::thread::hardware_concurrency();
            ceres::Solver::Summary summary;
            ceres::Solve(options, &problem, &summary);
            std::cout << summary.BriefReport() << endl;
            converged = summary.termination_type == ceres::CONVERGENCE;

            gnssworker->_posteriori_test(problem);

        } while (gnssworker->_gobs_outlier_detection(outlier) >= 0);

        std::cout << "Optimization SPENT: " << t_opt.toc() << "\n";

        gnssworker->_gnss_amb_resolution();

        return converged;
    }

    bool fgo_workers::solveProblem(bool high_effort) {

        ceres::Problem problem;

        _vector_to_double();

        for (auto worker : all_workers) {
            if (_factorsEnabled(worker))
                worker->_addResidualBlocks(problem);
        }
        TicToc t_opt;
        ceres::Solver::Options options;
        options.minimizer_progress_to_stdout = true;
        options.linear_solver_type = ceres::DENSE_SCHUR;
        options.trust_region_strategy_type =
            high_effort ? ceres::LEVENBERG_MARQUARDT : ceres::DOGLEG;
        //options.max_solver_time_in_seconds = high_effort ? 0.0 : 0.05;
        options.max_num_iterations = high_effort ? 30 : 8;
        //options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
        //options.use_nonmonotonic_steps = false;
        //options.min_trust_region_radius = options.max_trust_region_radius = 1e6;

        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);
        std::cout << summary.BriefReport() << endl;
        std::cout << "Optimization SPENT: " << t_opt.toc() << "\n";

        return summary.termination_type == ceres::CONVERGENCE;
    }

    void fgo_workers::uwbPosteriorOptimization() {
        if (!UseUwb || !uwbworker)
            return;
        if (uwbworker->uwbFactorCount() == 0)
            return;   // nothing to screen in the current window

        const int kMaxScreeningIters = 3;
        for (int iter = 0; iter < kMaxScreeningIters; iter++)
        {
            int changed = uwbworker->uwbPosteriorScreening();
            if (changed == 0)
                break;
            std::cout << "[UWB-POST] re-solving sliding window after "
                << "screening (iter " << iter + 1 << ")" << std::endl;
            solveProblem();
        }
    }

    bool fgo_workers::optimization(bool high_effort) {

        bool converged = false;

        if (UseGnss && gnssworker && gnssworker->is_last_node())
            converged = gnssOutlierLoop(high_effort);
        else
            converged = solveProblem(high_effort);

        uwbPosteriorOptimization();

        _double_to_vector();

        if (UseVis) visworker[0]->updatePoseGraph();

        _syncLidarMapFromPoseGraph();

        return converged;
    }

    void fgo_workers::_syncLidarMapFromPoseGraph(bool force) {
        if (!UseLidar || !lidarworker) return;
        if (!UseVis || visworker.find(0) == visworker.end() || !visworker[0]) return;

        const size_t version = visworker[0]->poseGraphVersion();
        if (!force && version == _lidar_map_pg_version)
            return;
        _lidar_map_pg_version = version;

        std::vector<hwa_pg::PGKeyframePose> pg;
        if (!visworker[0]->getPoseGraphKeyframePoses(pg) || pg.empty())
            return;

        std::vector<hwa_lidar::map_kf_pose> in;
        in.reserve(pg.size());
        for (const hwa_pg::PGKeyframePose& k : pg)
        {
            hwa_lidar::map_kf_pose m;
            m.time = k.time;
            m.R = k.rot;
            m.t = k.pos;
            m.R_raw = k.vio_rot;
            m.t_raw = k.vio_pos;
            in.push_back(m);
        }

        lidarworker->updateMapCorrections(in);
    }

    void fgo_workers::marginalizaiton() {

        margworker->reset();

        for (auto worker : all_workers) {
            if (_factorsEnabled(worker))
                worker->_addMarginInfo();
        }

        margworker->ProcessOneEpoch();
    }

    void fgo_workers::slide_window() {
        // The INS worker is the one that actually shifts the window arrays and
        // it runs before the lidar worker, so hand the pose of the keyframe
        // that is about to leave to the lidar processor first (the global map
        // needs it to place that keyframe's cloud).
        //
        // fgo_info::slide_window() only moves the arrays when the window is
        // exactly full, so the lidar worker is only told to slide in that case.
        const bool window_shifts = _info() &&
            _info()->rover_count == _info()->_window_size;
        if (UseLidar && lidarworker && window_shifts)
            lidarworker->setLeavingKeyframePose(_info()->_Rs[0], _info()->_Ps[0]);

        for (auto worker : all_workers) {
            worker->slide_window();
        }
    }

    void fgo_workers::_feedBack() {
        base_posdata::data_pos _pos;
        _pos.pos = Triple::Zero();
        bool robustflag = false;

        if (UseGnss && gnssworker && gnssworker->is_last_node()) {
            robustflag = gnssworker->_getRobustFixedPosition();
            _pos = gnssworker->get_posdata();
        }

        insworker->_feed_back(_pos, robustflag);
    }

    void fgo_workers::_processMeasTypes()
    {
        for (auto it = _Meas_Type.begin(); it != _Meas_Type.end(); it++)
        {
            switch (*it)
            {
            case GNSS_MEAS:
            {
                TicToc t_gnss;
                irc = gnssworker->ProcessOneEpoch();
                double time = gnssworker->dTime();
                std::cout << std::fixed << std::setprecision(3) << time << " GNSS SPENT: " << t_gnss.toc() << "\n";
                break;
            }
            case UWB_MEAS:
            {
                TicToc t_uwb;
                irc = uwbworker->ProcessOneEpoch();
                double time = uwbworker->dTime();
                std::cout << std::fixed << std::setprecision(3) << time << " UWB SPENT: " << t_uwb.toc() << "\n";
                break;
            }
            case VIS_MEAS:
            {
                TicToc t_vis;
                irc = visworker[0]->ProcessOneEpoch();
                double time = visworker[0]->dTime();
                if (irc == VIS_MEAS)
                    std::cout << std::fixed << std::setprecision(3) << time << "[KEY FRAME] VIS SPENT: " << t_vis.toc() << "\n";
                else
                    std::cout << std::fixed << std::setprecision(3) << time << " VIS SPENT: " << t_vis.toc() << "\n";

                if (irc == VIS_MEAS && UseUwb && uwbworker && _coarse_aligned)
                {
                    int uwb_node = visworker[0]->currentPGNodeIndex();
                    double kf_time = visworker[0]->dTime();
                    uwbworker->alignKeyframeUwb(kf_time, uwb_node);
                }
                break;
            }
            case LIDAR_MEAS:
            {
                TicToc t_lidar;
                // Attach the sweep to the most recent vision keyframe node,
                // exactly like the UWB range factors do.
                int lidar_vis_node = -1;
                double lidar_vis_time = -1.0;
                if (UseVis && visworker.find(0) != visworker.end() && visworker[0])
                {
                    lidar_vis_node = visworker[0]->currentPGNodeIndex();
                    lidar_vis_time = visworker[0]->dTime();
                }
                irc = lidarworker->ProcessOneEpoch(lidar_vis_node, lidar_vis_time);
                double time = lidarworker->dTime();
                std::cout << std::fixed << std::setprecision(3) << time << " LIDAR SPENT: " << t_lidar.toc() << "\n";
                break;
            }
            default:
                break;
            }
        }
    }

    void fgo_workers::write2file() {
        std::string amb = "Float";
        double pdop = 99.0;
        int nsat = 0;
        int nanchor = 0;
        int ratio = 0;
        std::string meas = "INS";
        if (_Meas_Type.size()) meas = meas2str(*_Meas_Type.begin());

        if (UseGnss && meas == "GNSS") {
            std::set<std::string> ambs = gnssworker->ambs_name();
            nsat = ambs.size();
            if (gnssworker->get_amb_state()) amb = "Fixed";
            gnssworker->_prt_ins_kml(insworker->Time());
            pdop = gnssworker->get_pdop();
            ratio = gnssworker->get_amb_state() ? gnssworker->get_ratio() : 0.0;
        }
        if (UseUwb && meas == "UWB") {
            pdop = uwbworker->get_pdop();
            nanchor = uwbworker->get_anchor_number();
        }
        if (pdop > 100 || std::isnan(pdop)) pdop = 99;

        std::ostringstream os;
        insworker->prt_sins(os);

        os << fixed << setprecision(0)
            << " " << setw(10) << meas            // meas
            << " " << setw(5) << nsat     // nsat
            << " " << setw(5) << nanchor
            << fixed << setprecision(2)
            << " " << setw(8) << pdop     // pdop
            << " " << setw(8) << amb
            << setw(10) << ratio;
        os << endl;
        insworker->write_sins(os);
        os.str("");
    }
}

namespace hwa_fgo{
    // ================================================================
    // fgo_client : recursive trajectory estimation only
    // ================================================================
    fgo_client::fgo_client(std::string site, std::string site_base, base_time _beg, base_time _end,
                           std::shared_ptr<set_base> gset, base_log spdlog, base_all_proc* data)
        : initial_alignment(site, site_base, _beg, _end, gset, spdlog, data)
    {
        _control_thread = std::thread(&fgo_client::controlThread, this);
    }

    fgo_client::~fgo_client()
    {
        running = false;
        if (_control_thread.joinable())
            _control_thread.join();
    }

    int fgo_client::ProcessBatchFB()
    {
        TicToc t_total;

        // Everything initialization-related (worker init, time
        // synchronization, coarse alignment and the INS_FIRST absolute-window
        // refinement) is finished here, before the tracking loop starts.
        if (!this->initializeSystem())
        {
            if (!running.load())
                std::cout << "[INIT] initialization interrupted, processing "
                             "aborted" << std::endl;
            else if (_spdlog)
                SPDLOG_LOGGER_INFO(_spdlog, "gipn_client", "init failed");
            return -1;
        }

        std::cout << "[TRACK] initialization complete; starting trajectory "
                     "estimation loop" << std::endl;

        while (running.load())
        {
            if (insworker->Time() > insworker->_end())
                break;

            insworker->load_data();
            insworker->ProcessOneEpoch();

            this->_getMeas();
            this->_processMeasTypes();

            if (!_Meas_Type.empty() && new_node() && _time_to_margin()) {

                TicToc t_opt;
                this->optimization(false);
                this->marginalizaiton();
                this->slide_window();
                this->_feedBack();
                this->reset();
                this->write2file();
                std::cout << "Total SPENT: " << t_opt.toc() << "\n";
            }

            if (_Meas_Type.size()) {

                if (UseGnss)
                    gnssworker->_prt_port(insworker->Time());

                insworker->UpdateViewer();

                // Incremental lidar global-map preview: the lidar worker queues
                // every '_map_display_period'-th map keyframe, here it is handed
                // to the viewer (which colours it by height).
                if (UseLidar && lidarworker)
                {
                    std::vector<Triple> map_cloud;
                    if (lidarworker->takeMapDisplayCloud(map_cloud))
                        insworker->UpdateLidarMapView(map_cloud);
                }

                if (UseVis)
                {
                    std::vector<Eigen::Vector3d> pg_pos;
                    std::vector<std::pair<int, int>> pg_loops;
                    visworker[0]->getPoseGraphPath(pg_pos, pg_loops);
                    insworker->UpdatePoseGraphView(pg_pos, pg_loops);
                }

                double percent = insworker->Time().diff(insworker->_beg()) / insworker->_end().diff(insworker->_beg()) * 100.0;
                cerr << "\r" << insworker->Time().str_ymdhms("Processing Epoch: ") << " Meas = " << meas2str(*_Meas_Type.begin()) << fixed << setprecision(1) << setw(6) << percent << "%";
            }
        }

        std::cout << "Total SPENT: " << t_total.toc() << "\n";

        this->writePoseGraphFinalFile();
        this->writeLidarMapFinalFile();

        return 1;
    }

    void fgo_client::writeLidarMapFinalFile()
    {
        if (!UseLidar || !lidarworker)
            return;
        if (lidarworker->mapKeyframeCount() == 0)
        {
            std::cout << "[MAP] no lidar keyframes were accumulated" << std::endl;
            return;
        }

        // writePoseGraphFinalFile() already drained and stopped the pose-graph
        // worker, so its final optimized poses are available here.  Re-merge
        // the map with them before writing, otherwise a late loop closure would
        // be missing from the output.
        _syncLidarMapFromPoseGraph(true);

        std::cout << "[MAP] finalizing global map: " << lidarworker->mapKeyframeCount()
                  << " keyframes, " << lidarworker->mapPointCount()
                  << " points, " << (lidarworker->mapCorrected() ? "corrected" : "raw")
                  << std::endl;

        lidarworker->saveGlobalMap(lidarworker->globalMapOutputPath());
    }

    void fgo_client::writePoseGraphFinalFile() {
        if (!UseVis || visworker.find(0) == visworker.end() || !visworker[0])
            return;

        if (!visworker[0]->loop_closure(0))
            return;

        std::vector<std::pair<double, Eigen::Vector3d>> rows;
        if (!visworker[0]->getPoseGraphFinalTrajectory(rows) || rows.empty())
            return;

        // Derive the pose-graph output file from the INS (.ins) trajectory
        // file: "<ins file without .ins>.pg" in the same directory.
        std::string pg_path = "pose_graph_result.pg";
        std::string ins_path = insworker ? insworker->output_ins_path() : std::string();
        if (!ins_path.empty()) {
            if (ins_path.size() > 4 && ins_path.compare(ins_path.size() - 4, 4, ".ins") == 0)
                pg_path = ins_path.substr(0, ins_path.size() - 4) + ".pg";
            else
                pg_path = ins_path + ".pg";
        }

        std::ofstream ofs(pg_path);
        if (!ofs.is_open()) {
            std::cerr << "[PG] cannot open pose-graph result file: " << pg_path << std::endl;
            return;
        }

        // Same column format as ins_obj::prt_sins (fixed width 18), but only
        // time + XYZ (ECEF) are written. Time keeps its fractional part so the
        // sub-second keyframes are distinguishable.
        ofs << std::fixed;
        for (const auto& r : rows) {
            ofs << std::setprecision(4) << std::setw(18) << r.first
                << std::setprecision(3)
                << std::setw(18) << r.second(0)
                << std::setw(18) << r.second(1)
                << std::setw(18) << r.second(2)
                << "\n";
        }
        ofs.close();

        std::cout << "[PG] pose-graph final result written: " << pg_path
                  << " (" << rows.size() << " keyframes)" << std::endl;
    }

    void fgo_client::controlThread()
    {
        std::string cmd;

        while (running.load())
        {
            std::cout << "\n[Control] Enter 'stop' to stop processing: ";

            if (!(std::cin >> cmd))
                break;

            if (cmd == "stop")
            {
                std::cout << "[Control] Stop requested.\n";
                running.store(false);
                break;
            }
        }
    }
}
