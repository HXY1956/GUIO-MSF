#include "hwa_fgo_client.h"
#include "hwa_base_posetrans.h"   // base_att_trans::m2att for the .pg attitude
#include <cstdlib>                // std::getenv for the A/B switches below
#include <fstream>
#include <iomanip>
using namespace hwa_set;
using namespace hwa_gnss;
using namespace hwa_uwb;
using namespace hwa_vis;
using namespace std;

namespace hwa_fgo {
    namespace {
        inline bool solverProducedSolution(const ceres::Solver::Summary& s)
        {
            return s.termination_type != ceres::FAILURE &&
                   s.termination_type != ceres::USER_FAILURE;
        }

        const int kCeresSolveThreads = 4;
        const bool kAlsoRaiseGlobalBlasThreads = true;

#if defined(EIGEN_USE_BLAS)
        extern "C" int  openblas_get_num_threads(void);
        extern "C" void openblas_set_num_threads(int);
#endif

        struct scoped_solve_threads {
            int eigen_threads_before;
#if defined(EIGEN_USE_BLAS)
            int blas_threads_before;
#endif
            explicit scoped_solve_threads(int n) {
                if (!kAlsoRaiseGlobalBlasThreads) return;
                eigen_threads_before = Eigen::nbThreads();
                Eigen::setNbThreads(n);
#if defined(EIGEN_USE_BLAS)
                blas_threads_before = openblas_get_num_threads();
                openblas_set_num_threads(n);
#endif
            }
            ~scoped_solve_threads() {
                if (!kAlsoRaiseGlobalBlasThreads) return;
                Eigen::setNbThreads(eigen_threads_before);
#if defined(EIGEN_USE_BLAS)
                openblas_set_num_threads(blas_threads_before);
#endif
            }
        };

        inline void reportSolveCost(const ceres::Solver::Summary& s, int threads_given)
        {
            std::cout << "[FGO][solve] jac=" << int(1000.0 * s.jacobian_evaluation_time_in_seconds)
                << " lin=" << int(1000.0 * s.linear_solver_time_in_seconds)
                << " res=" << int(1000.0 * s.residual_evaluation_time_in_seconds)
                << " ms | threads=" << threads_given << "/" << s.num_threads_used
                << " (lin " << s.num_linear_solver_threads_used << ")"
                << " | params=" << s.num_parameters << " residuals=" << s.num_residuals
                << " | iters=" << s.iterations.size() << std::endl;
        }
    }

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
        baseworker.info()->_vins_gauge_enabled = UseVis && !UseUwb && !UseGnss;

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

        margworker = std::make_unique<margprocesser>(baseworker);
        all_workers.push_back(margworker.get());

        if (UseLidar && lidarworker && UseVis &&
            visworker.find(0) != visworker.end() && visworker[0])
        {
            visprocesser* vp = visworker[0].get();
            lidarworker->setPoseCorrectionProvider(
                [vp](double t, SO3& dR, Triple& dt) {
                    return vp->getPoseGraphCorrectionAt(t, dR, dt);
                });
        }

        if (UseVis && visworker.find(0) != visworker.end() && visworker[0])
        {
            visworker[0]->setAbsolutePositionProvider(
                [this](double t, Eigen::Vector3d& pos, double& sigma) {
                    return _sampleAbsolutePosition(t, pos, sigma);
                });
        }
    }

    bool fgo_workers::_sampleAbsolutePosition(double t, Eigen::Vector3d& pos,
                                             double& sigma)
    {
        if (_abs_src_for_factors == ABS_ALIGN_NONE || !insworker)
            return false;

        const base_time target(insworker->Time().gwk(), t);
        Triple p;
        double epoch = 0.0;
        bool ok = false;

        if (_abs_src_for_factors == ABS_ALIGN_UWB && UseUwb && uwbworker)
            ok = uwbworker->sampleAbsPosition(target, p, sigma, epoch);
        else if (_abs_src_for_factors == ABS_ALIGN_GNSS && UseGnss && gnssworker)
            ok = gnssworker->sampleAbsPosition(target, p, sigma, epoch);

        if (!ok)
            return false;

        pos = p;
        return true;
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
            options.minimizer_progress_to_stdout = false;
            options.linear_solver_type = ceres::DENSE_SCHUR;
            options.trust_region_strategy_type =
                high_effort ? ceres::LEVENBERG_MARQUARDT : ceres::DOGLEG;
            options.max_num_iterations = high_effort ? 30 : 8;
            //options.num_threads = kCeresSolveThreads;   // scoped, see above
            ceres::Solver::Summary summary;
            {
                //scoped_solve_threads solve_threads(kCeresSolveThreads);
                ceres::Solve(options, &problem, &summary);
            }
            reportSolveCost(summary, options.num_threads);
            std::cout << summary.BriefReport() << endl;
            std::cout << "Termination: " << summary.message << endl;
            converged = solverProducedSolution(summary);

            gnssworker->_posteriori_test(problem);

        } while (gnssworker->_gobs_outlier_detection(outlier) >= 0);

        std::cout << "Optimization SPENT: " << t_opt.toc() << "\n";

        gnssworker->_gnss_amb_resolution();

        return converged;
    }

    bool fgo_workers::solveProblem(bool high_effort) {

        ceres::Problem problem;

        _vector_to_double();

        int lidar_diag_solve = -1;
        if (UseLidar && lidarworker && hwa_fgo::lidar_debug_enabled())
            lidar_diag_solve = lidarworker->beginOptimizationDiagnostics();

        const bool detailed_factor_cost =
            lidar_diag_solve >= 0 && lidarworker->diagnosticLevel() >= 2;
        auto workerLabel = [&](baseprocesser* worker) -> std::string
        {
            if (insworker && worker == insworker.get())
                return "IMU";
            if (margworker && worker == margworker.get())
                return "MARG";
            if (lidarworker && worker == lidarworker.get())
                return "LIDAR";
            if (gnssworker && worker == gnssworker.get())
                return "GNSS";
            if (uwbworker && worker == uwbworker.get())
                return "UWB";
            if (trackworker && worker == trackworker.get())
                return "TRACK";
            if (zuptworker && worker == zuptworker.get())
                return "ZUPT";
            if (nhcworker && worker == nhcworker.get())
                return "NHC";
            for (const auto& item : visworker)
                if (item.second && worker == item.second.get())
                    return "VIS" + std::to_string(item.first);
            return sensor_node2str(worker->_get_node_type());
        };
        auto problemCost = [&problem](double& cost) -> bool
        {
            ceres::Problem::EvaluateOptions eval_options;
            std::vector<double> residuals;
            return problem.Evaluate(
                eval_options, &cost, &residuals, NULL, NULL);
        };
        for (auto worker : all_workers) {
            if (_factorsEnabled(worker))
            {
                double before_cost = -1.0;
                if (detailed_factor_cost)
                    problemCost(before_cost);
                worker->_addResidualBlocks(problem);
                if (detailed_factor_cost)
                {
                    double after_cost = -1.0;
                    if (before_cost >= 0.0 &&
                        problemCost(after_cost))
                    {
                        std::cout << "[FGO][DIAG][factor_cost] solve="
                                  << lidar_diag_solve << " worker="
                                  << workerLabel(worker)
                                  << " cumulative_cost=" << std::scientific
                                  << std::setprecision(8) << after_cost
                                  << " incremental_cost="
                                  << (after_cost - before_cost)
                                  << std::endl;
                    }
                }
            }
        }

        if (lidar_diag_solve >= 0)
        {
            ceres::Problem::EvaluateOptions eval_options;
            double cost = -1.0;
            std::vector<double> residuals;
            if (problem.Evaluate(eval_options, &cost, &residuals, NULL, NULL))
            {
                std::cout << "[FGO][DIAG][problem] solve="
                          << lidar_diag_solve << " stage=pre cost="
                          << std::scientific << std::setprecision(8) << cost
                          << " residual_n=" << residuals.size()
                          << std::endl;
            }
        }
        TicToc t_opt;
        ceres::Solver::Options options;

        options.minimizer_progress_to_stdout = true;
        options.linear_solver_type = ceres::DENSE_SCHUR;
        options.trust_region_strategy_type =
            high_effort ? ceres::LEVENBERG_MARQUARDT : ceres::DOGLEG;

        // options.max_num_iterations = high_effort ? 30 : 8;
        //options.num_threads = kCeresSolveThreads;
        double solver_time_limit = 0.04;
        if (UseLidar && lidarworker)
            solver_time_limit = lidarworker->solverTimeLimit();
        if(_info()->_margin_flag == fgo_info::MARGIN_OLD)
            options.max_solver_time_in_seconds = solver_time_limit * 4.0 / 5.0;
        else
            options.max_solver_time_in_seconds = solver_time_limit;


        if(!_info()->_local_window)
            options.parameter_tolerance = 1e-12;

        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);

        if (UseLidar && lidarworker)
            lidarworker->recordOptimizationSummary(
                summary, solverProducedSolution(summary));

        if (lidar_diag_solve >= 0)
        {
            ceres::Problem::EvaluateOptions eval_options;
            double cost = -1.0;
            std::vector<double> residuals;
            if (problem.Evaluate(eval_options, &cost, &residuals, NULL, NULL))
            {
                std::cout << "[FGO][DIAG][problem] solve="
                          << lidar_diag_solve << " stage=post cost="
                          << std::scientific << std::setprecision(8) << cost
                          << " residual_n=" << residuals.size()
                          << std::endl;
            }
            lidarworker->endOptimizationDiagnostics(
                summary, solverProducedSolution(summary));
        }

        std::cout << summary.BriefReport() << endl;
        std::cout << "Optimization SPENT: " << t_opt.toc() << "\n";
        reportSolveCost(summary, options.num_threads);

        return solverProducedSolution(summary);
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

        if (UseGnss && gnssworker->is_last_node())
            converged = gnssOutlierLoop(high_effort);
        else
            converged = solveProblem(high_effort);

        uwbPosteriorOptimization();

        _double_to_vector();

        if (UseVis && _fine_aligned) {
            visworker[0]->updatePoseGraph();
            _syncLidarMapFromPoseGraph();
            _updateVisualFeatureMapView();
        }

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

        const size_t changed = lidarworker->updateMapCorrections(in);

        if (changed > 0 && insworker)
        {
            const double now = insworker->Time().sow() + insworker->Time().dsec();
            if (_lidar_map_display_t < 0.0 || (now - _lidar_map_display_t) > 1.0)
            {
                _lidar_map_display_t = now;
                lidarworker->requestMapDisplayRefresh();
            }
        }
    }

    void fgo_workers::_updateVisualFeatureMapView()
    {
        if (!UseVis || visworker.find(0) == visworker.end() || !visworker[0] || !insworker)
            return;

        std::vector<std::pair<double, Eigen::Vector3d>> live;
        std::vector<std::pair<double, Eigen::Vector3d>> all;
        bool replace = false;
        visworker[0]->collectVisualFeatureMap(live, all, replace);

        if (replace)
            insworker->ReplaceVisualFeatureMapView(all);
        else if (!live.empty())
            insworker->UpdateVisualFeatureMapView(live);

        static long vis_map_view_tick = 0;
        if (++vis_map_view_tick % 100 == 0)
        {
            std::cout << "[VIS][view] visual feature map: window=" << live.size();
            if (replace)
                std::cout << " (full re-send after pose-graph correction: "
                          << all.size() << " landmarks)";
            std::cout << std::endl;
        }
    }

    bool fgo_workers::marginalizaiton() {

        margworker->reset();

        _vector_to_double();

        for (auto worker : all_workers) {
            if (_factorsEnabled(worker))
                worker->_addMarginInfo();
        }

        margworker->ProcessOneEpoch();

        return 1;
    }

    void fgo_workers::slide_window() {
        for (auto worker : all_workers) {
            worker->slide_window();
        }
    }

    void fgo_workers::feed_back() {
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
                irc = lidarworker->ProcessOneEpoch();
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

        if (!this->initializeSystem())
        {
            if (!running.load())
                std::cout << "[INIT] initialization interrupted, processing "
                             "aborted" << std::endl;
            else if (_spdlog)
                SPDLOG_LOGGER_INFO(_spdlog, "gipn_client", "init failed");
            return -1;
        }

        std::cout << "[TRACK] initialization complete; starting trajectory estimation loop" << std::endl;

        while (running.load())
        {
            if (insworker->Time() > insworker->_end())
                break;

            insworker->load_data();
            insworker->ProcessOneEpoch();

            _getMeas();
            _processMeasTypes();

            if (!_Meas_Type.empty() && _time_to_margin()) {

                TicToc t_opt;
                optimization();
                marginalizaiton();
                slide_window();
                feed_back();
                write2file();
                std::cout << "Total SPENT: " << t_opt.toc() << "\n";
            }

            if (!_Meas_Type.empty()) {

                if (UseGnss)
                    gnssworker->_prt_port(insworker->Time());

                if (UseVis)
                {
                    std::vector<Eigen::Vector3d> pg_pos;
                    std::vector<std::pair<int, int>> pg_loops;
                    visworker[0]->getPoseGraphPath(pg_pos, pg_loops);
                    insworker->UpdatePoseGraphView(pg_pos, pg_loops);
                }
                insworker->UpdateViewer();

                if (UseLidar && lidarworker)
                {
                    std::vector<Triple> map_cloud;
                    bool replace = false;
                    if (lidarworker->takeMapDisplayCloud(map_cloud, replace))
                    {
                        if (replace)
                        {
                            insworker->ReplaceLidarMapView(map_cloud);
                        }
                        else
                        {
                            insworker->UpdateLidarMapView(map_cloud);
                        }
                    }
                }

                double percent = insworker->Time().diff(insworker->_beg()) / insworker->_end().diff(insworker->_beg()) * 100.0;
                cerr << "\r" << insworker->Time().str_ymdhms("Processing Epoch: ") << " Meas = " << meas2str(*_Meas_Type.begin()) << fixed << setprecision(1) << setw(6) << percent << "%";
            }
        }

        std::cout << "Total SPENT: " << t_total.toc() << "\n";

        this->writePoseGraphFinalFile();
        this->writeLidarMapFinalFile();
        running.store(false);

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

        std::vector<hwa_pg::PGKeyframePose> poses;
        if (!visworker[0]->getPoseGraphFinalPoses(poses) || poses.empty())
            return;

        Eigen::Matrix3d C_e2l = Eigen::Matrix3d::Identity();
        Eigen::Vector3d p0 = Eigen::Vector3d::Zero();
        const bool have_frame = visworker[0]->getPoseGraphLocalFrame(C_e2l, p0);
        if (!have_frame)
            std::cout << "[PG][WARN] local frame not initialised: .pg attitude "
                         "columns are written as 0" << std::endl;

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

        ofs << std::fixed;
        for (const auto& kf : poses) {
            ofs << std::setprecision(3) << std::setw(18) << kf.time
                << std::setw(18) << kf.pos(0)
                << std::setw(18) << kf.pos(1)
                << std::setw(18) << kf.pos(2);

            ofs << std::setprecision(3)
                << std::setw(10) << 0.0
                << std::setw(10) << 0.0
                << std::setw(10) << 0.0;

            double att_p = 0.0, att_r = 0.0, att_y = 0.0;
            if (have_frame) {
                const Eigen::Matrix3d Cnb = C_e2l * kf.rot;      // n <- b
                const Triple att = hwa_base::base_att_trans::m2att(Cnb);
                att_p = att(0) / glv.deg;
                att_r = att(1) / glv.deg;
                att_y = att(2) / glv.deg;
                // att_y = -att(2) / glv.deg;
            }
            ofs << std::setprecision(4)
                << std::setw(10) << att_p
                << std::setw(10) << att_r
                << std::setw(10) << att_y
                << "\n";
        }
        ofs.close();

        std::cout << "[PG] pose-graph final result written: " << pg_path
                  << " (" << poses.size() << " keyframes, attitude "
                  << (have_frame ? "on" : "OFF") << ")" << std::endl;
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
