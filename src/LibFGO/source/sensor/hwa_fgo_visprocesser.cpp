// DBoW2 / boost headers must be processed before windows.h
#include "hwa_pg_posegraph.h"
#include "hwa_fgo_visprocesser.h"
#include "hwa_set_ign.h"
#include "hwa_base_globaltrans.h"

using namespace std;

std::ofstream feature_number_file;

namespace hwa_fgo {
    namespace {
        bool sensorConfigHasAbsolutePos(hwa_set::set_base* gset)
        {
            hwa_set::set_ign* ign = dynamic_cast<hwa_set::set_ign*>(gset);
            if (!ign) return false;
            const hwa_ins::IGN_TYPE t = ign->_ign_type_();
            const bool gnss = ign->GNSS() &&
                (t == hwa_ins::IGN_TYPE::IGN_DEFAULT ||
                 t == hwa_ins::IGN_TYPE::GUVI_TCI ||
                 t == hwa_ins::IGN_TYPE::GVI_TCI ||
                 t == hwa_ins::IGN_TYPE::GI_TCI ||
                 t == hwa_ins::IGN_TYPE::GI_LCI ||
                 t == hwa_ins::IGN_TYPE::GLVI_TCI ||
                 t == hwa_ins::IGN_TYPE::GLI_TCI ||
                 t == hwa_ins::IGN_TYPE::GULVI_TCI);
            const bool uwb = ign->UWB() &&
                (t == hwa_ins::IGN_TYPE::IGN_DEFAULT ||
                 t == hwa_ins::IGN_TYPE::UVI_TCI ||
                 t == hwa_ins::IGN_TYPE::UI_LCI ||
                 t == hwa_ins::IGN_TYPE::UI_TCI ||
                 t == hwa_ins::IGN_TYPE::ULI_TCI ||
                 t == hwa_ins::IGN_TYPE::ULVI_TCI ||
                 t == hwa_ins::IGN_TYPE::GUI_TCI ||
                 t == hwa_ins::IGN_TYPE::GUVI_TCI ||
                 t == hwa_ins::IGN_TYPE::GULVI_TCI);
            return gnss || uwb;
        }

        Eigen::Matrix3d ecefLocalUpFrameVis(const Eigen::Vector3d& pos_ecef)
        {
            return hwa_base::Cen(hwa_base::Cart2Geod(pos_ecef, false));
        }

        double normalizeAngleRad(double a)
        {
            while (a > 3.141592653589793) a -= 2.0 * 3.141592653589793;
            while (a < -3.141592653589793) a += 2.0 * 3.141592653589793;
            return a;
        }
    }

    visprocesser::visprocesser(const baseprocesser& B, int ID, base_data* data) : baseprocesser(B, VIS_NODE), cam_group_id(ID),
        vis_base(_gset.get(), ID), imgdata(dynamic_cast<vis_data*>(data)){
        _ensureBiasStorageCapacity();
        beg.from_secs(dynamic_cast<set_vis*>(_gset.get())->start(cam_group_id));
        end.from_secs(dynamic_cast<set_vis*>(_gset.get())->end(cam_group_id));
        ric[0] = R_cam0_imu;
        tic[0] = t_cam0_imu;
        if (NUM_OF_CAM > 1) {
            ric[1] = R_cam0_imu * R_cam0_cam1.transpose();
            tic[1] = t_cam0_imu - ric[1] * t_cam0_cam1;
        }
        _fgo_info->_para_td[0][0] = 0.0;
		double FOCAL_LENGTH = dynamic_cast<set_vis*>(_gset.get())->cam0_intrinsics(cam_group_id)[0];
        ProjectionFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        ProjectionTdFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        ProjectionRightFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        TimeStamp = beg;

        std::filesystem::path save_dir = std::filesystem::current_path() / "tracked_image";
        std::filesystem::create_directories(save_dir);

        for (const auto& entry : std::filesystem::directory_iterator(save_dir)) {
            std::filesystem::remove_all(entry.path());
        }

        _init_posegraph();

        make_dir("output\\feature.txt");
        std::ofstream("output\\feature.txt", std::ios::out | std::ios::trunc);
        feature_number_file.open("output\\feature.txt", std::ios::app);
    };

    visprocesser::visprocesser(std::shared_ptr<set_base> gset, std::string site, int ID, base_log spdlog, base_data* data, base_time _beg, base_time _end) : baseprocesser(gset, spdlog, site, VIS_NODE, _beg, _end),
        cam_group_id(ID), vis_base(gset.get(), ID), imgdata(dynamic_cast<vis_data*>(data))
    {
        _ensureBiasStorageCapacity();
        beg.from_secs(dynamic_cast<set_vis*>(_gset.get())->start(cam_group_id));
        end.from_secs(dynamic_cast<set_vis*>(_gset.get())->end(cam_group_id));
        ric[0] = R_cam0_imu;
        tic[0] = t_cam0_imu;
        if (NUM_OF_CAM > 1) {
            ric[1] = R_cam0_imu * R_cam0_cam1.transpose();
            tic[1] = t_cam0_imu - ric[1] * t_cam0_cam1;
        }
        _fgo_info->_para_td[0][0] = 0.0;
        double FOCAL_LENGTH = dynamic_cast<set_vis*>(_gset.get())->cam0_intrinsics(cam_group_id)[0];
        ProjectionFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        ProjectionTdFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        ProjectionRightFactor::sqrt_info = FOCAL_LENGTH / _fgo_info->_pixel_error * Eigen::Matrix2d::Identity();
        TimeStamp = beg;

        std::filesystem::path save_dir = std::filesystem::current_path() / "tracked_image";
        std::filesystem::create_directories(save_dir);

        for (const auto& entry : std::filesystem::directory_iterator(save_dir)) {
            std::filesystem::remove_all(entry.path());
        }

        _init_posegraph();

        make_dir("output\\feature.txt");
        std::ofstream("output\\feature.txt", std::ios::out | std::ios::trunc);
        feature_number_file.open("output\\feature.txt", std::ios::app);
    };

    void visprocesser::_ensureBiasStorageCapacity()
    {
        const size_t required = static_cast<size_t>(
            std::max(_fgo_info->_window_size, 1));
        if (Bgs.size() >= required && Bas.size() >= required)
            return;

        std::cout << "[VIS][WARN] camera bias storage (max_cam_state_size="
                  << Bgs.size() << ") is smaller than FGO window_size="
                  << required << "; resizing" << std::endl;
        Bgs.resize(required, Triple::Zero());
        Bas.resize(required, Triple::Zero());
    }

    void visprocesser::_init_extrinsic_prior()
    {
        _ex_prior_enabled = false;

        if (!imgproc || !imgproc->estimate_extrinsic)
            return;

        _ex_prior_rot = Eigen::Quaterniond(ric[0].matrix());
        _ex_prior_rot.normalize();
        _ex_prior_t = tic[0];

        const Triple rot_var_deg2 = imgproc->initial_cam_extrinsic_rotation_cov;
        const Triple tra_var_m2 = imgproc->initial_cam_extrinsic_translation_cov;
        const double deg2rad = 3.14159265358979323846 / 180.0;

        for (int i = 0; i < 3; i++)
        {
            double sr = std::sqrt(std::fabs(rot_var_deg2(i))) * deg2rad;
            double st = std::sqrt(std::fabs(tra_var_m2(i)));
            if (!std::isfinite(sr) || sr < 1e-9) sr = 1e-9;
            if (!std::isfinite(st) || st < 1e-9) st = 1e-9;
            _ex_prior_sigma_rot(i) = sr;
            _ex_prior_sigma_t(i) = st;
        }

        _ex_prior_enabled = true;

        std::cout << "[VIS][extprior] camera-IMU extrinsic prior ON (anchor = the"
            " configured extrinsic): sigma_rot=("
            << _ex_prior_sigma_rot(0) << ", " << _ex_prior_sigma_rot(1) << ", "
            << _ex_prior_sigma_rot(2) << ") rad, sigma_t=("
            << _ex_prior_sigma_t(0) << ", " << _ex_prior_sigma_t(1) << ", "
            << _ex_prior_sigma_t(2) << ") m  [from initial_extrinsic_rotation_cov"
            " deg^2 / initial_extrinsic_translation_cov m^2]" << std::endl;
    }

    void visprocesser::_init_posegraph()
    {
        std::cout << "[PG][relo] feedback baseline: VINS-Mono relative loop "
                     "pose (PG updates its own drift)" << std::endl;

        set_vis* vis_set = dynamic_cast<set_vis*>(_gset.get());
        const bool abs_active = sensorConfigHasAbsolutePos(_gset.get());
        _loop_closure_enabled = vis_set->loop_closure(cam_group_id) && !abs_active;
        _fast_relocalization = vis_set->fast_relocalization(cam_group_id);
        const int min_loop_num = vis_set->min_loop_num(cam_group_id);

		auto img_proc_ptr = imgproc.get();

        posegraph_ = std::make_unique<hwa_pg::PGPoseGraph>();
        posegraph_->setLoopClosureEnabled(_loop_closure_enabled);
        posegraph_->setMinLoopNum(min_loop_num);
        posegraph_->setFastRelocalization(_fast_relocalization);
        posegraph_->setKeyframeThinning(10, 0.0, 0.0);
        posegraph_->setCamera(R_cam0_imu, t_cam0_imu,
                              cam0_intrinsics, img_proc_ptr->cam0_distortion_coeffs, distortion2str(img_proc_ptr->cam0_distortion_model));
        if (_loop_closure_enabled)
            posegraph_->setVocabularyPath(vis_set->vocabulary(cam_group_id));
        posegraph_->setBriefPattern(vis_set->brief_pattern(cam_group_id));
        std::cout << "[PG] visworker pose graph thread ON (loop closure "
                  << (_loop_closure_enabled ? "ON" : "OFF")
                  << ", fast_relocalization "
                  << (_fast_relocalization ? "ON" : "OFF")
                  << ", min_loop_num " << min_loop_num
                  << (abs_active ? ", disabled by GNSS/UWB" : "") << ")" << std::endl;

        _init_extrinsic_prior();
    }

    visprocesser::~visprocesser() {
        if (TimeCostDebugOutFile.is_open()) TimeCostDebugOutFile.close();
        if (feature_number_file.is_open()) feature_number_file.close();
    };

    std::string camstate_id2str(const hwa_vis::CamStateIDType& id)
    {
        return std::to_string(id);
    }

    bool visprocesser::_time_valid(base_time inst) {
        double dtime;
        double insdtime = inst.sow() + inst.dsec();
        if (imgdata->load(insdtime, dtime, get_curr_imgpath(), _shm->delay, dt_cam0_imu)) {
            TimeStamp = base_time(TimeStamp.gwk(), dtime);
            return true;
        }
            
        return false;
    }

    bool visprocesser::load_data() {
        if (imgdata == nullptr) return false;
        double img_t = TimeStamp.sow() + TimeStamp.dsec();
        try {
            switch (processer) {
            case CPU: {
                auto iter_cpu = dynamic_cast<vis_imgproc<cv::Mat>*>(imgproc.get());
                if (!stereo) {
                    iter_cpu->imageGroup.first = img_t;
                    iter_cpu->imageGroup.second.first = cv::imread(get_curr_imgpath().img0_path, 0);
                }
                else {
                    iter_cpu->imageGroup.first = img_t;
                    iter_cpu->imageGroup.second.first = cv::imread(get_curr_imgpath().img0_path, 0);
                    iter_cpu->imageGroup.second.second = cv::imread(get_curr_imgpath().img1_path, 0);
                }
                break;
            }

            case GPU: {
#ifdef VIS_WITH_CUDA
                auto iter_gpu = dynamic_cast<vis_imgproc<cv::cuda::GpuMat>*>(imgproc.get());
                if (!stereo) {
                    iter_gpu->imageGroup.first = img_t;
                    iter_gpu->imageGroup.second.first.upload(cv::imread(get_curr_imgpath().img0_path, 0));
                }
                else {
                    iter_gpu->imageGroup.first = img_t;
                    iter_gpu->imageGroup.second.first.upload(cv::imread(get_curr_imgpath().img0_path, 0));
                    iter_gpu->imageGroup.second.second.upload(cv::imread(get_curr_imgpath().img1_path, 0));
                }
#else
                // VIS_WITH_CUDA unset: vis_base already substituted the CPU
                // front-end, so the image buffers are cv::Mat.
                auto iter_cpu = dynamic_cast<vis_imgproc<cv::Mat>*>(imgproc.get());
                if (!stereo) {
                    iter_cpu->imageGroup.first = img_t;
                    iter_cpu->imageGroup.second.first = cv::imread(get_curr_imgpath().img0_path, 0);
                }
                else {
                    iter_cpu->imageGroup.first = img_t;
                    iter_cpu->imageGroup.second.first = cv::imread(get_curr_imgpath().img0_path, 0);
                    iter_cpu->imageGroup.second.second = cv::imread(get_curr_imgpath().img1_path, 0);
                }
#endif
                break;
            }
            }
        }
        catch(...) {
			std::cerr << "Error loading image at time: " << img_t << std::endl;
            return false;
        }
        return true;
	}

    void visprocesser::load_imuobs() {
        imgproc->load_imuobs(_shm->t, _sins->_wm, _sins->_vm, _shm->ts);
    }

    bool visprocesser::addFeatureObservations()
    {
        int curr_feature_num = map_server.size();
        int tracked_feature_num = 0;

        for (const auto& feature : _pointcloud.features)
        {
            if (map_server.find(feature.id) == map_server.end())
            {
                hwa_vis::FeatureIDType feature_id = feature.id;
                map_server[feature.id] = hwa_vis::vis_feature(feature.id);
                map_server[feature.id].start_frame_id = cam_state_id;
                if (stereo)
                {
                    map_server[feature.id].observations[cam_state_id].position =
                        Eigen::Vector4d(feature.cam0_point.x, feature.cam0_point.y,
                            feature.cam1_point.x, feature.cam1_point.y);
                }
                else
                {
                    map_server[feature.id].observations[cam_state_id].position =
                        Eigen::Vector4d(feature.cam0_point.x, feature.cam0_point.y,
                            0.0, 0.0);
                }

                if (usingstereorecity && stereo)
                    map_server[feature.id].initial_depth = feature.depth;

                if (isKeyFrame)
                    map_server[feature.id].is_KeyFrame = true;

                map_server[feature.id].start_frame = _node_index().back();
                map_server[feature.id].frame_size++;
            }
            else
            {
                if (stereo)
                {
                    map_server[feature.id].observations[cam_state_id].position =
                        Eigen::Vector4d(feature.cam0_point.x, feature.cam0_point.y,
                            feature.cam1_point.x, feature.cam1_point.y);
                }
                else
                {
                    map_server[feature.id].observations[cam_state_id].position =
                        Eigen::Vector4d(feature.cam0_point.x, feature.cam0_point.y,
                            0.0, 0.0);
                }
                ++tracked_feature_num;
                map_server[feature.id].frame_size++;
            }

            map_server[feature.id].observations[cam_state_id].cur_td = _fgo_info->_para_td[0][0];
			map_server[feature.id].observations[cam_state_id].velocity = feature.velocity;
        }

        return true;
    }

    void visprocesser::removeFailures()
    {
        for (auto it = map_server.begin(), it_next = map_server.begin();
            it != map_server.end(); it = it_next)
        {
            it_next++;

            if (it->second.solver_flag == 2)
                map_server.erase(it);
        }
    }

    void visprocesser::collectVisualFeatureMap(
        std::vector<std::pair<double, Eigen::Vector3d>>& live,
        std::vector<std::pair<double, Eigen::Vector3d>>& all, bool& replace)
    {
        live.clear();
        all.clear();
        replace = false;

        if (map_server.empty() && _vis_map_points.empty())
            return;

        const int    kMinObs = 2;           // VINS: used_num >= 2
        const double kMinDepth = 0.3;       // [m]
        const double kMaxDepth = 40.0;      // [m]
        const double kMaxReprojPx = 3.0;    // [px] RMS per landmark, 0 -> off
        const double kAnchorMature = _fgo_info->_window_size * 0.75;
        const double fx = cam0_intrinsics(0);

        std::vector<double> alive;
        alive.reserve(map_server.size());
        long n_cand = 0, n_young = 0, n_range = 0, n_reproj = 0;
        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            ++n_cand;
            if (feature.solver_flag != 1 || feature.inv_depth <= 0.0)
                continue;

            const int node = feature.start_frame;
            if (node < 0 || node >= _fgo_info->rover_count)
                continue;
            if ((int)feature.observations.size() < kMinObs)
                continue;
            if (node > kAnchorMature || node >= _fgo_info->_window_size - 3)
            {
                ++n_young;
                continue;
            }

            auto first = feature.observations.find(feature.start_frame_id);
            if (first == feature.observations.end())
                continue;

            const double z = 1.0 / feature.inv_depth;
            if (z < kMinDepth || z > kMaxDepth)
            {
                ++n_range;
                continue;
            }

            const Eigen::Vector3d pc(first->second.position(0) * z,
                first->second.position(1) * z, z);
            const Eigen::Vector3d p_raw =
                _fgo_info->_Rs[node] * (ric[0] * pc + tic[0]) + _fgo_info->_Ps[node];

            if (kMaxReprojPx > 0.0 && fx > 1e-6)
            {
                const auto& node_index = _node_index_copy();
                auto it = std::find(node_index.begin(), node_index.end(), node);
                int imu_j = (it != node_index.end())
                    ? (int)std::distance(node_index.begin(), it) - 1 : -2;
                double sum2 = 0.0;
                int cnt = 0;
                bool bad = false;
                for (auto& ob : feature.observations)
                {
                    ++imu_j;
                    if (imu_j < 0 || imu_j >= (int)node_index.size()) { bad = true; break; }
                    const int node_j = node_index[imu_j];
                    if (node_j < 0 || node_j >= _fgo_info->rover_count) { bad = true; break; }
                    if (node_j == node) continue;      // the anchor view itself
                    const Eigen::Vector3d p_imu_j =
                        _fgo_info->_Rs[node_j].transpose() * (p_raw - _fgo_info->_Ps[node_j]);
                    const Eigen::Vector3d p_cam_j = ric[0].transpose() * (p_imu_j - tic[0]);
                    if (!(p_cam_j.z() > 1e-3)) { bad = true; break; }
                    const Eigen::Vector2d r =
                        (p_cam_j.head<2>() / p_cam_j.z() - ob.second.position.head<2>()) * fx;
                    sum2 += r.squaredNorm();
                    ++cnt;
                }
                if (bad || cnt <= 0 || std::sqrt(sum2 / cnt) > kMaxReprojPx)
                {
                    ++n_reproj;
                    continue;
                }
            }

            vis_map_point& rec = _vis_map_points[feature.id];
            rec.raw_ecef = p_raw;
            rec.anchor_time = _fgo_info->_Time[node];
            alive.push_back(static_cast<double>(feature.id));
        }

        {
            static long vis_gate_tick = 0;
            if (++vis_gate_tick % 100 == 0)
                std::cout << "[VIS][view] landmark gates: candidates=" << n_cand
                          << " young=" << n_young << " range=" << n_range
                          << " reproj=" << n_reproj << " kept=" << alive.size()
                          << " stored=" << _vis_map_points.size() << std::endl;
        }

        const size_t pg_ver = poseGraphVersion();
        replace = (pg_ver != _vis_map_pg_version);
        _vis_map_pg_version = pg_ver;

        Eigen::Matrix3d dR = Eigen::Matrix3d::Identity();
        Eigen::Vector3d dt = Eigen::Vector3d::Zero();

        auto place = [&](const vis_map_point& rec, Eigen::Vector3d& out) {
            out = rec.raw_ecef;

            if (pg_ver == 0 || !posegraph_)
                return;
            if (posegraph_->getPoseCorrectionAt(rec.anchor_time, dR, dt, 1.0))
                out = dR * rec.raw_ecef + dt;
        };

        live.reserve(alive.size());
        for (size_t i = 0; i < alive.size(); i++)
        {
            auto it = _vis_map_points.find(alive[i]);
            if (it == _vis_map_points.end())
                continue;
            Eigen::Vector3d p;
            place(it->second, p);
            live.push_back(std::make_pair(it->first, p));
        }

        if (!replace)
            return;

        all.reserve(_vis_map_points.size());
        for (auto it = _vis_map_points.begin(); it != _vis_map_points.end(); ++it)
        {
            Eigen::Vector3d p;
            place(it->second, p);
            all.push_back(std::make_pair(it->first, p));
        }
    }

    void visprocesser::resetDepth() {
        for (auto& it_per_id : map_server) {
            it_per_id.second.inv_depth = -1;
            it_per_id.second.solver_flag = 0;
            it_per_id.second.initial_flag = 0;
        }
    }

    void visprocesser::initializeDepth()
    {
        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            int used_num = feature.observations.size();
            int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;

            if (feature.inv_depth > 0 && feature.initial_flag)
                continue;

            int node_i = start_frame;
            const auto& node_index = _node_index_copy();
            auto it = std::find(node_index.begin(), node_index.end(), node_i);
            int imu_i = (it != node_index.end())
                ? std::distance(node_index.begin(), it)
                : -1;
            int imu_j = imu_i - 1;

            Eigen::MatrixXd svd_A(2 * feature.observations.size(), 4);
            int svd_idx = 0;

            Eigen::Matrix<double, 3, 4> P0;
            Eigen::Vector3d t0 = _fgo_info->_Ps[node_i] + _fgo_info->_Rs[node_i] * tic[0];
            Eigen::Matrix3d R0 = _fgo_info->_Rs[node_i] * ric[0];
            P0.leftCols<3>() = Eigen::Matrix3d::Identity();
            P0.rightCols<1>() = Eigen::Vector3d::Zero();

            for (auto& it_per_frame : feature.observations)
            {
                imu_j++;
				int node_j = _node_index_copy()[imu_j];
                Eigen::Vector3d t1 = _fgo_info->_Ps[node_j] + _fgo_info->_Rs[node_j] * tic[0];
                Eigen::Matrix3d R1 = _fgo_info->_Rs[node_j] * ric[0];
                Eigen::Vector3d t = R0.transpose() * (t1 - t0);
				Eigen::Matrix3d R = R0.transpose() * R1; // transform from imu_j to imu_i
                Eigen::Matrix<double, 3, 4> P;  // transform from imu_i to imu_j
                P.leftCols<3>() = R.transpose();
                P.rightCols<1>() = -R.transpose() * t;
                Triple point;
                point << it_per_frame.second.position.head<2>(), 1.0;
                Eigen::Vector3d f = point.normalized();
                svd_A.row(svd_idx++) = f[0] * P.row(2) - f[2] * P.row(0);
                svd_A.row(svd_idx++) = f[1] * P.row(2) - f[2] * P.row(1);
            }
            Eigen::Vector4d svd_V = Eigen::JacobiSVD<Eigen::MatrixXd>(svd_A, Eigen::ComputeThinV).matrixV().rightCols<1>();
            double svd_method = svd_V[2] / svd_V[3];

            feature.initial_flag = 0;
            if (svd_method >= 0.1 && std::isfinite(svd_method)){
                feature.inv_depth = 1.0 / svd_method;
                feature.initial_flag = 1;
            }
            else {
                feature.inv_depth = 0.2;
                feature.initial_flag = 1;
            }
        }
    }

    void visprocesser::_write_calib()
    {
        if (!(_fcalib)) 
            return;
        if (_fcalib && fabs(TimeStamp.sod() - int(TimeStamp.sod() * 20.0) / 20.0) < 0.05)
        {
            std::ostringstream os;
            auto q_c_b = hwa_base::base_att_trans::m2qua(imgproc->R_cam0_imu);
            q_c_b.normlize(q_c_b);
            os << std::fixed << std::setprecision(6) << std::setw(20) << q_c_b.q1 << std::setw(15) << q_c_b.q2 << std::setw(15) << q_c_b.q3 << std::setw(15) << q_c_b.q0
                << std::setw(15) << imgproc->t_cam0_imu(0) << std::setw(15) << imgproc->t_cam0_imu(1) << std::setw(15) << imgproc->t_cam0_imu(2);
            os << std::setw(15) << std::setprecision(6) << dt_cam0_imu * 1000.0; //ms
            q_c_b = hwa_base::base_att_trans::m2qua(imgproc->R_cam1_imu);
            q_c_b.normlize(q_c_b);
            os << std::setw(20) << q_c_b.q1 << std::setw(15) << q_c_b.q2 << std::setw(15) << q_c_b.q3 << std::setw(15) << q_c_b.q0
                << std::setw(15) << imgproc->t_cam1_imu(0) << std::setw(15) << imgproc->t_cam1_imu(1) << std::setw(15) << imgproc->t_cam1_imu(2);
            os << std::setw(15) << std::setprecision(6) << dt_cam0_imu * 1000.0; //ms

            os << std::endl;
            _fcalib->write(os.str().c_str(), os.str().size());
        }
        return;
    }

    void visprocesser::appendInitializationFrame()
    {
        if (_pointcloud.features.empty())
            return;

        double time = dTime();
        hwa_vis::InitializationFrame frame;
        frame.time = time;
        for (const auto& feature : _pointcloud.features)
        {
            frame.points[feature.id] =
                Eigen::Vector2d(feature.cam0_point.x, feature.cam0_point.y);
        }

        const double previous_time = all_image_frame.empty()
            ? time : all_image_frame.rbegin()->first;
        if (time > previous_time + 1e-9 && !_fgo_info->_imu_history.empty())
        {
            const auto upper = _fgo_info->_imu_history.upper_bound(previous_time);
            if (upper != _fgo_info->_imu_history.end())
            {
                Eigen::Vector3d acc_0;
                Eigen::Vector3d gyr_0;
                if (upper != _fgo_info->_imu_history.begin())
                {
                    const auto prev = std::prev(upper);
                    acc_0 = prev->second.first;
                    gyr_0 = prev->second.second;
                }
                else
                {
                    acc_0 = upper->second.first;
                    gyr_0 = upper->second.second;
                }

                auto pre = std::make_shared<hwa_base::IntegrationBase>(
                    acc_0, gyr_0, _fgo_info->_Bas[0], _fgo_info->_Bgs[0]);
                pre->init_ins(_fgo_info->_acc_n, _fgo_info->_acc_w,
                              _fgo_info->_gyr_n, _fgo_info->_gyr_w,
                              _fgo_info->_gravity);

                double last_time = previous_time;
                Eigen::Vector3d last_acc = acc_0;
                Eigen::Vector3d last_gyr = gyr_0;
                auto it = upper;
                while (it != _fgo_info->_imu_history.end() &&
                       it->first < time - 1e-9)
                {
                    const double dt = it->first - last_time;
                    if (dt > 1e-9)
                    {
                        pre->push_back(dt, it->second.first, it->second.second);
                        last_time = it->first;
                        last_acc = it->second.first;
                        last_gyr = it->second.second;
                    }
                    ++it;
                }

                if (time > last_time + 1e-9)
                {
                    if (it != _fgo_info->_imu_history.end())
                        pre->push_back(time - last_time,
                                       it->second.first, it->second.second);
                    else
                        pre->push_back(time - last_time, last_acc, last_gyr);
                }
                frame.pre_integration = std::move(pre);
            }
        }

        all_image_frame[time] = std::move(frame);
    }

    bool visprocesser::align_vins() {

        if (_fgo_info->rover_count < _fgo_info->_window_size || _initial_last_time == _fgo_info->_Time[_fgo_info->rover_count - 1]) {
            return 0;
        }
		_initial_last_time = _fgo_info->_Time[_fgo_info->rover_count - 1];

        for (int i = 0; i < _fgo_info->rover_count; i++) {
            cam_states[i] = hwa_vis::CamState(i);
            cam_states[i].orientation = _fgo_info->_Rs[i] * ric[0];
            cam_states[i].position = _fgo_info->_Ps[i] + _fgo_info->_Rs[i] * tic[0];
            cam_states[i].ve = _fgo_info->_Vs[i];
            cam_states[i].time = _fgo_info->_Time[i];
            cam_states[i].pre_integration = _fgo_info->_pre_integrations[i];

            Triple XYZ = cam_states[i].position;
            Triple BLH = Cart2Geod(XYZ, false);

            SO3 R_n_e = hwa_base::Cen(BLH);
            const SO3& R_i_n = R_n_e.transpose() * _fgo_info->_Rs[i];
            const SO3& R_i_c = ric[0].transpose();
            const Triple& t_c_i = tic[0];
            const Triple& t_i_c = -R_i_c * tic[0];

            cam_states[i].qnc = R_i_n * R_i_c.transpose();
            cam_states[i].qcb = R_i_c;
            cam_states[i].Tcb = t_i_c;
            cam_states[i].qbc = R_i_c.transpose();
            cam_states[i].Tbc = t_c_i;
            cam_states[i].R_e_n = R_n_e.transpose();

            base_earth eth;
			eth.Update(BLH, R_n_e.transpose() * cam_states[i].ve);
            cam_states[i].gravity = eth.gcc;
        }

		frame_count = _fgo_info->rover_count;

        if (initialStructure()) {

			std::cout << "initial finish t: " << TimeStamp.sow() + TimeStamp.dsec() << std::endl;
            if (sensorConfigHasAbsolutePos(_gset.get()))
                alignVinsYawFromAbsoluteMotion();
            align_feedback();
			resetDepth();
            initializeDepth();
            return 1;
        }
        else {
            for (int i = 0; i < _fgo_info->rover_count; i++) {
                _fgo_info->_Bgs[i] = Bgs[i];
            }
            _sins->eb = Bgs[frame_count - 1];

            if (fail_flag == FailFlag::SFM_FAIL)
                _fgo_info->_margin_flag = fgo_info::MARGIN_OLD;
        }

        return 0;
    }

    void visprocesser::align_feedback() {
        _sins->eb = Bgs[frame_count - 1];
        _sins->db = Bas[frame_count - 1];
        _sins->qeb = hwa_base::base_quat(cam_states.rbegin()->second.orientation_b.w(), cam_states.rbegin()->second.orientation_b.x(),
            cam_states.rbegin()->second.orientation_b.y(), cam_states.rbegin()->second.orientation_b.z());
        _sins->ve = cam_states.rbegin()->second.ve;
        _sins->pos_ecef = cam_states.rbegin()->second.position_b;

        _sins->Ceb = hwa_base::base_att_trans::q2mat(_sins->qeb);
        _sins->pos = Cart2Geod(_sins->pos_ecef, false);
        _sins->eth.Update(_sins->pos, _sins->eth.Cne * _sins->ve);
        _sins->vn = _sins->eth.Cne * _sins->ve;
        _sins->qnb = hwa_base::base_att_trans::m2qua(_sins->eth.Cne) * _sins->qeb;
        _sins->att = hwa_base::base_att_trans::q2att(_sins->qnb);
        _sins->Cnb = hwa_base::base_att_trans::q2mat(_sins->qnb);
        _sins->orientation = _sins->Ceb;
        _sins->velocity = _sins->ve;
        _sins->position = Geod2Cart(_sins->pos, false);

        for (int i = 0; i < _fgo_info->rover_count; i++) {
            _fgo_info->_Rs[i] = cam_states[i].orientation * ric[0].transpose();
            _fgo_info->_Ps[i] = cam_states[i].position - _fgo_info->_Rs[i] * tic[0];
            _fgo_info->_Vs[i] = cam_states[i].ve;
            _fgo_info->_Bas[i] = Bas[i];
            _fgo_info->_Bgs[i] = Bgs[i];
        }

        std::cout << " Refined Gyo Bias: " << _sins->eb.transpose() << std::endl;
        std::cout << " Refined Acc Bias: " << _sins->db.transpose() << std::endl;
        std::cout << " Rotation Matrix Rnb: " << std::endl << _sins->Cnb << std::endl;

        Triple ypr = base_att_trans::m2att(_sins->Cnb);
        std::cout << "Yaw: " << ypr(2) << "Pitch: " << ypr(0) << "Roll: " << ypr(1) << std::endl;
    }

    void visprocesser::alignVinsYawFromAbsoluteMotion()
    {
        const size_t n = cam_states.size();
        if (n < 2 || n > static_cast<size_t>(_fgo_info->rover_count))
            return;

        hwa_set::set_ign* ign = dynamic_cast<hwa_set::set_ign*>(_gset.get());
        const double min_abs_dist = ign ? std::max(ign->pos_dist(), 0.5) : 0.5;
        const double min_vio_dist = 0.5;

        const Eigen::Vector3d p0 = _fgo_info->_Ps[0];
        const Eigen::Matrix3d C = ecefLocalUpFrameVis(p0);

        bool have = false;
        double psi_best = 0.0;
        double score_best = -1.0;
        double disp_best = 0.0;

        // find the pair with the most informative horizontal displacement
        for (size_t i = 0; i < n; i++)
        {
            for (size_t j = i + 1; j < n; j++)
            {
                const Eigen::Vector3d dA = _fgo_info->_Ps[j] - _fgo_info->_Ps[i];
                const Eigen::Vector3d dA_l = C * dA;
                const Eigen::Vector3d dA_h(dA_l.x(), dA_l.y(), 0.0);
                if (dA_h.norm() < min_abs_dist)
                    continue;

                auto it_i = cam_states.begin();
                auto it_j = cam_states.begin();
                std::advance(it_i, i);
                std::advance(it_j, j);
                const Eigen::Vector3d dV = it_j->second.position_b - it_i->second.position_b;
                const Eigen::Vector3d dV_l = C * dV;
                const Eigen::Vector3d dV_h(dV_l.x(), dV_l.y(), 0.0);
                if (dV_h.norm() < min_vio_dist)
                    continue;

                const double psi = normalizeAngleRad(
                    std::atan2(dA_h.y(), dA_h.x()) - std::atan2(dV_h.y(), dV_h.x()));
                const double score = dA_h.norm() * dV_h.norm();
                if (score > score_best)
                {
                    score_best = score;
                    psi_best = psi;
                    disp_best = dA_h.norm();
                    have = true;
                }
            }
        }

        if (!have)
        {
            std::cout << "[VINS-YAW] skip yaw alignment to absolute frame: "
                      << "horizontal displacement too small/absent (< "
                      << min_abs_dist << " m)" << std::endl;
            return;
        }

        // rotate the whole window around the local vertical of the first
        // absolute position (ECEF rigid transform)
        const Eigen::Matrix3d Rz = vis_base::ypr2R(
            Eigen::Vector3d(psi_best * 180.0 / 3.141592653589793, 0.0, 0.0));
        const Eigen::Matrix3d Rot = C.transpose() * Rz * C;

        for (auto& kv : cam_states)
        {
            kv.second.orientation = Rot * kv.second.orientation;
            kv.second.orientation.normalize();
            kv.second.position = p0 + Rot * (kv.second.position - p0);
            kv.second.ve = Rot * kv.second.ve;
            kv.second.TCI();
        }

        std::cout << "[VINS-YAW] aligned VIO heading to absolute motion: "
                  << std::fixed << std::setprecision(3)
                  << "psi=" << psi_best * 180.0 / 3.141592653589793 << " deg, "
                  << "disp=" << disp_best << " m" << std::endl;
    }

    int visprocesser::ProcessOneEpoch()
    {
        base_scopedtimer Timer("_processCamEpoch", TimeCostDebugOutFile, imgproc->TimeCostOut);

		double time = TimeStamp.sow() + TimeStamp.dsec() - dt_cam0_imu;

        _pointcloud = imgproc->ProcessBatch();
        _imgproc_count++;

        cam_state_id = cam_next_id++;
        pre_cam_state_id = cam_state_id - 1;

        cv::Mat frame = imgproc->get_out_img();
        //save_frame(frame);

        std::string window_name = "Cam Group " + std::to_string(cam_group_id);
        static std::set<std::string> img_win_created;
        if (img_win_created.insert(window_name).second)
            cv::namedWindow(window_name, cv::WINDOW_NORMAL);
        cv::imshow(window_name, frame);
        cv::waitKey(1);

        if (_fgo_info->_solver_flag == INITIAL)
            appendInitializationFrame();

         isKeyFrame = keyframeCheckVins(_fgo_info->rover_count, time);
        //isKeyFrame = !checkStaticMotion() && keyframeCheck();
        //if (!isKeyFrame)
        //    return NO_MEAS;

        _set_frame_pose();
        addFeatureObservations();
        initializeDepth();

        if (isKeyFrame)
        {
            _fgo_info->_margin_flag = fgo_info::MARGIN_OLD;
            _fgo_info->_margin_drop_index = 0;
        }
        else
        {
            _fgo_info->_margin_flag = fgo_info::MARGIN_SECOND_NEW;
            _fgo_info->_margin_drop_index = _fgo_info->rover_count - 2;
        }

        return VIS_MEAS;
    }

    int visprocesser::currentPGNodeIndex() const
    {
        auto idx = _fgo_info->_Node_index.find(VIS_NODE);
        if (idx == _fgo_info->_Node_index.end() || idx->second.empty())
            return -1;
        return idx->second.back();
    }

    hwa_pg::RawKeyFrame visprocesser::buildRawKeyFrame()
    {
        hwa_pg::RawKeyFrame raw;
        int node = _node_index_copy().back();

        if (_fgo_info->rover_count <= 0 || node != _fgo_info->rover_count - 1)
            return raw;

        raw.time = _fgo_info->_Time[node];
        raw.rot = _fgo_info->_Rs[node];
        raw.pos = _fgo_info->_Ps[node];

        raw.R_cb = ric[0];
        raw.t_cb = tic[0];
        raw.image_path = get_curr_imgpath().img0_path;
		raw.equalize = imgproc->equalize;

        const double fx = cam0_intrinsics(0), fy = cam0_intrinsics(1);
        const double cx = cam0_intrinsics(2), cy = cam0_intrinsics(3);

        std::vector<cv::Point2f> norm_points;

        int feature_index = -1;

        for (auto& it : map_server)
        {
            auto& f = it.second;
            
            if (f.solver_flag != 1)
               continue;
            if (f.inv_depth <= 0) continue;
            auto ob = f.observations.find(cam_state_id);
            if (ob == f.observations.end()) continue;
            int sn = f.start_frame;
            if (sn < 0 || sn >= _fgo_info->rover_count) continue;
            auto first = f.observations.find(f.start_frame_id);
            if (first == f.observations.end()) continue;

            Eigen::Vector3d pc(first->second.position(0) / f.inv_depth,
                first->second.position(1) / f.inv_depth,
                1.0 / f.inv_depth);
            Eigen::Vector3d pb = ric[0] * pc + tic[0];
            Eigen::Vector3d pw = _fgo_info->_Rs[sn] * pb + _fgo_info->_Ps[sn];
            const auto& obs = ob->second.position;

            raw.point_3d.emplace_back(pw);  // keep ECEF in double: float32 quantizes to 0.125..0.5 m
            raw.point_2d_norm.emplace_back((float)obs(0), (float)obs(1));
            raw.point_id.push_back((double)it.first);
            norm_points.emplace_back((float)obs(0), (float)obs(1));
        }

        // convert normalized observations to (distorted) pixel coordinates for
        // the window-BRIEF matching locations
        if (!norm_points.empty()) {
            vis_imgproc_base* imgcpu = imgproc.get();
            raw.point_2d_uv = imgcpu->distortPoints(
                norm_points, imgcpu->_cam0_intrinsics,
                imgcpu->_cam0_distortion_model, imgcpu->_cam0_distortion_coeffs);
        }

        return raw;
    }

    void visprocesser::updatePoseGraph()
    {
        if (!posegraph_) return;
        const bool solved_relocalization = _relo_prev_valid_;
        _reloWindowDriftUpdate();
        if (solved_relocalization) {
            // VINS-Mono sends the optimized relative loop pose back to PG
            // (pubRelocalization -> relo_relative_pose_callback), not the
            // estimator's drift_correct_r/t.
            int node = -1;
            for (int i = 0; i < _fgo_info->rover_count; ++i) {
                if (std::fabs(_fgo_info->_Time[i] - relo_time_) < 0.01) {
                    node = i;
                    break;
                }
            }
            if (node >= 0) {
                const Eigen::Quaterniond q_relo(
                    relo_old_pose_[6], relo_old_pose_[3],
                    relo_old_pose_[4], relo_old_pose_[5]);
                Eigen::Matrix3d relo_R = q_relo.normalized().toRotationMatrix();
                Eigen::Vector3d relo_p(relo_old_pose_[0], relo_old_pose_[1],
                                       relo_old_pose_[2]);
                if (_fgo_info->_local_window) {
                    relo_p = _fgo_info->_toEcef(relo_p);
                    relo_R = _fgo_info->_rotToEcef(relo_R);
                }

                const Eigen::Vector3d relative_t =
                    relo_R.transpose() * (_fgo_info->_Ps[node] - relo_p);
                const Eigen::Matrix3d relative_R =
                    relo_R.transpose() * _fgo_info->_Rs[node];
                const Eigen::Quaterniond relative_q(relative_R);
                const Eigen::Matrix3d C =
                    _fgo_info->_localYaw().transpose() *
                    _fgo_info->_R_enu_ecef;
                const Eigen::Matrix3d loop_R_local = C * _fgo_info->_Rs[node];
                const Eigen::Matrix3d relo_R_local = C * relo_R;
                const double relative_yaw = normalizeAngleRad(
                    std::atan2(loop_R_local(1, 0), loop_R_local(0, 0)) -
                    std::atan2(relo_R_local(1, 0), relo_R_local(0, 0)));
                if (posegraph_->updateRelocalizationConstraint(
                        relo_time_, relative_t, relative_q, relative_yaw)) {
                    std::cout << "[PG][relo] returned optimized relative loop "
                                 "pose: |t|=" << relative_t.norm()
                              << " m yaw=" << relative_yaw * 57.29577951308232
                              << " deg" << std::endl;
                }
            }

            _relo_prev_valid_ = false;
            relo_active_ = false;
            relo_obs_.clear();
        }
        if (!isKeyFrame) return;

        hwa_pg::RawKeyFrame raw = buildRawKeyFrame();
        if (raw.image_path.empty() || raw.point_3d.size() < 10)
            return;

        if (_abs_pos_provider)
        {
            Eigen::Vector3d ap;
            double asig = 0.0;
            if (_abs_pos_provider(raw.time, ap, asig) && asig > 1e-3)
            {
                raw.has_abs = true;
                raw.abs_pos_ecef = ap;
                raw.abs_sigma = asig;
            }
        }

        const std::uint64_t ticket = posegraph_->addKeyFrame(raw);

        if (!_loop_closure_enabled || !_fast_relocalization)
            return;

        if (!posegraph_->waitForKeyFrameProcessed(ticket, 5000)) {
            std::cout << "[PG][WARN] keyframe " << ticket
                      << " not processed within 5 s; relocalization result, if "
                         "any, will be consumed on a later keyframe" << std::endl;
            return;
        }

        double t = 0.0;
        Eigen::Vector3d old_pos;
        Eigen::Matrix3d old_rot;
        Eigen::Vector3d ref_pos;
        Eigen::Matrix3d ref_rot;
        std::vector<std::pair<double, Eigen::Vector2d>> obs;
        std::uint64_t sequence = 0;
        if (posegraph_->takeReloResult(t, old_pos, old_rot, ref_pos, ref_rot,
                                       obs, sequence) &&
            sequence > _last_relo_sequence_ && !obs.empty()) {
            _last_relo_sequence_ = sequence;
            relo_active_ = true;
            relo_time_ = t;
            relo_old_pos_ = _fgo_info->_local_window
                ? Eigen::Vector3d(_fgo_info->_toLocal(old_pos)) : old_pos;
            relo_old_rot_ = _fgo_info->_local_window
                ? _fgo_info->_rotToLocal(old_rot) : old_rot;
            _relo_ref_pos_ = ref_pos;
            _relo_ref_rot_ = ref_rot;
            relo_obs_ = obs;
            std::cout << "[PG] relocalization armed #" << sequence
                      << ": matches " << obs.size() << " (one-shot)" << std::endl;
        }
    }

    void visprocesser::_reloWindowDriftUpdate()
    {
        _relo_drift_valid_ = false;
        if (!_relo_prev_valid_) return;

        // relo_old_pose_ now holds the SOLVED old-frame pose (window frame).
        const Eigen::Quaterniond q_post(relo_old_pose_[6], relo_old_pose_[3],
                                        relo_old_pose_[4], relo_old_pose_[5]);
        const Eigen::Matrix3d R_post = q_post.normalized().toRotationMatrix();
        const Eigen::Vector3d t_post(relo_old_pose_[0], relo_old_pose_[1],
                                     relo_old_pose_[2]);
        const Eigen::Vector3d anchor = _fgo_info->_local_window
            ? Eigen::Vector3d(_fgo_info->_anc_ecef)
            : _relo_prev_pos_;
        const Eigen::Matrix3d C = _fgo_info->_local_window
            ? Eigen::Matrix3d(_fgo_info->_localYaw().transpose() * _fgo_info->_R_enu_ecef)
            : Eigen::Matrix3d(hwa_base::Cen(hwa_base::Cart2Geod(anchor, false)));
        const Eigen::Matrix3d R_prev_local = C * _relo_prev_rot_;
        const Eigen::Matrix3d R_post_local = C * R_post;
        double yaw_corr = std::atan2(R_prev_local(1, 0), R_prev_local(0, 0))
                        - std::atan2(R_post_local(1, 0), R_post_local(0, 0));
        while (yaw_corr >  3.14159265358979323846) yaw_corr -= 2.0 * 3.14159265358979323846;
        while (yaw_corr < -3.14159265358979323846) yaw_corr += 2.0 * 3.14159265358979323846;
        const Eigen::Matrix3d Rz =
            Eigen::AngleAxisd(yaw_corr, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Vector3d prev_pos_local = _fgo_info->_local_window
            ? _relo_prev_pos_ : C * (_relo_prev_pos_ - anchor);
        const Eigen::Vector3d post_pos_local = _fgo_info->_local_window
            ? t_post : C * (t_post - anchor);
        const Eigen::Vector3d dt_l = prev_pos_local - Rz * post_pos_local;

        // Express the same 4-DoF drift in ECEF regardless of the solver frame.
        _relo_drift_dR_ = C.transpose() * Rz * C;
        _relo_drift_dt_ = (anchor - _relo_drift_dR_ * anchor)
                          + C.transpose() * dt_l;
        _relo_drift_valid_ = true;
        std::cout << "[PG][relo] window drift #" << ++_relo_drift_updates_
                  << " (corrected-anchor): yaw=" << yaw_corr * 57.29577951308232
                  << " deg |dt|=" << dt_l.norm() << " m (anchor moved "
                  << (_relo_prev_pos_ - t_post).norm() << " m)" << std::endl;
    }

    void visprocesser::_addResidualBlocks(ceres::Problem& problem) {

        ceres::LossFunction* loss_function = new ceres::CauchyLoss(1.0);

        for (int i = 0; i < NUM_OF_CAM; i++)
        {
            if (i > 0 && !stereo) 
                break;
            ceres::LocalParameterization* local_parameterization = new PoseLocalParameterization();
            problem.AddParameterBlock(_fgo_info->_para_ex_pose[i], SIZE_POSE, local_parameterization);
            if (!imgproc->estimate_extrinsic)
            {
                problem.SetParameterBlockConstant(_fgo_info->_para_ex_pose[i]);
            }
        }
        if (imgproc->estimate_t) {
            problem.AddParameterBlock(_fgo_info->_para_td[0], 1);
        }

        //if (_ex_prior_enabled)
        //{
        //    ceres::CostFunction* extrinsic_prior =
        //        new ceres::AutoDiffCostFunction<ExtrinsicPriorCost, 6, 7>(
        //            new ExtrinsicPriorCost(_ex_prior_rot, _ex_prior_t,
        //                _ex_prior_sigma_rot, _ex_prior_sigma_t));
        //    problem.AddResidualBlock(extrinsic_prior, nullptr, _fgo_info->_para_ex_pose[0]);
        //}

        int f_m_cnt = 0;
        int feature_index = -1;
        int average_feature_observations = 0;

        //std::cout << setprecision(15) << "ex_pose: " << _fgo_info->_para_ex_pose[0][0] <<" "<< _fgo_info->_para_ex_pose[0][1] << " "
        //    << _fgo_info->_para_ex_pose[0][2] << "\n" << _fgo_info->_para_ex_pose[0][3] << " " << _fgo_info->_para_ex_pose[0][4] << " "
        //    << _fgo_info->_para_ex_pose[0][5] << " "
        //    << _fgo_info->_para_ex_pose[0][6]
        //    << "\n";

        for (auto& it_per_id : map_server)
        {
			auto& feature = it_per_id.second;
            if (feature.initial_flag != 1) continue;

            int used_num = feature.observations.size();
			int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;

            ++feature_index;
            if (feature_index >= 1000) break;
            problem.AddParameterBlock(_fgo_info->_para_feature[feature_index], SIZE_FEATURE);

            int node_i = start_frame;
            const auto& node_index = _node_index_copy();
            auto it = std::find(node_index.begin(), node_index.end(), node_i);
            int imu_i = (it != node_index.end())
                ? std::distance(node_index.begin(), it)
                : -1;
            int imu_j = imu_i - 1;

            Triple pts_i;
			auto feature_first_frame = feature.observations[feature.start_frame_id];
            pts_i << feature_first_frame.position.head(2), 1;

    //        for (auto iter : feature.observations) {
				//std::cout << setprecision(10) << "feature id: " << feature.id << ", frame id: " << iter.first << ", frame pos: " << start_frame++ << ", position: " << iter.second.position.transpose() << std::endl;
    //        }

            for (auto& it_next_frame : feature.observations)
            {
                feature_per_frame& feature_next_frame = it_next_frame.second;
                imu_j++;
                int node_j = _node_index_copy()[imu_j];
                if (imu_i == imu_j)
                {
                    continue;
                }
                Triple pts_j;
                pts_j << feature_next_frame.position.head(2), 1;
                average_feature_observations++;

                if (imgproc->estimate_t)
                {
                    ProjectionTdFactor* f_td = new ProjectionTdFactor(pts_i, pts_j,
                        feature_first_frame.velocity, feature_next_frame.velocity,
                        feature_first_frame.cur_td, feature_next_frame.cur_td);

                    //std::cout << "feature_first_frame.velocity: " << feature_first_frame.velocity << std::endl;
                    //std::cout << "feature_next_frame.velocity: " << feature_next_frame.velocity << std::endl;
                    //std::cout << "feature_first_frame.cur_td: " << feature_first_frame.cur_td << std::endl;
                    //std::cout << "feature_next_frame.cur_td: " << feature_next_frame.cur_td << std::endl;

                    problem.AddResidualBlock(f_td, loss_function, _fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j], _fgo_info->_para_ex_pose[0], _fgo_info->_para_feature[feature_index], _fgo_info->_para_td[0]);
                }
                else
                {
                    ProjectionFactor* f = new ProjectionFactor(pts_i, pts_j);
                    problem.AddResidualBlock(f, loss_function, _fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j], _fgo_info->_para_ex_pose[0], _fgo_info->_para_feature[feature_index]);
                }

                if (stereo && !imgproc->estimate_t)
                {
                    const Eigen::Vector2d uv_j_right = feature_next_frame.position.tail<2>();
                    const bool right_obs_valid =
                        std::isfinite(uv_j_right.x()) && std::isfinite(uv_j_right.y()) &&
                        (std::fabs(uv_j_right.x()) > 1e-9 || std::fabs(uv_j_right.y()) > 1e-9);
                    if (right_obs_valid)
                    {
                        Triple pts_j_right;
                        pts_j_right << uv_j_right, 1;
                        ProjectionRightFactor* f_right = new ProjectionRightFactor(pts_i, pts_j_right);
                        problem.AddResidualBlock(f_right, loss_function,
                            _fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j],
                            _fgo_info->_para_ex_pose[0], _fgo_info->_para_ex_pose[1],
                            _fgo_info->_para_feature[feature_index]);
                    }
                }

                //std::cout << setprecision(10);
                //std::cout << "vis coordinate [" << node_i << "]: " << pts_i.transpose() << std::endl;
                //std::cout << "vis coordinate [" << node_j << "]: " << pts_j.transpose() << std::endl;

                //double cost_save = cost;
                //std::vector<double> residuals;

                //problem.Evaluate(
                //    ceres::Problem::EvaluateOptions(),
                //    &cost,
                //    &residuals,
                //    nullptr,
                //    nullptr);

                //std::cout
                //    << std::fixed
                //    << std::setprecision(10)
                //    << "vis reprojection cost [" << node_i <<"," << node_j << "] = "
                //    << cost - cost_save
                //    << std::endl;

                f_m_cnt++;
            }
        }

        //double cost_save = _fgo_info->cost;
        //std::vector<double> residuals;

        //problem.Evaluate(
        //    ceres::Problem::EvaluateOptions(),
        //    &_fgo_info->cost,
        //    &residuals,
        //    nullptr,
        //    nullptr);

        //std::cout
        //    << std::fixed
        //    << std::setprecision(10)
        //    << "vis reprojection cost: "
        //    << _fgo_info->cost - cost_save
        //    << std::endl;

        if (feature_number_file.is_open()) {
            feature_number_file << dTime() << ": " << feature_index + 1 << " " << double(average_feature_observations) / (feature_index + 1) << "\n";
        }

        _addRelocalizationFactors(problem);
    }

    void visprocesser::_addRelocalizationFactors(ceres::Problem& problem)
    {
        if (!relo_active_ || relo_obs_.empty()) return;

        int node = -1;
        for (int i = 0; i < _fgo_info->rover_count; ++i)
        {
            if (std::fabs(_fgo_info->_Time[i] - relo_time_) < 0.01) { node = i; break; }
        }
        if (node < 0)
        {
            relo_active_ = false;
            relo_obs_.clear();
            _relo_prev_valid_ = false;
            return;
        }

        _relo_prev_pos_ = _fgo_info->_local_window
            ? Eigen::Vector3d(_fgo_info->_toLocal(_relo_ref_pos_)) : _relo_ref_pos_;
        _relo_prev_rot_ = _fgo_info->_local_window
            ? _fgo_info->_rotToLocal(_relo_ref_rot_) : _relo_ref_rot_;

        for (int j = 0; j < SIZE_POSE; ++j)
            relo_old_pose_[j] = _fgo_info->_para_pose[node][j];
        _relo_prev_valid_ = true;
        problem.AddParameterBlock(relo_old_pose_, SIZE_POSE, new PoseLocalParameterization());

        ceres::LossFunction* loss = new ceres::CauchyLoss(1.0);

        int feature_index = -1;
        int added = 0;
        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            if (feature.initial_flag != 1) continue;

            int used_num = feature.observations.size();
            int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;

            ++feature_index;
            if (feature_index >= 1000) break;

            auto relo_it = std::find_if(relo_obs_.begin(), relo_obs_.end(),
                [&feature](const std::pair<double, Eigen::Vector2d>& m) {
                    return std::fabs(m.first - feature.id) < 0.5; });
            if (relo_it == relo_obs_.end()) continue;
            if (start_frame > node) continue;   // VINS: start_frame <= relo_frame_local_index

            // start-frame normalized observation (same as _addResidualBlocks)
            auto first = feature.observations.find(feature.start_frame_id);
            if (first == feature.observations.end()) continue;
            Triple pts_i;
            pts_i << first->second.position.head(2), 1;
            Eigen::Vector3d pts_j(relo_it->second.x(), relo_it->second.y(), 1.0);

            // reproject the start-frame feature (pose_i + inverse depth) into
            // the old keyframe camera frame and compare with the old observation
            ProjectionFactor* f = new ProjectionFactor(pts_i, pts_j);
            problem.AddResidualBlock(f, loss,
                _fgo_info->_para_pose[start_frame], relo_old_pose_,
                _fgo_info->_para_ex_pose[0], _fgo_info->_para_feature[feature_index]);
            ++added;
        }

        if (added == 0)
        {
            // no matched feature survived in the window; deactivate
            relo_active_ = false;
            relo_obs_.clear();
            _relo_prev_valid_ = false;
            return;
        }
        std::cout << "[PG] adding " << added
                  << " relocalization factors (old-frame anchor) on node "
                  << node << std::endl;
    }

    void visprocesser::_addMarginInfo() {

		std::cout << "RIC:\n " << ric[0] << std::endl << "TIC: "<< tic[0] << std::endl;

        for (int i = 0; i < NUM_OF_CAM; i++)
            _fgo_info->addr_shift[reinterpret_cast<std::uintptr_t>(_fgo_info->_para_ex_pose[i])] = _fgo_info->_para_ex_pose[i];
        if (imgproc->estimate_t)
        {
            _fgo_info->addr_shift[reinterpret_cast<std::uintptr_t>(_fgo_info->_para_td[0])] = _fgo_info->_para_td[0];
        }

        if (_fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW) return;

        int first_obs_node = _node_index_copy()[0];
        if (first_obs_node != 0) return;

        int feature_index = -1;
        ceres::LossFunction* loss_function;
        loss_function = new ceres::CauchyLoss(1.0);

        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            if (feature.initial_flag != 1) continue;

            int used_num = feature.observations.size();
            int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;
            ++feature_index;
            if (feature_index >= 1000) break;

            if(_fgo_info->_para_feature[feature_index][0] < 0)
				continue;

            int node_i = start_frame;
            const auto& node_index = _node_index_copy();
            auto it = std::find(node_index.begin(), node_index.end(), node_i);
            int imu_i = (it != node_index.end())
                ? std::distance(node_index.begin(), it)
                : -1;
            if (node_i != 0) continue;
            int imu_j = imu_i - 1;

            Triple pts_i;
            auto feature_first_frame = feature.observations[feature.start_frame_id];
            pts_i << feature_first_frame.position.head(2), 1;

            for (auto& it_next_frame : feature.observations)
            {
                feature_per_frame& feature_next_frame = it_next_frame.second;
                imu_j++;
                int node_j = _node_index_copy()[imu_j];
                if (imu_i == imu_j)
                {
                    continue;
                }
                Triple pts_j;
                pts_j << feature_next_frame.position.head(2), 1;
                if (imgproc->estimate_t)
                {
                    ProjectionTdFactor* f_td = new ProjectionTdFactor(pts_i, pts_j,
                        feature_first_frame.velocity, feature_next_frame.velocity,
                        feature_first_frame.cur_td, feature_next_frame.cur_td);

                    ResidualBlockInfo* residual_block_info = new ResidualBlockInfo(f_td,
                        loss_function, vector<double*>{_fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j],
                        _fgo_info->_para_ex_pose[0], _fgo_info->_para_feature[feature_index], _fgo_info->_para_td[0]},
                        vector<int>{0, 3});
                    _fgo_info->marginalization_info->addResidualBlockInfo(residual_block_info);
                }
                else
                {
                    ProjectionFactor* f = new ProjectionFactor(pts_i, pts_j);

                    ResidualBlockInfo* residual_block_info = new ResidualBlockInfo(f,
                        loss_function, vector<double*>{_fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j],
                        _fgo_info->_para_ex_pose[0], _fgo_info->_para_feature[feature_index]},
                        vector<int>{0, 3});

                    _fgo_info->marginalization_info->addResidualBlockInfo(residual_block_info);
                }

                if (stereo && !imgproc->estimate_t)
                {
                    const Eigen::Vector2d uv_j_right = feature_next_frame.position.tail<2>();
                    const bool right_obs_valid =
                        std::isfinite(uv_j_right.x()) && std::isfinite(uv_j_right.y()) &&
                        (std::fabs(uv_j_right.x()) > 1e-9 || std::fabs(uv_j_right.y()) > 1e-9);
                    if (right_obs_valid)
                    {
                        Triple pts_j_right;
                        pts_j_right << uv_j_right, 1;
                        ProjectionRightFactor* f_right = new ProjectionRightFactor(pts_i, pts_j_right);

                        ResidualBlockInfo* residual_block_info = new ResidualBlockInfo(f_right,
                            loss_function, vector<double*>{_fgo_info->_para_pose[node_i], _fgo_info->_para_pose[node_j],
                            _fgo_info->_para_ex_pose[0], _fgo_info->_para_ex_pose[1], _fgo_info->_para_feature[feature_index]},
                            vector<int>{0, 4});

                        _fgo_info->marginalization_info->addResidualBlockInfo(residual_block_info);
                    }
                }
            }
        }
    }

    void visprocesser::slide_window() {

        auto& vis_node_index = _node_index();
        if (vis_node_index.size() == 0) return;

        const int drop = _fgo_info->_margin_drop_index;
        if (_fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW && drop > 0)
        {
            vis_node_index.erase(std::remove(
                vis_node_index.begin(), vis_node_index.end(), drop),
                vis_node_index.end());
            for (auto& node : vis_node_index)
            {
                if (node > drop) --node;
            }

            if (vis_node_index.empty())
            {
                map_server.clear();
                return;
            }

            for (auto it = map_server.begin(); it != map_server.end(); )
            {
                auto& feature = it->second;
                const int start_frame = feature.start_frame;
                if (start_frame > drop)
                {
                    feature.start_frame = start_frame - 1;
                    ++it;
                    continue;
                }

                const int pos = drop - start_frame;
                if (pos >= static_cast<int>(feature.observations.size()))
                {
                    ++it;
                    continue;
                }

                auto obs_it = feature.observations.begin();
                std::advance(obs_it, pos);
                const bool is_anchor = pos == 0;
                if (is_anchor && feature.inv_depth > 0)
                {
                    const double old_inv_depth = feature.inv_depth;
                    Triple pc0;
                    pc0 << obs_it->second.position.head(2), 1;
                    Triple pw = _fgo_info->_leave_R *
                        (ric[0] * (pc0 / old_inv_depth) + tic[0]) +
                        _fgo_info->_leave_T;
                    Triple pc1 = ric[0].transpose() *
                        (_fgo_info->_Rs[drop].transpose() *
                         (pw - _fgo_info->_Ps[drop]) - tic[0]);
                    const double z = pc1.z();
                    if (z > 0.1) feature.inv_depth = 1.0 / z;
                    else
                    {
                        feature.inv_depth = -1.0;
                        feature.solver_flag = 0;
                    }
                }

                feature.observations.erase(obs_it);
                feature.frame_size = static_cast<int>(feature.observations.size());
                if (feature.observations.empty())
                {
                    it = map_server.erase(it);
                    continue;
                }

                if (is_anchor)
                {
                    feature.start_frame = drop;
                    feature.start_frame_id = feature.observations.begin()->first;
                }
                ++it;
            }
        }

        else {
       
            for (auto& it : vis_node_index) {
                it--;
            }

            if (vis_node_index[0] < 0) {
                vis_node_index.erase(vis_node_index.begin());

                if (!all_image_frame.empty())
                {
                    auto image_end = all_image_frame.upper_bound(_fgo_info->_leave_t + 1e-9);
                    all_image_frame.erase(all_image_frame.begin(), image_end);
                }

                while (_fgo_info->_imu_history.size() > 1 && std::next(_fgo_info->_imu_history.begin())->first < _fgo_info->_leave_t)
                {
                    _fgo_info->_imu_history.erase(_fgo_info->_imu_history.begin());
                }
            }

            if (vis_node_index.size() == 0) {
                map_server.clear();
                return;
            }

            for (auto it = map_server.begin(); it != map_server.end(); )
            {
                auto& feature = it->second;
                auto& start_frame = feature.start_frame;
                start_frame--;

                if (start_frame < 0) {
                    feature.frame_size--;

                    if (feature.observations.empty()) { it = map_server.erase(it); continue; }
                    auto obs_begin = *feature.observations.begin();
                    feature.observations.erase(feature.observations.begin());

                    if (feature.frame_size > 0) {
                        start_frame = _node_index()[0];
                        feature.start_frame_id = feature.observations.begin()->first;

                        const double old_inv_depth = feature.inv_depth;
                        if (old_inv_depth > 0) {
                            Triple pc0;  pc0 << obs_begin.second.position.head(2), 1;
                            Triple pw = _fgo_info->_leave_R * (ric[0] * (pc0 / old_inv_depth) + tic[0]) + _fgo_info->_leave_T;
                            Triple pc1 = ric[0].transpose() * (_fgo_info->_Rs[start_frame].transpose() * (pw - _fgo_info->_Ps[start_frame]) - tic[0]);
                            const double z = pc1.z();
                            if (z > 0.1) feature.inv_depth = 1.0 / z;
                            else { feature.inv_depth = -1.0; feature.solver_flag = 0; }
                        }
                        else {
                            feature.inv_depth = -1.0; feature.solver_flag = 0;
                        }
                        ++it;
                    }
                    else {
                        it = map_server.erase(it);
                    }
                }
                else {
                    ++it;
                }
            }
        
        }

         removeFailures();
    }

    void visprocesser::_fgo_double_to_vector() {
        int feature_index = -1;
        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            if (feature.initial_flag != 1) continue;

            int used_num = feature.observations.size();
            int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;

            feature_index++;
            if (feature_index >= 1000) break;

            feature.solver_flag = 1;
            feature.inv_depth = _fgo_info->_para_feature[feature_index][0];
            if (feature.inv_depth < 0) {
                feature.solver_flag = 2;
            }
        }
        tic[0].x() = _fgo_info->_para_ex_pose[0][0];
        tic[0].y() = _fgo_info->_para_ex_pose[0][1];
        tic[0].z() = _fgo_info->_para_ex_pose[0][2];
        Eigen::Quaterniond q;
        q.x() = _fgo_info->_para_ex_pose[0][3];
        q.y() = _fgo_info->_para_ex_pose[0][4];
        q.z() = _fgo_info->_para_ex_pose[0][5];
        q.w() = _fgo_info->_para_ex_pose[0][6];
        ric[0] = SO3(q);

        if (NUM_OF_CAM > 1)
        {
            tic[1].x() = _fgo_info->_para_ex_pose[1][0];
            tic[1].y() = _fgo_info->_para_ex_pose[1][1];
            tic[1].z() = _fgo_info->_para_ex_pose[1][2];
            Eigen::Quaterniond q1;
            q1.x() = _fgo_info->_para_ex_pose[1][3];
            q1.y() = _fgo_info->_para_ex_pose[1][4];
            q1.z() = _fgo_info->_para_ex_pose[1][5];
            q1.w() = _fgo_info->_para_ex_pose[1][6];
            ric[1] = SO3(q1);
        }

        imgproc->dt_cam0_imu = _fgo_info->_para_td[0][0];
    };
    void visprocesser::_fgo_vector_to_double() {
        int feature_index = -1;
        for (auto& it_per_id : map_server)
        {
            auto& feature = it_per_id.second;
            if (feature.initial_flag != 1) continue;

            int used_num = feature.observations.size();
            int start_frame = feature.start_frame;
            if (!(used_num >= 2 && start_frame < _fgo_info->rover_count - 3))
                continue;

            feature_index++;
            if (feature_index >= 1000) break;
            _fgo_info->_para_feature[feature_index][0] = feature.inv_depth;
        }
        _fgo_info->_para_ex_pose[0][0] = tic[0].x();
        _fgo_info->_para_ex_pose[0][1] = tic[0].y();
        _fgo_info->_para_ex_pose[0][2] = tic[0].z();
        Eigen::Quaterniond q(ric[0].matrix());
        _fgo_info->_para_ex_pose[0][3] = q.x();
        _fgo_info->_para_ex_pose[0][4] = q.y();
        _fgo_info->_para_ex_pose[0][5] = q.z();
        _fgo_info->_para_ex_pose[0][6] = q.w();

        if (NUM_OF_CAM > 1)
        {
            _fgo_info->_para_ex_pose[1][0] = tic[1].x();
            _fgo_info->_para_ex_pose[1][1] = tic[1].y();
            _fgo_info->_para_ex_pose[1][2] = tic[1].z();
            Eigen::Quaterniond q1(ric[1].matrix());
            _fgo_info->_para_ex_pose[1][3] = q1.x();
            _fgo_info->_para_ex_pose[1][4] = q1.y();
            _fgo_info->_para_ex_pose[1][5] = q1.z();
            _fgo_info->_para_ex_pose[1][6] = q1.w();
        }

        _fgo_info->_para_td[0][0] = imgproc->dt_cam0_imu;
    };
}
