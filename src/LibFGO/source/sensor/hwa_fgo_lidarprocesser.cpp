#include "hwa_fgo_lidarprocesser.h"
#include "hwa_set_lidar.h"
#include "hwa_base_globaltrans.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

using namespace std;

namespace hwa_fgo
{
    namespace
    {
        const int    kKnn = 5;             ///< neighbours used for the plane / line fit
        const double kPlanarRatio = 0.10;  ///< l0 / l1 below this -> planar
        const double kLineRatio = 5.0;     ///< l2 / l1 above this -> line-like
        const double kMapPointMin = 5;     ///< minimum neighbours for a fit
        // Bounds on the residuals kept inside the window.  Several sweeps can
        // be attached to the same vision keyframe, so the count has to stay
        // bounded even when the camera keyframe rate is low.
        const size_t kMaxSurfObs = 4000;
        const size_t kMaxEdgeObs = 1500;

        inline void toXYZ(const Triple& p, PointType& out)
        {
            out.x = static_cast<float>(p.x());
            out.y = static_cast<float>(p.y());
            out.z = static_cast<float>(p.z());
            out.intensity = 0.0f;
        }
    }

    // ================================================================
    // construction
    // ================================================================
    lidarprocesser::lidarprocesser(const baseprocesser& B, base_data* data)
        : baseprocesser(B, LIDAR_NODE),
          lidar_base(_gset.get()),
          _lidardata(dynamic_cast<lidar_data*>(data))
    {
        beg.from_secs(dynamic_cast<set_lidar*>(_gset.get())->start());
        end.from_secs(dynamic_cast<set_lidar*>(_gset.get())->end());
        TimeStamp = beg;

        set_lidar* lset = dynamic_cast<set_lidar*>(_gset.get());

        _scan_type = lset->scan_type();
        _feat_cfg.n_scans = lset->n_scans();
        _feat_cfg.scan_period = (lset->freq() > 0) ? 1.0 / lset->freq() : 0.1;
        _feat_cfg.close_threshold = lset->close_threshold();
        _feat_cfg.max_edge = lset->max_edge();
        _feat_cfg.max_plane = lset->max_plane();
        _feat_cfg.k_neighbors = lset->feature_knn();
        _feat_cfg.voxel_leaf = lset->feature_voxel_leaf();
        _feat_cfg.intensity_is_time = lset->intensity_is_time();

        _extractor = create_lidar_feature_extractor(_scan_type, _feat_cfg);

        _use_lidar_factor = lset->use_lidar_factor();
        _estimate_extrinsic = lset->estimate_extrinsic();
        _map_kf_size = lset->map_keyframe_size();
        _map_search_radius = lset->map_search_radius();
        _knn = kKnn;

        // <R_lidar_imu> maps the IMU body frame to the lidar frame, therefore
        // the lidar -> body rotation is its transpose; <t_lidar_imu> is the
        // lidar origin expressed in the body frame.
        _R_bl = R_lidar_imu.transpose();
        _t_bl = t_lidar_imu;

        const double sigma = std::sqrt(std::max(scan_observation_noise, 1e-8));
        _surf_sqrt_info = 1.0 / std::max(sigma, 1e-3);
        _edge_sqrt_info = _surf_sqrt_info;

        _map_surf_cloud.reset(new CloudType());
        _map_edge_cloud.reset(new CloudType());

        _initExtrinsicBlock();
        _initGlobalMap(lset);

        std::cout << "[LIDAR] fgo lidar processor: type=" << lidartype2str(_scan_type)
                  << " scans=" << _feat_cfg.n_scans
                  << " sweep=" << std::fixed << std::setprecision(3) << _feat_cfg.scan_period << " s"
                  << " factor=" << (_use_lidar_factor ? "on" : "off")
                  << " estimate_ext=" << (_estimate_extrinsic ? "on" : "off")
                  << std::endl;
    }

    lidarprocesser::lidarprocesser(std::shared_ptr<set_base> gset, std::string site,
                                   base_log spdlog, base_data* data,
                                   base_time _beg, base_time _end)
        : baseprocesser(gset, spdlog, site, LIDAR_NODE, _beg, _end),
          lidar_base(_gset.get()),
          _lidardata(dynamic_cast<lidar_data*>(data))
    {
        beg.from_secs(dynamic_cast<set_lidar*>(_gset.get())->start());
        end.from_secs(dynamic_cast<set_lidar*>(_gset.get())->end());
        TimeStamp = beg;

        set_lidar* lset = dynamic_cast<set_lidar*>(_gset.get());
        _scan_type = lset->scan_type();
        _feat_cfg.n_scans = lset->n_scans();
        _feat_cfg.scan_period = (lset->freq() > 0) ? 1.0 / lset->freq() : 0.1;
        _feat_cfg.close_threshold = lset->close_threshold();
        _feat_cfg.max_edge = lset->max_edge();
        _feat_cfg.max_plane = lset->max_plane();
        _feat_cfg.k_neighbors = lset->feature_knn();
        _feat_cfg.voxel_leaf = lset->feature_voxel_leaf();
        _feat_cfg.intensity_is_time = lset->intensity_is_time();

        _extractor = create_lidar_feature_extractor(_scan_type, _feat_cfg);

        _use_lidar_factor = lset->use_lidar_factor();
        _estimate_extrinsic = lset->estimate_extrinsic();
        _map_kf_size = lset->map_keyframe_size();
        _map_search_radius = lset->map_search_radius();
        _knn = kKnn;

        _R_bl = R_lidar_imu.transpose();
        _t_bl = t_lidar_imu;

        const double sigma = std::sqrt(std::max(scan_observation_noise, 1e-8));
        _surf_sqrt_info = 1.0 / std::max(sigma, 1e-3);
        _edge_sqrt_info = _surf_sqrt_info;

        _map_surf_cloud.reset(new CloudType());
        _map_edge_cloud.reset(new CloudType());

        _initExtrinsicBlock();
        _initGlobalMap(lset);
    }

    lidarprocesser::~lidarprocesser()
    {
        if (_extractor)
        {
            delete _extractor;
            _extractor = nullptr;
        }
    }

    void lidarprocesser::_initExtrinsicBlock()
    {
        _init_t_bl = _t_bl;
        _init_q_bl = Eigen::Quaterniond(_R_bl);
        _init_q_bl.normalize();

        _para_ex[0] = _init_t_bl.x();
        _para_ex[1] = _init_t_bl.y();
        _para_ex[2] = _init_t_bl.z();
        _para_ex[3] = _init_q_bl.x();
        _para_ex[4] = _init_q_bl.y();
        _para_ex[5] = _init_q_bl.z();
        _para_ex[6] = _init_q_bl.w();
    }

    void lidarprocesser::_initGlobalMap(set_lidar* lset)
    {
        _build_global_map = lset->build_map();

        lidar_global_map_config cfg;
        cfg.store_leaf = lset->global_map_store_leaf();
        cfg.output_leaf = lset->global_map_leaf();
        cfg.color_mode = str2mapcolor(lset->global_map_color());
        cfg.max_range = lset->global_map_max_range();
        cfg.ground_cell = lset->global_map_ground_cell();
        _map_display_period = lset->map_display_period();
        _deskew_max_wait = lset->lidar_deskew_max_wait();
        _lidar_proc_freq = lset->lidar_proc_freq();
        const double max_pts = lset->global_map_max_points();
        if (max_pts > 0.0)
            cfg.max_stored_points = static_cast<size_t>(max_pts);
        _global_map.setConfig(cfg);
        _global_map_output = lset->global_map_output();

        if (_build_global_map)
        {
            std::cout << "[MAP] fgo global mapping enabled: color="
                      << mapcolor2str(cfg.color_mode)
                      << " store_leaf=" << std::fixed << std::setprecision(3)
                      << cfg.store_leaf << " m, ground_cell="
                      << cfg.ground_cell << " m, display_period="
                      << _map_display_period << ", deskew_max_wait=" << _deskew_max_wait << " s, proc_freq=" << _lidar_proc_freq << " Hz, output="
                      << _global_map_output << std::endl;
        }
    }

    void lidarprocesser::updateMapCorrections(const std::vector<map_kf_pose>& pg_kfs)
    {
        if (!_build_global_map || pg_kfs.empty() || _global_map.keyframeCount() == 0)
            return;

        const size_t changed = _global_map.updateCorrections(pg_kfs);
        if (changed > 0)
        {
            std::cout << "[MAP] pose-graph correction applied to " << changed
                      << "/" << _global_map.keyframeCount()
                      << " map keyframes" << std::endl;
        }
    }

    bool lidarprocesser::saveGlobalMap(const std::string& path) const
    {
        if (!_build_global_map)
            return false;
        return _global_map.saveToFile(path, true);
    }

    bool lidarprocesser::_init()
    {
        if (_lidardata == nullptr)
        {
            std::cerr << "[LIDAR] disabled: <integration><Lidar Type=\"ON\"> is set "
                         "but no lidar data handler was created" << std::endl;
            return false;
        }
        return true;
    }

    // ================================================================
    // input
    // ================================================================
    bool lidarprocesser::_time_valid(base_time inst)
    {
        double lidar_t = 0.0;

        if (_lidardata && _lidardata->load(inst.sow() + inst.dsec(), lidar_t, _lidar_path)) {
            TimeStamp = base_time(TimeStamp.gwk(), lidar_t);
            return true;
        }

        return false;
    }

    bool lidarprocesser::load_data()
    {
        if (_lidardata == nullptr)
            return false;
        lidarproc->load_lidarobs(TimeStamp.sow() + TimeStamp.dsec(), _lidar_path);
        return true;
    }

    bool lidarprocesser::_readSweep(CloudPtr& cloud, std::vector<double>* t_sec,
                                    LIDAR_POINT_TIME_KIND* t_kind)
    {
        if (t_sec) t_sec->clear();
        if (t_kind) *t_kind = LPT_UNKNOWN;
        const std::string& path = lidarproc->cur_lidar_path.lidar_path;
        if (path.empty())
            return false;

        if (path.find("pcd") != std::string::npos)
            cloud = lidarproc->readPCDData(const_cast<std::string&>(path));
        else
            cloud = lidarproc->readKittiBinData(path, t_sec, t_kind);

        return cloud && !cloud->empty();
    }

    // ================================================================
    // body pose interpolation (window nodes + IMU pre-integration)
    // ================================================================
    bool lidarprocesser::_interpolateBodyPose(double t, SO3& R_e_b, Triple& t_e_b)
    {
        const int n = _fgo_info->rover_count;
        if (n <= 0)
            return false;

        // ============ DBG-B: 姿态查询是否被窗口边界截断 ============
        static long qTotal = 0, qLeft = 0, qRight = 0;
        ++qTotal;
        if (t <= _fgo_info->_Time[0]) ++qLeft;
        if (t >= _fgo_info->_Time[n - 1]) ++qRight;
        if (qTotal % 20000 == 0)
            std::cout << "[DBG-B] pose queries=" << qTotal << "  clamped_left=" << qLeft << "  clamped_right=" << qRight << "  (right>0 说明扫描后半段无姿态、deskew 退化为常数)\n";

        // clamp outside the window
        if (t <= _fgo_info->_Time[0])
        {
            R_e_b = _fgo_info->_Rs[0];
            t_e_b = _fgo_info->_Ps[0];
            return true;
        }
        if (t >= _fgo_info->_Time[n - 1])
        {
            R_e_b = _fgo_info->_Rs[n - 1];
            t_e_b = _fgo_info->_Ps[n - 1];
            return true;
        }

        int j = 1;
        while (j < n && _fgo_info->_Time[j] < t)
            j++;
        if (j >= n)
            j = n - 1;

        const int i = j - 1;
        const double t0 = _fgo_info->_Time[i];
        const double dt = _fgo_info->_Time[j] - t0;
        if (dt <= 1e-9)
        {
            R_e_b = _fgo_info->_Rs[i];
            t_e_b = _fgo_info->_Ps[i];
            return true;
        }

        IntegrationBase* pre = _fgo_info->_pre_integrations[j];
        if (!pre || pre->dt_buf.empty() || pre->sum_dt <= 0.0)
        {
            // linear fallback
            const double a = std::min(std::max((t - t0) / dt, 0.0), 1.0);
            R_e_b = _fgo_info->_Rs[i];
            t_e_b = (1.0 - a) * _fgo_info->_Ps[i] + a * _fgo_info->_Ps[j];
            return true;
        }

        // partial IMU pre-integration up to the query time
        IntegrationBase partial(pre->linearized_acc, pre->linearized_gyr,
                                pre->linearized_ba, pre->linearized_bg);
        partial.init_ins(_fgo_info->_acc_n, _fgo_info->_acc_w,
                         _fgo_info->_gyr_n, _fgo_info->_gyr_w,
                         _fgo_info->_gravity);

        const double target = t - t0;
        double acc = 0.0;
        for (size_t k = 0; k < pre->dt_buf.size(); k++)
        {
            if (acc + pre->dt_buf[k] > target + 1e-9)
                break;
            partial.push_back(pre->dt_buf[k], pre->acc_buf[k], pre->gyr_buf[k]);
            acc += pre->dt_buf[k];
        }

        const double D = std::min(acc, std::max(target, 0.0));
        R_e_b = _fgo_info->_Rs[i] * partial.delta_q.toRotationMatrix();
        t_e_b = _fgo_info->_Ps[i] + _fgo_info->_Vs[i] * D
                - 0.5 * _fgo_info->_gravity * D * D
                + _fgo_info->_Rs[i] * partial.delta_p;
        return true;
    }

    // ================================================================
    // local feature map
    // ================================================================
    bool lidarprocesser::_poseOfMapKeyframe(const MapKeyFrame& kf, SO3& R_e_b,
                                            Triple& t_e_b) const
    {
        if (kf.node >= 0 && kf.node < _fgo_info->rover_count)
        {
            R_e_b = _fgo_info->_Rs[kf.node];
            t_e_b = _fgo_info->_Ps[kf.node];
            return true;
        }
        R_e_b = kf.R_e_b;
        t_e_b = kf.t_e_b;
        return true;
    }

    void lidarprocesser::_buildLocalMap()
    {
        _map_surf_cloud->clear();
        _map_edge_cloud->clear();

        // Only the newest '_map_kf_size' keyframes participate in the
        // association submap.  The deque itself is kept longer (see
        // _pushMapKeyframe) so that a keyframe cannot be dropped before its
        // node leaves the window and its cloud reaches the global map.
        const size_t used = std::min<size_t>(
            _map_kfs.size(), static_cast<size_t>(std::max(_map_kf_size, 1)));
        for (size_t ki = _map_kfs.size() - used; ki < _map_kfs.size(); ki++)
        {
            const MapKeyFrame& kf = _map_kfs[ki];
            SO3 R;
            Triple t;
            _poseOfMapKeyframe(kf, R, t);

            for (const Triple& p : kf.surf)
            {
                PointType pt;
                toXYZ(R * p + t, pt);
                _map_surf_cloud->push_back(pt);
            }
            for (const Triple& p : kf.edge)
            {
                PointType pt;
                toXYZ(R * p + t, pt);
                _map_edge_cloud->push_back(pt);
            }
        }

        _map_surf_cloud->width = static_cast<uint32_t>(_map_surf_cloud->size());
        _map_surf_cloud->height = 1;
        _map_edge_cloud->width = static_cast<uint32_t>(_map_edge_cloud->size());
        _map_edge_cloud->height = 1;

        if (!_map_surf_cloud->empty())
            _kd_surf.setInputCloud(_map_surf_cloud);
        if (!_map_edge_cloud->empty())
            _kd_edge.setInputCloud(_map_edge_cloud);
    }

    void lidarprocesser::_pushMapKeyframe(int node, double time,
                                          const std::vector<Triple>& surf_b,
                                          const std::vector<Triple>& edge_b,
                                          const CloudPtr& cloud_lidar)
    {
        MapKeyFrame kf;
        kf.node = node;
        kf.time = time;
        kf.surf = surf_b;
        kf.edge = edge_b;
        kf.cloud = cloud_lidar;

        if (node >= 0 && node < _fgo_info->rover_count)
        {
            kf.R_e_b = _fgo_info->_Rs[node];
            kf.t_e_b = _fgo_info->_Ps[node];
        }

        _map_kfs.push_back(kf);

        // An entry must survive from the moment it is attached (node index up
        // to window_size-1) until its node leaves the window, so the deque cap
        // is deliberately larger than the association submap size.  If the cap
        // is hit anyway (slow node rate with a fast lidar), the oldest pending
        // entry is pushed to the global map *now* instead of being dropped,
        // using its still valid live pose - otherwise those keyframes would
        // silently disappear from the map.
        const int keep = std::max(_map_kf_size, 8);
        while (static_cast<int>(_map_kfs.size()) > keep)
        {
            const MapKeyFrame& front = _map_kfs.front();
            if (_build_global_map && front.cloud && !front.cloud->empty() &&
                front.node >= 0 && front.node < _fgo_info->rover_count)
            {
                const SO3& R_e_b = _fgo_info->_Rs[front.node];
                const Triple& t_e_b = _fgo_info->_Ps[front.node];
                _mapInsertKeyframe(front.time, R_e_b * _R_bl,
                                   t_e_b + R_e_b * _t_bl, front.cloud);
            }
            _map_kfs.pop_front();
        }
    }

    void lidarprocesser::_mapInsertKeyframe(double time, const SO3& R_wl,
                                            const Triple& t_wl, const CloudPtr& cloud)
    {
        // Put the entry in the corrected frame right away: the full re-match of
        // the map now only runs when the pose graph re-optimizes (loop
        // closure), so an entry stored in between would otherwise keep its raw
        // window pose until the next loop.
        SO3 dR = SO3::Identity();
        Triple dt = Triple::Zero();
        const bool stored = (_pose_correction && _pose_correction(time, dR, dt))
            ? _global_map.addKeyframe(time, R_wl, t_wl, cloud, dR, dt)
            : _global_map.addKeyframe(time, R_wl, t_wl, cloud);
        if (!stored)
            return;

        // Incremental GLFW preview: the whole map is far too dense, so only
        // every '_map_display_period'-th keyframe is handed to the viewer.  The
        // viewer owns the display frame and colours the points by height.
        if (_map_display_period <= 0)
            return;
        if (++_map_kf_insertions % static_cast<size_t>(_map_display_period) != 0)
            return;

        std::vector<Triple> pts;
        if (_global_map.keyframeCloudEcef(_global_map.keyframeCount() - 1, pts) &&
            !pts.empty())
        {
            _map_display_pending.swap(pts);
            _map_display_ready = true;
        }
    }

    bool lidarprocesser::takeMapDisplayCloud(std::vector<Triple>& out)
    {
        if (!_map_display_ready)
            return false;
        out.swap(_map_display_pending);
        _map_display_pending.clear();
        _map_display_ready = false;
        return true;
    }

    // ================================================================
    // data association
    // ================================================================
    int lidarprocesser::_associate(const lidar_feature_set& comp, int node)
    {
        if (_map_surf_cloud->empty() && _map_edge_cloud->empty())
            return 0;

        const SO3 R_e_b = _fgo_info->_Rs[node];
        const Triple t_e_b = _fgo_info->_Ps[node];

        const double radius2 = _map_search_radius * _map_search_radius;
        int added = 0;

        std::vector<int> nnIdx;
        std::vector<float> nnDist2;

        // ---- point to plane ------------------------------------------
        for (const lidar_feature_point& f : comp.plane)
        {
            const Triple p_b = _R_bl * f.p + _t_bl;
            const Triple p_w = R_e_b * p_b + t_e_b;

            PointType query;
            toXYZ(p_w, query);

            if (_map_surf_cloud->empty())
                break;
            const int found = _kd_surf.nearestKSearch(query, _knn, nnIdx, nnDist2);
            if (found < kMapPointMin)
                continue;

            Triple mean = Triple::Zero();
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_surf_cloud->points[nnIdx[k]];
                mean += Triple(mp.x, mp.y, mp.z);
            }
            mean /= static_cast<double>(found);

            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_surf_cloud->points[nnIdx[k]];
                const Triple d = Triple(mp.x, mp.y, mp.z) - mean;
                cov += d * d.transpose();
            }
            cov /= static_cast<double>(found);

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
            const Eigen::Vector3d& lam = es.eigenvalues();
            if (!(lam(0) < kPlanarRatio * lam(1)) || lam(1) <= 0.0)
                continue;

            Eigen::Vector3d n = es.eigenvectors().col(0);
            if (n.dot(p_w - t_e_b) > 0.0)
                n = -n;

            LidarSurfObs obs;
            obs.node = node;
            obs.p_l = f.p;
            obs.n_w = n;
            obs.d_w = n.dot(mean);
            obs.sqrt_info = _surf_sqrt_info;
            _surf_obs.push_back(obs);
            added++;
        }

        while (_surf_obs.size() > kMaxSurfObs)
            _surf_obs.erase(_surf_obs.begin());

        // ---- point to line -------------------------------------------
        for (const lidar_feature_point& f : comp.edge)
        {
            const Triple p_b = _R_bl * f.p + _t_bl;
            const Triple p_w = R_e_b * p_b + t_e_b;

            PointType query;
            toXYZ(p_w, query);

            if (_map_edge_cloud->empty())
                break;
            const int found = _kd_edge.nearestKSearch(query, _knn, nnIdx, nnDist2);
            if (found < kMapPointMin)
                continue;

            Triple mean = Triple::Zero();
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_edge_cloud->points[nnIdx[k]];
                mean += Triple(mp.x, mp.y, mp.z);
            }
            mean /= static_cast<double>(found);

            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_edge_cloud->points[nnIdx[k]];
                const Triple d = Triple(mp.x, mp.y, mp.z) - mean;
                cov += d * d.transpose();
            }
            cov /= static_cast<double>(found);

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
            const Eigen::Vector3d& lam = es.eigenvalues();
            if (!(lam(2) > kLineRatio * lam(1)) || lam(2) <= 0.0)
                continue;

            const Eigen::Vector3d dir = es.eigenvectors().col(2).normalized();

            LidarEdgeObs obs;
            obs.node = node;
            obs.p_l = f.p;
            obs.A_w = mean + 0.5 * dir;
            obs.B_w = mean - 0.5 * dir;
            obs.sqrt_info = _edge_sqrt_info;
            _edge_obs.push_back(obs);
            added++;
        }

        while (_edge_obs.size() > kMaxEdgeObs)
            _edge_obs.erase(_edge_obs.begin());

        return added;
    }

    // ================================================================
    // epoch
    // ================================================================
    int lidarprocesser::ProcessOneEpoch(int vis_node, double vis_time)
    {
        // The sweep is consumed either for the measurement factors or for the
        // global map; only skip the epoch when neither is enabled.
        if (!_use_lidar_factor && !_build_global_map)
            return 0;
        if (_extractor == nullptr || _lidardata == nullptr)
            return 0;
        if (_fgo_info->rover_count <= 0)
            return 0;

        (void)vis_node; (void)vis_time;   // the batch is mounted on the NEWEST node

        // ---- 1) processing rate limit ---------------------------------
        // The sensor delivers more sweeps than the map needs (e.g. 10 Hz data,
        // 2 Hz processing): the extra files are dropped here, before they are
        // even read from disk.
        const double t_arrive = TimeStamp.sow() + TimeStamp.dsec();
        if (_lidar_proc_freq > 1e-6 && _last_processed_t > 0.0 &&
            (t_arrive - _last_processed_t) < 1.0 / _lidar_proc_freq - 1e-6)
            return 0;

        // ---- 2) queue the new sweep -----------------------------------
        {
            CloudPtr sweep;
            std::vector<double> sweep_t;
            LIDAR_POINT_TIME_KIND sweep_kind = LPT_UNKNOWN;
            if (_readSweep(sweep, &sweep_t, &sweep_kind) && sweep && !sweep->empty())
            {
                pending_sweep ps;
                ps.cloud = sweep;
                ps.t_beg = t_arrive;
                ps.t_sec.swap(sweep_t);
                ps.kind = sweep_kind;
                _pending_sweeps.push_back(ps);
                _last_processed_t = t_arrive;
            }
        }

        if (_pending_sweeps.empty())
            return 0;

        // ---- 3) collect what belongs to the newest keyframe node -------
        // Every sweep that ENDED before that node is compensated into its epoch
        // and merged into ONE map keyframe: the batch is mounted on the later
        // node.  Sweeps reaching beyond it wait for the next keyframe.
        const int n = _fgo_info->rover_count;
        const int node = n - 1;
        const double t_ref = _fgo_info->_Time[node];

        const auto sweep_span = [&](const pending_sweep& ps)
        {
            double m = _feat_cfg.scan_period;
            if (!ps.t_sec.empty())
            {
                m = 0.0;
                for (double v : ps.t_sec) if (v > m) m = v;
            }
            return m;
        };

        // do not hold sweeps for ever when the pose window stalls (standstill /
        // no new keyframe): flush them late rather than not at all
        const double front_end = _pending_sweeps.front().t_beg +
                                 sweep_span(_pending_sweeps.front());
        const bool stalled = (t_ref - front_end > _deskew_max_wait);
        if (stalled && !_deskew_warned)
        {
            _deskew_warned = true;
            std::cout << "[LIDAR][WARN] pose window stalled, flushing " << (t_ref - front_end)
                      << " s late (sweep deskew coverage incomplete)" << std::endl;
        }

        std::vector<pending_sweep> batch;
        while (!_pending_sweeps.empty())
        {
            pending_sweep& ps = _pending_sweeps.front();
            const double t_end = ps.t_beg + sweep_span(ps);
            if (t_end > t_ref + 1e-6 && !stalled)
                break;                       // belongs to a later keyframe

            batch.push_back(pending_sweep());
            pending_sweep& dst = batch.back();
            dst.cloud = ps.cloud;
            dst.t_beg = ps.t_beg;
            dst.t_sec.swap(ps.t_sec);
            dst.kind = ps.kind;
            _pending_sweeps.pop_front();
        }

        if (batch.empty())
            return 0;

        // ---- 4) deskew + associate every sweep of the batch -----------
        const auto lookup = [this](double t, SO3& R, Triple& P) -> bool
        {
            return _interpolateBodyPose(t, R, P);
        };

        std::vector<Triple> surf_b, edge_b;
        CloudPtr merged;
        int    added = 0;
        double max_move = 0.0;
        size_t raw_pts = 0, merged_pts = 0;

        for (pending_sweep& ps : batch)
        {
            std::vector<double> t_rel;
            if (!ps.t_sec.empty())
            {
                t_rel.resize(ps.t_sec.size());
                if (ps.kind == LPT_ABSOLUTE)
                {
                    const double sow_beg = unix_to_gps_sow(ps.t_sec.front());
                    for (size_t i = 0; i < ps.t_sec.size(); i++)
                        t_rel[i] = gps_sow_diff(unix_to_gps_sow(ps.t_sec[i]), sow_beg);
                }
                else
                {
                    for (size_t i = 0; i < ps.t_sec.size(); i++)
                        t_rel[i] = ps.t_sec[i];
                }
            }

            lidar_feature_set raw;
            if (!_extractor->extract(ps.cloud, ps.t_beg, raw, t_rel.empty() ? nullptr : &t_rel))
                continue;

            lidar_feature_set comp;
            if (!lidar_deskew(raw, t_ref, lookup, _R_bl, _t_bl, comp))
                continue;

            if (_use_lidar_factor)
            {
                _buildLocalMap();
                added += _associate(comp, node);
                for (const lidar_feature_point& f : comp.plane)
                    surf_b.push_back(_R_bl * f.p + _t_bl);
                for (const lidar_feature_point& f : comp.edge)
                    edge_b.push_back(_R_bl * f.p + _t_bl);
            }
            if (_build_global_map && comp.cloud && !comp.cloud->empty())
            {
                if (!merged) merged.reset(new CloudType());
                *merged += *comp.cloud;
                merged_pts += comp.cloud->size();
            }
            raw_pts += raw.cloud ? raw.cloud->size() : 0;
            for (size_t k = 0; k < raw.plane.size() && k < comp.plane.size(); ++k)
            {
                const double d = (comp.plane[k].p - raw.plane[k].p).norm();
                if (d > max_move) max_move = d;
            }
        }

        // one map keyframe per vision node: merged cloud + merged features
        _pushMapKeyframe(node, t_ref, surf_b, edge_b, merged);
        _first_sweep = false;

        std::cout << "[LIDAR] batch: node=" << node << " sweeps=" << batch.size()
                  << " t=[" << std::fixed << std::setprecision(3) << batch.front().t_beg
                  << ", " << t_ref << "]"
                  << " raw_pts=" << raw_pts << " merged_pts=" << merged_pts
                  << " max_deskew_move=" << max_move << " m"
                  << " -> obs: edge=" << _edge_obs.size() << " surf=" << _surf_obs.size()
                  << " (+" << added << ")" << std::endl;

        return (added > 0) ? LIDAR_MEAS : 0;
    }

    // ================================================================
    // FGO interface
    // ================================================================
    void lidarprocesser::_fgo_vector_to_double()
    {
        _para_ex[0] = _t_bl.x();
        _para_ex[1] = _t_bl.y();
        _para_ex[2] = _t_bl.z();

        Eigen::Quaterniond q(_R_bl);
        q.normalize();
        _para_ex[3] = q.x();
        _para_ex[4] = q.y();
        _para_ex[5] = q.z();
        _para_ex[6] = q.w();
    }

    void lidarprocesser::_fgo_double_to_vector()
    {
        _t_bl = Triple(_para_ex[0], _para_ex[1], _para_ex[2]);

        Eigen::Quaterniond q(_para_ex[6], _para_ex[3], _para_ex[4], _para_ex[5]);
        q.normalize();
        _R_bl = q.toRotationMatrix();
    }

    void lidarprocesser::_addResidualBlocks(ceres::Problem& problem)
    {
        if (!_use_lidar_factor)
            return;

        // The extrinsic block has to exist in every solve that may carry lidar
        // residuals, including the ones where this epoch produced none, because
        // the marginalization prior references it.
        problem.AddParameterBlock(_para_ex, SIZE_POSE,
                                  new PoseLocalParameterization());
        if (!_estimate_extrinsic)
        {
            problem.SetParameterBlockConstant(_para_ex);
        }
        else
        {
            // keep the online extrinsic calibration near its initial value
            InitialPoseFactor* prior = new InitialPoseFactor(_init_t_bl, _init_q_bl);
            prior->sqrt_info = 0.1 * Eigen::Matrix<double, 6, 6>::Identity();
            problem.AddResidualBlock(prior, NULL, _para_ex);
        }

        if (_surf_obs.empty() && _edge_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(1.0);

        for (const LidarSurfObs& obs : _surf_obs)
        {
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;

            LidarPlaneFactor* f = new LidarPlaneFactor(obs.p_l, obs.n_w, obs.d_w,
                                                       obs.sqrt_info);
            problem.AddResidualBlock(f, loss,
                                     _fgo_info->_para_pose[obs.node], _para_ex);
        }

        for (const LidarEdgeObs& obs : _edge_obs)
        {
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;

            LidarEdgeFactor* f = new LidarEdgeFactor(obs.p_l, obs.A_w, obs.B_w,
                                                     obs.sqrt_info);
            problem.AddResidualBlock(f, loss,
                                     _fgo_info->_para_pose[obs.node], _para_ex);
        }
    }

    void lidarprocesser::_addMarginInfo()
    {
        // The extrinsic block keeps its address across the window slide, the
        // same way the visual extrinsic does.
        _fgo_info->addr_shift[reinterpret_cast<long>(_para_ex)] = _para_ex;

        if (!_fgo_info->time_to_margin())
            return;
        if (_surf_obs.empty() && _edge_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(1.0);

        for (const LidarSurfObs& obs : _surf_obs)
        {
            if (obs.node != 0)
                continue;

            LidarPlaneFactor* f = new LidarPlaneFactor(obs.p_l, obs.n_w, obs.d_w,
                                                       obs.sqrt_info);
            ResidualBlockInfo* info = new ResidualBlockInfo(
                f, loss,
                std::vector<double*>{_fgo_info->_para_pose[0], _para_ex},
                std::vector<int>{0});
            _fgo_info->marginalization_info->addResidualBlockInfo(info);
        }

        for (const LidarEdgeObs& obs : _edge_obs)
        {
            if (obs.node != 0)
                continue;

            LidarEdgeFactor* f = new LidarEdgeFactor(obs.p_l, obs.A_w, obs.B_w,
                                                     obs.sqrt_info);
            ResidualBlockInfo* info = new ResidualBlockInfo(
                f, loss,
                std::vector<double*>{_fgo_info->_para_pose[0], _para_ex},
                std::vector<int>{0});
            _fgo_info->marginalization_info->addResidualBlockInfo(info);
        }
    }

    void lidarprocesser::slide_window()
    {
        // NOTE: another worker (the INS one) has already shifted the window by
        // now, so the pose of the leaving keyframe comes from the FGO layer via
        // setLeavingKeyframePose() rather than from _Rs[0].
        const bool node_left = _leave_valid;

        // Nothing to do when the FGO layer did not actually move the window:
        // the node indices still refer to the same slots.
        if (!node_left)
            return;

        if (_build_global_map)
        {
            // All sweeps attached to that node were deskewed onto the same
            // epoch and live in the same lidar frame, so they concatenate.
            CloudPtr merged;
            double kf_time = -1.0;
            for (const MapKeyFrame& kf : _map_kfs)
            {
                if (kf.node != 0 || !kf.cloud || kf.cloud->empty())
                    continue;
                if (!merged)
                {
                    merged.reset(new CloudType());
                    kf_time = kf.time;
                }
                *merged += *kf.cloud;
            }

            if (merged && !merged->empty())
            {
                // lidar pose: R_wl = R_wb * R_b_l , t_wl = t_wb + R_wb * t_b_l
                const SO3 R_wl = _leave_R * _R_bl;
                const Triple t_wl = _leave_t + _leave_R * _t_bl;
                _mapInsertKeyframe(kf_time, R_wl, t_wl, merged);
            }
        }

        // The map keyframes always follow the window, whether or not this
        // epoch produced new residuals.
        for (MapKeyFrame& kf : _map_kfs)
        {
            if (kf.node == 0 && node_left)
            {
                // freeze the pose of the keyframe that leaves the window
                kf.R_e_b = _leave_R;
                kf.t_e_b = _leave_t;
            }
            kf.node--;
        }

        _leave_valid = false;

        for (LidarSurfObs& obs : _surf_obs)
            obs.node--;
        for (LidarEdgeObs& obs : _edge_obs)
            obs.node--;

        _surf_obs.erase(std::remove_if(_surf_obs.begin(), _surf_obs.end(),
            [](const LidarSurfObs& o) { return o.node < 0; }), _surf_obs.end());
        _edge_obs.erase(std::remove_if(_edge_obs.begin(), _edge_obs.end(),
            [](const LidarEdgeObs& o) { return o.node < 0; }), _edge_obs.end());
    }

}  // namespace hwa_fgo
