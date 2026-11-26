#include "hwa_fgo_lidarprocesser.h"
#include "hwa_set_lidar.h"
#include "hwa_base_globaltrans.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

using namespace std;

namespace hwa_fgo
{
    namespace
    {
        const int    kKnn = 5;             ///< neighbours used for the plane / line fit
        const double kPlanarRatio = 0.10;  ///< l0 / l1 below this -> planar
        const double kLineRatio = 5.0;     ///< l2 / l1 above this -> line-like
        const double kMapPointMin = 5;     ///< minimum neighbours for a fit
        const double kAssocRadiusGain = 0.02;
        const double kAssocMaxResidual = 0.5;
        const size_t kAssocMaxObsPerNode = 200;
        const double kAssocSubmapRadius = 50.0;
        const double kAssocSubmapRecent = 10.0;
        const size_t kAssocSubmapMaxKf = 60;
        // Recent active keyframes are already expressed by the current window
        // poses and provide the local geometry needed by a new sweep.
        const bool kAssocMapFrozenOnly = false;
        const double kAssocDenseLeaf = 0.3;
        const size_t kAssocDenseMax = 6000;   ///< cap per keyframe
        const double kEdgeSigmaRatio = 2.0;  ///< sigma(point-line) = kEdgeSigmaRatio * sigma(point-plane)
        const double kHuberSigma = 3.0;      ///< Huber switch of the lidar residuals, in units of sigma
        const double kPlaneValidDist = 0.2;  ///< all neighbours must lie this close to the fitted plane [m]
        const double kLineMinExtent = 0.2;   ///< minimum along-line extent of the fit [m]
        const size_t kMaxSurfObs = 4000;
        const size_t kMaxEdgeObs = 1500;
        const int    kMaxRawSweepsPerKeyframe = 8;
        const double kRedeskewRotDeg = 0.02;
        const double kRedeskewPosM = 0.002;
        const size_t kPlacedVoxelMax = 500000;
        const size_t kPendingSweepMaxCount = 64;
        const double kPendingSweepMaxAge = 1.0;
        const double kSweepMatchTimeEps = 1e-4;

        inline void toXYZ(const Triple& p, PointType& out)
        {
            out.x = static_cast<float>(p.x());
            out.y = static_cast<float>(p.y());
            out.z = static_cast<float>(p.z());
            out.intensity = 0.0f;
        }

        inline void appendFeaturePoints(const lidar_feature_set& comp, CloudType& out)
        {
            out.reserve(out.size() + comp.plane.size() + comp.edge.size());
            for (const lidar_feature_point& f : comp.plane)
            {
                PointType q; toXYZ(f.p, q); out.push_back(q);
            }
            for (const lidar_feature_point& f : comp.edge)
            {
                PointType q; toXYZ(f.p, q); out.push_back(q);
            }
        }

        inline bool str2featurepoints(const std::string& s)
        {
            std::string t = s;
            std::transform(t.begin(), t.end(), t.begin(), ::toupper);
            return (t == "FEATURES" || t == "FEATURE" || t == "SPARSE");
        }

        inline double msSince(const std::chrono::steady_clock::time_point& t0)
        {
            return std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
        }
    }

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
        _feat_cfg.range_image_cols = lset->range_image_cols();
        _feat_cfg.intensity_is_time = lset->intensity_is_time();

        _extractor = create_lidar_feature_extractor(_scan_type, _feat_cfg);

        _use_lidar_factor = lset->use_lidar_factor();
        _estimate_extrinsic = lset->estimate_extrinsic();
        _map_kf_size = lset->map_keyframe_size();
        _map_search_radius = lset->map_search_radius();
        _map_trans_thresh = lset->keyframe_trans_thresh();
        _map_rot_thresh_deg = lset->keyframe_rot_thresh();
        _knn = kKnn;
        _dt_lidar_imu = lset->dt_lidar_imu();

        _debug_info = lset->lidar_debug();
        hwa_fgo::lidar_debug_enabled() = _debug_info;

        _R_bl = R_lidar_imu;
        _t_bl = t_lidar_imu;

        // A point cannot localise a map plane more precisely than the feature
        // voxel that formed it.
        const double map_sigma_floor = 0.5 * std::max(_feat_cfg.voxel_leaf, 1e-3);
        const double sigma_plane =
            std::max(_fgo_info->_laser_cloud_error, map_sigma_floor);
        const double sigma_edge = kEdgeSigmaRatio * sigma_plane;
        _surf_sqrt_info = 1.0 / sigma_plane;
        _edge_sqrt_info = 1.0 / sigma_edge;

        _map_surf_cloud.reset(new CloudType());
        _map_edge_cloud.reset(new CloudType());

        _initExtrinsicBlock();
        _initGlobalMap(lset);

        std::cout << "[LIDAR] fgo lidar processor: type=" << lidartype2str(_scan_type)
                  << " scans=" << _feat_cfg.n_scans
                  << " sweep=" << std::fixed << std::setprecision(3) << _feat_cfg.scan_period << " s"
                  << " factor=" << (_use_lidar_factor ? "on" : "off")
                  << " estimate_ext=" << (_estimate_extrinsic ? "on" : "off")
                  << " pp=" << (use_pp ? "factor" : "mapping-only")
                  << " scan=" << (use_scan ? "on" : "off")
                  << " attach=sliding_window_nodes"
                  << " range_image=" << _feat_cfg.n_scans << "x"
                  << _feat_cfg.range_image_cols
                  << " sigma=" << std::setprecision(3) << sigma_plane << " m"
                  << " debug=" << (_debug_info ? "on" : "off")
                  << std::endl;
        if (!use_pp && !use_scan)
            std::cout << "[LIDAR][WARN] <use_pp> and <use_scan> are both false; "
                         "no plane/edge lidar residual will be built" << std::endl;
        else if (use_pp)
            std::cout << "[LIDAR][WARN] point-to-plane estimation is enabled against "
                         "a self-generated local map; enable only after independent "
                         "scan-to-map correspondence evaluation" << std::endl;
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
        _feat_cfg.range_image_cols = lset->range_image_cols();
        _feat_cfg.intensity_is_time = lset->intensity_is_time();

        _extractor = create_lidar_feature_extractor(_scan_type, _feat_cfg);

        _use_lidar_factor = lset->use_lidar_factor();
        _estimate_extrinsic = lset->estimate_extrinsic();
        _map_kf_size = lset->map_keyframe_size();
        _map_search_radius = lset->map_search_radius();

        _map_trans_thresh = lset->keyframe_trans_thresh();
        _map_rot_thresh_deg = lset->keyframe_rot_thresh();
        _knn = kKnn;
        _dt_lidar_imu = lset->dt_lidar_imu();

        _debug_info = lset->lidar_debug();
        hwa_fgo::lidar_debug_enabled() = _debug_info;

        _R_bl = R_lidar_imu;
        _t_bl = t_lidar_imu;

        const double map_sigma_floor = 0.5 * std::max(_feat_cfg.voxel_leaf, 1e-3);
        const double sigma_plane =
            std::max(_fgo_info->_laser_cloud_error, map_sigma_floor);
        const double sigma_edge = kEdgeSigmaRatio * sigma_plane;
        _surf_sqrt_info = 1.0 / sigma_plane;
        _edge_sqrt_info = 1.0 / sigma_edge;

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
        cfg.output_enu = str2mapframe_enu(lset->global_map_frame());
        _map_points_features = str2featurepoints(lset->global_map_points());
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
                      << ", points=" << (_map_points_features ? "features" : "all")
                      << ", frame=" << (cfg.output_enu ? "enu(z-up)" : "ecef")
                      << ", store_leaf=" << std::fixed << std::setprecision(3)
                      << cfg.store_leaf << " m, ground_cell="
                      << cfg.ground_cell << " m, display_period="
                      << _map_display_period << ", stale_sweep_wait="
                      << _deskew_max_wait << " s, attach=sliding_window_nodes, output="
                      << _global_map_output << std::endl;
        }
    }

    size_t lidarprocesser::updateMapCorrections(const std::vector<map_kf_pose>& pg_kfs)
    {
        if (!_build_global_map || pg_kfs.empty() || _global_map.keyframeCount() == 0)
            return 0;

        const size_t changed = _global_map.updateCorrections(pg_kfs);
        if (changed > 0)
        {
            std::cout << "[MAP] pose-graph correction applied to " << changed
                      << "/" << _global_map.keyframeCount()
                      << " map keyframes" << std::endl;
        }
        return changed;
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

    bool lidarprocesser::_time_valid(base_time inst)
    {
        double lidar_t = 0.0;

        if (_lidardata && _lidardata->load(inst.sow() + inst.dsec(), lidar_t, _lidar_path, _dt_lidar_imu)) {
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
                                    LIDAR_POINT_TIME_KIND* t_kind,
                                    std::vector<int>* rings)
    {
        if (t_sec) t_sec->clear();
        if (rings) rings->clear();
        if (t_kind) *t_kind = LPT_UNKNOWN;
        const std::string& path = lidarproc->cur_lidar_path.lidar_path;
        if (path.empty())
            return false;

        if (path.find("pcd") != std::string::npos)
            cloud = lidarproc->readPCDData(const_cast<std::string&>(path));
        else
            cloud = lidarproc->readKittiBinData(path, t_sec, t_kind, rings);

        return cloud && !cloud->empty();
    }

    bool lidarprocesser::_interpolateBodyPose(double t, SO3& R_e_b, Triple& t_e_b)
    {
        const int n = _fgo_info->rover_count;
        ++_pose_queries;
        if (n <= 0)
            return false;

        if (t <= _fgo_info->_Time[0])
        {
            ++_pose_clamp_left;
            R_e_b = _fgo_info->_Rs[0];
            t_e_b = _fgo_info->_Ps[0];
            return true;
        }
        if (t >= _fgo_info->_Time[n - 1])
        {
            ++_pose_clamp_right;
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
            ++_pose_fallbacks;
            const double a = std::min(std::max((t - t0) / dt, 0.0), 1.0);
            Eigen::Quaterniond qa(_fgo_info->_Rs[i]);
            Eigen::Quaterniond qb(_fgo_info->_Rs[j]);
            R_e_b = qa.slerp(a, qb).normalized().toRotationMatrix();
            t_e_b = (1.0 - a) * _fgo_info->_Ps[i] + a * _fgo_info->_Ps[j];
            return true;
        }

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
        const double alpha = std::min(1.0, std::max(0.0, (t - t0) / dt));

        const Eigen::Quaterniond q_i(_fgo_info->_Rs[i]);
        const Eigen::Quaterniond q_j(_fgo_info->_Rs[j]);
        const Eigen::Quaterniond q_full(pre->delta_q.normalized());
        // delta R with  delta_q_full * delta_R = R_i^T R_j
        const Eigen::Quaterniond q_res =
            (q_full.conjugate() * q_i.conjugate() * q_j).normalized();
        const double cw = std::min(1.0, std::fabs(q_res.w()));
        const double corr_deg = 2.0 * std::acos(cw) * 57.29577951308232;
        if (corr_deg > _endpoint_rot_deg) _endpoint_rot_deg = corr_deg;

        const Triple p_pred_end = _fgo_info->_Ps[i] + _fgo_info->_Vs[i] * dt - 0.5 * _fgo_info->_gravity * dt * dt + _fgo_info->_Rs[i] * pre->delta_p;
        const Triple dp_res = _fgo_info->_Ps[j] - p_pred_end;
        if (dp_res.norm() > _endpoint_pos_m) _endpoint_pos_m = dp_res.norm();

        Eigen::Quaterniond q_out = q_i * Eigen::Quaterniond(partial.delta_q).normalized() * Eigen::Quaterniond::Identity().slerp(alpha, q_res);
        q_out.normalize();
        R_e_b = q_out.toRotationMatrix();
        t_e_b = _fgo_info->_Ps[i] + _fgo_info->_Vs[i] * D
                - 0.5 * _fgo_info->_gravity * D * D
                + _fgo_info->_Rs[i] * partial.delta_p
                + alpha * dp_res;
        return true;
    }

    bool lidarprocesser::_prepareSweep(const pending_sweep& sweep,
                                       double t_ref,
                                       const lidar_pose_lookup& lookup,
                                       lidar_feature_set& features,
                                       double& max_deskew_move,
                                       double& chain_error,
                                       double& deskew_ms,
                                       double& extract_ms)
    {
        max_deskew_move = 0.0;
        chain_error = -1.0;
        deskew_ms = 0.0;
        extract_ms = 0.0;
        if (!_extractor || !sweep.cloud || sweep.cloud->empty() || !lookup)
            return false;

        const size_t n = sweep.cloud->size();
        std::vector<double> t_rel(n, 0.0);
        if (sweep.t_sec.size() == n)
        {
            if (sweep.kind == LPT_ABSOLUTE)
            {
                const double sow_beg = unix_to_gps_sow(sweep.t_sec.front());
                for (size_t i = 0; i < n; i++)
                    t_rel[i] = gps_sow_diff(
                        unix_to_gps_sow(sweep.t_sec[i]), sow_beg);
            }
            else
            {
                std::copy(sweep.t_sec.begin(), sweep.t_sec.end(), t_rel.begin());
            }
        }
        else if (_feat_cfg.intensity_is_time)
        {
            for (size_t i = 0; i < n; i++)
                t_rel[i] = sweep.cloud->points[i].intensity;
        }
        else
        {
            const double inv = (n > 1) ? 1.0 / static_cast<double>(n - 1) : 0.0;
            for (size_t i = 0; i < n; i++)
                t_rel[i] = _feat_cfg.scan_period * static_cast<double>(i) * inv;
            static bool warned = false;
            if (!warned)
            {
                warned = true;
                std::cout << "[LIDAR][WARN] sweep has no per-point time column; "
                             "using packet order for deskew" << std::endl;
            }
        }

        const auto t_deskew = std::chrono::steady_clock::now();
        CloudPtr deskewed;
        if (!lidar_deskew_cloud(sweep.cloud, t_rel, sweep.t_beg, t_ref,
                                lookup, _R_bl, _t_bl, deskewed))
            return false;
        deskew_ms = msSince(t_deskew);

        if (deskewed && deskewed->size() == sweep.cloud->size())
        {
            SO3 R_ref, R_i;
            Triple t_ref_p, t_i;
            const bool have_ref = lookup(t_ref, R_ref, t_ref_p);
            const size_t stride = std::max<size_t>(1, n / 64);
            for (size_t k = 0; k < n; k += stride)
            {
                const PointType& raw = sweep.cloud->points[k];
                const PointType& dst = deskewed->points[k];
                const double dx = static_cast<double>(dst.x) - raw.x;
                const double dy = static_cast<double>(dst.y) - raw.y;
                const double dz = static_cast<double>(dst.z) - raw.z;
                max_deskew_move =
                    std::max(max_deskew_move, std::sqrt(dx * dx + dy * dy + dz * dz));

                if (!have_ref || !lookup(sweep.t_beg + t_rel[k], R_i, t_i))
                    continue;
                const Triple p_map =
                    R_ref * (_R_bl * Triple(dst.x, dst.y, dst.z) + _t_bl) + t_ref_p;
                const Triple p_direct =
                    R_i * (_R_bl * Triple(raw.x, raw.y, raw.z) + _t_bl) + t_i;
                chain_error = std::max(chain_error, (p_map - p_direct).norm());
            }
        }

        const auto t_extract = std::chrono::steady_clock::now();
        const std::vector<int>* rings =
            (sweep.rings.size() == n) ? &sweep.rings : nullptr;
        const bool ok =
            _extractor->extract(deskewed, t_ref, features, &t_rel, rings,
                                &sweep.cloud);
        extract_ms = msSince(t_extract);
        return ok;
    }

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
        Eigen::Matrix3d dR;
        Triple dt;
        if (_pose_correction && _pose_correction(kf.time, dR, dt))
        {
            R_e_b = dR * R_e_b;
            t_e_b = dR * t_e_b + dt;
        }
        return true;
    }

    void lidarprocesser::_buildLocalMap(const Triple& p_cur, double t_cur)
    {
        const auto t_submap = std::chrono::steady_clock::now();
        _map_surf_cloud->clear();
        _map_edge_cloud->clear();

        size_t used = 0;
        for (size_t ki = _map_kfs.size(); ki-- > 0 && used < kAssocSubmapMaxKf;)
        {
            MapKeyFrame& kf = _map_kfs[ki];
            if (kAssocMapFrozenOnly && _isLiveMapKeyframe(kf))
                continue;
            SO3 R;
            Triple t;
            _poseOfMapKeyframe(kf, R, t);
            const bool recent = (t_cur - kf.time) <= kAssocSubmapRecent;
            const bool nearby = (t - p_cur).norm() <= kAssocSubmapRadius;
            if (!recent && !nearby)
                continue;
            ++used;

            if (!kf.dense_ready)
            {
                kf.dense_ready = true;
                if (kf.cloud && !kf.cloud->empty())
                {
                    std::unordered_map<long long, size_t> seen;
                    for (const PointType& lp : kf.cloud->points)
                    {
                        const Triple p_l(lp.x, lp.y, lp.z);
                        const long long ix = static_cast<long long>(std::floor(p_l.x() / kAssocDenseLeaf));
                        const long long iy = static_cast<long long>(std::floor(p_l.y() / kAssocDenseLeaf));
                        const long long iz = static_cast<long long>(std::floor(p_l.z() / kAssocDenseLeaf));
                        const long long key = (ix * 73856093LL) ^ (iy * 19349663LL) ^ (iz * 83492791LL);
                        if (seen.find(key) != seen.end())
                            continue;
                        seen[key] = kf.dense.size();
                        kf.dense.push_back(_R_bl * p_l + _t_bl);
                        if (kf.dense.size() >= kAssocDenseMax)
                            break;
                    }
                }
            }
            if (!kf.dense.empty())
            {
                for (const Triple& p : kf.dense)
                {
                    PointType pt;
                    toXYZ(R * p + t, pt);
                    _map_surf_cloud->push_back(pt);
                }
            }
            else
            {
                for (const Triple& p : kf.surf)
                {
                    PointType pt;
                    toXYZ(R * p + t, pt);
                    _map_surf_cloud->push_back(pt);
                }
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

        _t_submap += msSince(t_submap);
    }

    void lidarprocesser::_pushMapKeyframe(int node, double time,
                                          const std::vector<Triple>& surf_b,
                                          const std::vector<Triple>& edge_b,
                                          const CloudPtr& cloud_lidar,
                                          const CloudPtr& feature_lidar,
                                          const std::vector<pending_sweep>& raws)
    {
        MapKeyFrame kf;
        kf.node = node;
        kf.time = time;
        kf.surf = surf_b;
        kf.edge = edge_b;
        kf.cloud = cloud_lidar;
        kf.feats = feature_lidar;
        kf.raws = raws;                     // keep the raw sweeps for re-deskew
        if (static_cast<int>(kf.raws.size()) > kMaxRawSweepsPerKeyframe)
        {
            kf.raws.resize(kMaxRawSweepsPerKeyframe);
            kf.raws_lost = true;
        }

        if (node >= 0 && node < _fgo_info->rover_count)
        {
            kf.R_e_b = _fgo_info->_Rs[node];
            kf.t_e_b = _fgo_info->_Ps[node];
            kf.R_ref_used = _fgo_info->_Rs[node];
            kf.t_ref_used = _fgo_info->_Ps[node];
            kf.has_ref_used = true;
        }

        _map_kfs.push_back(kf);

        const int keep = std::max(_map_kf_size, 4 * std::max(_fgo_info->_window_size, 2));
        while (static_cast<int>(_map_kfs.size()) > keep)
        {
            const MapKeyFrame& front = _map_kfs.front();
            if (_build_global_map && front.cloud && !front.cloud->empty() &&
                front.node >= 0 && front.node < _fgo_info->rover_count)
            {
                const SO3& R_e_b = _fgo_info->_Rs[front.node];
                const Triple& t_e_b = _fgo_info->_Ps[front.node];

                CloudPtr placed = front.cloud;
                if (front.has_ref_used)
                {
                    const Eigen::Matrix3d D =
                        front.R_ref_used.transpose() * R_e_b;
                    const double cth = std::min(1.0,
                        std::max(-1.0, (D.trace() - 1.0) * 0.5));
                    if (_debug_info)
                    std::cout << "[MAP] early-insert kf t=" << std::fixed
                              << std::setprecision(3) << front.time
                              << " d_rot=" << std::setprecision(4)
                              << std::acos(cth) * 57.29577951308232
                              << " deg  d_pos="
                              << (t_e_b - front.t_ref_used).norm()
                              << " m" << std::endl;
                    placed = _reanchorCloud(front.cloud, front.R_ref_used,
                                            front.t_ref_used, R_e_b, t_e_b);
                }
                CloudPtr placed_feats = front.feats;
                if (placed_feats && front.has_ref_used)
                    placed_feats = _reanchorCloud(placed_feats, front.R_ref_used,
                                                  front.t_ref_used, R_e_b, t_e_b);
                _mapInsertKeyframe(front.time, R_e_b * _R_bl,
                                   t_e_b + R_e_b * _t_bl, placed, placed_feats);
            }
            _map_kfs.pop_front();
        }
    }

    void lidarprocesser::_foldIntoMapKeyframe(const SO3& R_e_b, const Triple& t_e_b,
                                              const std::vector<Triple>& surf_b,
                                              const std::vector<Triple>& edge_b,
                                              const CloudPtr& cloud_lidar,
                                              const CloudPtr& feature_lidar,
                                              const std::vector<pending_sweep>& raws)
    {
        if (_map_kfs.empty())
            return;

        MapKeyFrame& dst = _map_kfs.back();

        if (dst.has_ref_used)
        {
            if (cloud_lidar && !cloud_lidar->empty())
            {
                CloudPtr moved = _reanchorCloud(cloud_lidar, R_e_b, t_e_b,
                    dst.R_ref_used, dst.t_ref_used);
                if (!dst.cloud)
                    dst.cloud.reset(new CloudType());
                *dst.cloud += *moved;
            }
            if (feature_lidar && !feature_lidar->empty())
            {
                CloudPtr moved_f = _reanchorCloud(feature_lidar, R_e_b, t_e_b,
                                                  dst.R_ref_used, dst.t_ref_used);
                if (!dst.feats)
                    dst.feats.reset(new CloudType());
                *dst.feats += *moved_f;
            }
            const Eigen::Matrix3d R_dst_T = dst.R_ref_used.transpose();
            for (const Triple& p : surf_b)
                dst.surf.push_back(R_dst_T * (R_e_b * p + t_e_b - dst.t_ref_used));
            for (const Triple& p : edge_b)
                dst.edge.push_back(R_dst_T * (R_e_b * p + t_e_b - dst.t_ref_used));
            dst.dense.clear();       // folded sweep added: cache is stale
            dst.dense_ready = false;
        }

        if (!dst.raws_lost)
        {
            for (const pending_sweep& rs : raws)
            {
                if (static_cast<int>(dst.raws.size()) >= kMaxRawSweepsPerKeyframe)
                {
                    dst.raws_lost = true;
                    break;
                }
                dst.raws.push_back(rs);
            }
        }
    }

    bool lidarprocesser::_redeskewMapKeyframe(MapKeyFrame& kf)
    {
        if (!kf.cloud || kf.raws.empty() || kf.raws_lost)
            return false;
        const int n = _fgo_info->rover_count;
        if (n <= 0 || kf.node < 0 || kf.node >= n)
            return false;

        double t_lo = 1e30, t_hi = -1e30;
        for (const pending_sweep& rs : kf.raws)
        {
            t_lo = std::min(t_lo, rs.t_lo);
            t_hi = std::max(t_hi, rs.t_hi);
        }
        if (!(t_lo < t_hi))
            return false;
        if (t_lo < _fgo_info->_Time[0] || t_hi > _fgo_info->_Time[n - 1])
            return false;

        const double t_ref = kf.time;
        const auto lookup = [this](double t, SO3& R, Triple& P) -> bool
        {
            return _interpolateBodyPose(t, R, P);
        };

        CloudPtr merged;
        CloudPtr merged_feats;      // <global_map_points>features only
        std::vector<Triple> surf_b, edge_b;
        for (const pending_sweep& rs : kf.raws)
        {
            lidar_feature_set comp;
            double move = 0.0;
            double chain_error = -1.0;
            double deskew_ms = 0.0;
            double extract_ms = 0.0;
            if (!_prepareSweep(rs, t_ref, lookup, comp, move, chain_error,
                               deskew_ms, extract_ms))
                return false;
            (void)move;
            (void)chain_error;
            (void)deskew_ms;
            (void)extract_ms;
            if (comp.cloud && !comp.cloud->empty())
            {
                if (!merged)
                    merged.reset(new CloudType());
                *merged += *comp.cloud;
            }
            if (_build_global_map && _map_points_features &&
                (!comp.plane.empty() || !comp.edge.empty()))
            {
                if (!merged_feats) merged_feats.reset(new CloudType());
                appendFeaturePoints(comp, *merged_feats);
            }
            for (const lidar_feature_point& f : comp.plane)
                surf_b.push_back(_R_bl * f.p + _t_bl);
            for (const lidar_feature_point& f : comp.edge)
                edge_b.push_back(_R_bl * f.p + _t_bl);
        }
        if (!merged || merged->empty())
            return false;

        kf.cloud = merged;
        if (_map_points_features)
            kf.feats = (merged_feats && !merged_feats->empty()) ? merged_feats
                                                                : CloudPtr();
        kf.surf.swap(surf_b);
        kf.edge.swap(edge_b);
        kf.dense.clear();            // geometry changed: cache is stale
        kf.dense_ready = false;
        kf.R_ref_used = _fgo_info->_Rs[kf.node];
        kf.t_ref_used = _fgo_info->_Ps[kf.node];
        kf.has_ref_used = true;
        return true;
    }

    void lidarprocesser::_mapInsertKeyframe(double time, const SO3& R_wl,
                                            const Triple& t_wl, const CloudPtr& cloud,
                                            const CloudPtr& feature_lidar)
    {
        const auto t_ins = std::chrono::steady_clock::now();
        const CloudPtr& map_cloud =
            (_map_points_features && feature_lidar && !feature_lidar->empty())
            ? feature_lidar : cloud;
        SO3 dR = SO3::Identity();
        Triple dt = Triple::Zero();
        const bool stored = (_pose_correction && _pose_correction(time, dR, dt))
            ? _global_map.addKeyframe(time, R_wl, t_wl, map_cloud, dR, dt)
            : _global_map.addKeyframe(time, R_wl, t_wl, map_cloud);
        if (!stored)
            return;

        _t_insert += msSince(t_ins);

        if (_map_display_period <= 0)
            return;
        if (++_map_kf_insertions % static_cast<size_t>(_map_display_period) != 0)
            return;

        const size_t idx = _global_map.keyframeCount() - 1;
        _map_display_kfs.push_back(idx);       // kept for the refresh path

        std::vector<Triple> pts;
        if (_global_map.keyframeCloudEcef(idx, pts) && !pts.empty())
        {
            _map_display_pending.swap(pts);
            _map_display_ready = true;
        }
    }

    bool lidarprocesser::takeMapDisplayCloud(std::vector<Triple>& out)
    {
        bool replace = false;
        return takeMapDisplayCloud(out, replace);
    }

    bool lidarprocesser::takeMapDisplayCloud(std::vector<Triple>& out, bool& replace)
    {
        replace = false;

        if (_map_display_refresh)
        {
            _map_display_refresh = false;
            _map_display_pending.clear();
            _map_display_ready = false;
            out.clear();
            std::vector<Triple> pts;
            for (size_t idx : _map_display_kfs)
            {
                if (idx >= _global_map.keyframeCount())
                    continue;
                if (!_global_map.keyframeCloudEcef(idx, pts))
                    continue;
                out.insert(out.end(), pts.begin(), pts.end());
            }
            if (out.empty())
                return false;
            replace = true;
            return true;
        }

        if (!_map_display_ready)
            return false;
        out.swap(_map_display_pending);
        _map_display_pending.clear();
        _map_display_ready = false;
        return true;
    }

    int lidarprocesser::_associate(const lidar_feature_set& comp, int node)
    {
        if (_map_surf_cloud->empty() && _map_edge_cloud->empty())
            return 0;

        const SO3 R_e_b = _fgo_info->_Rs[node];
        const Triple t_e_b = _fgo_info->_Ps[node];

        int added = 0;

        std::vector<int> nnIdx;
        std::vector<float> nnDist2;
        std::vector<std::pair<double, LidarSurfObs>> surf_cand;

        // ---- point to plane ------------------------------------------
        for (const lidar_feature_point& f : comp.plane)
        {
            if (!use_pp) break;   // <use_pp> gate: no point-to-plane residual
            const Triple p_b = _R_bl * f.p + _t_bl;
            const Triple p_w = R_e_b * p_b + t_e_b;

            PointType query;
            toXYZ(p_w, query);

            if (_map_surf_cloud->empty())
                break;
            ++_assoc_q_surf;
            const int found = _kd_surf.nearestKSearch(query, _knn, nnIdx, nnDist2);
            if (found < kMapPointMin)
            {
                ++_assoc_rej_surf_knn;
                continue;
            }

            const double range = (p_w - t_e_b).norm();
            const double gate = _map_search_radius + kAssocRadiusGain * range;
            if (gate > _assoc_gate_max) _assoc_gate_max = gate;
            if (nnDist2[found - 1] > gate * gate)
            {
                ++_assoc_rej_surf_rad;
                continue;
            }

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
            {
                ++_assoc_rej_surf_eig;
                continue;
            }

            Eigen::Vector3d n = es.eigenvectors().col(0);

            bool on_plane = true;
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_surf_cloud->points[nnIdx[k]];
                const Triple d = Triple(mp.x, mp.y, mp.z) - mean;
                if (std::fabs(d.dot(n)) > kPlaneValidDist)
                {
                    on_plane = false;
                    break;
                }
            }
            if (!on_plane)
            {
                ++_assoc_rej_surf_plv;
                continue;
            }

            if (n.dot(p_w - t_e_b) > 0.0)
                n = -n;

            const double r = std::fabs(n.dot(p_w) - n.dot(mean));
            if (r > kAssocMaxResidual)
            {
                ++_assoc_rej_surf_res;
                continue;
            }

            LidarSurfObs obs;
            obs.node = node;
            obs.p_l = f.p;

            const Triple n_l = _fgo_info->_local_window ? _fgo_info->_vecToLocal(n) : n;
            const Triple mean_l = _fgo_info->_local_window ? _fgo_info->_toLocal(mean) : mean;
            obs.n_w = n_l;
            obs.d_w = n_l.dot(mean_l);
            obs.sqrt_info = _surf_sqrt_info;
            surf_cand.emplace_back(r, obs);
        }

        if (surf_cand.size() > kAssocMaxObsPerNode)
        {
            std::partial_sort(surf_cand.begin(),
                              surf_cand.begin() +
                                  static_cast<std::ptrdiff_t>(kAssocMaxObsPerNode),
                              surf_cand.end(),
                              [](const std::pair<double, LidarSurfObs>& a,
                                 const std::pair<double, LidarSurfObs>& b)
                              { return a.first < b.first; });
            _assoc_cap_dropped +=
                static_cast<int>(surf_cand.size() - kAssocMaxObsPerNode);
            surf_cand.resize(kAssocMaxObsPerNode);
        }

        for (const std::pair<double, LidarSurfObs>& c : surf_cand)
        {
            _surf_obs.push_back(c.second);
            ++_assoc_res_n;
            _assoc_res_abs += c.first;
            if (c.first > _assoc_res_max) _assoc_res_max = c.first;
        }
        added = static_cast<int>(surf_cand.size());

        while (_surf_obs.size() > kMaxSurfObs)
            _surf_obs.erase(_surf_obs.begin());

        // ---- point to line -------------------------------------------
        for (const lidar_feature_point& f : comp.edge)
        {
            if (!use_scan) break;
            const Triple p_b = _R_bl * f.p + _t_bl;
            const Triple p_w = R_e_b * p_b + t_e_b;

            PointType query;
            toXYZ(p_w, query);

            if (_map_edge_cloud->empty())
                break;
            ++_assoc_q_edge;
            const int found = _kd_edge.nearestKSearch(query, _knn, nnIdx, nnDist2);
            if (found < kMapPointMin)
            {
                ++_assoc_rej_edge_knn;
                continue;
            }

            const double range = (p_w - t_e_b).norm();
            const double gate = _map_search_radius + kAssocRadiusGain * range;
            if (gate > _assoc_gate_max) _assoc_gate_max = gate;
            if (nnDist2[found - 1] > gate * gate)
            {
                ++_assoc_rej_edge_rad;
                continue;
            }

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
            {
                ++_assoc_rej_edge_eig;
                continue;
            }

            const Eigen::Vector3d dir = es.eigenvectors().col(2).normalized();

            double extent = 0.0;
            for (int k = 0; k < found; k++)
            {
                const PointType& mp = _map_edge_cloud->points[nnIdx[k]];
                const Triple d = Triple(mp.x, mp.y, mp.z) - mean;
                extent = std::max(extent, std::fabs(d.dot(dir)));
            }
            if (2.0 * extent < kLineMinExtent)
            {
                ++_assoc_rej_edge_ext;
                continue;
            }

            LidarEdgeObs obs;
            obs.node = node;
            obs.p_l = f.p;

            const Triple A_e = mean + 0.5 * dir;
            const Triple B_e = mean - 0.5 * dir;
            obs.A_w = _fgo_info->_local_window ? _fgo_info->_toLocal(A_e) : A_e;
            obs.B_w = _fgo_info->_local_window ? _fgo_info->_toLocal(B_e) : B_e;
            obs.sqrt_info = _edge_sqrt_info;
            _edge_obs.push_back(obs);
            ++added;
        }

        while (_edge_obs.size() > kMaxEdgeObs)
            _edge_obs.erase(_edge_obs.begin());

        return added;
    }

    int lidarprocesser::ProcessOneEpoch()
    {
        if (!_use_lidar_factor && !_build_global_map)
            return 0;
        if (_extractor == nullptr || _lidardata == nullptr)
            return 0;
        if (_fgo_info->rover_count <= 0)
            return 0;

        const double t_arrive = TimeStamp.sow() + TimeStamp.dsec();
        CloudPtr sweep;
        std::vector<double> sweep_t;
        std::vector<int> sweep_rings;
        LIDAR_POINT_TIME_KIND sweep_kind = LPT_UNKNOWN;
        if (_readSweep(sweep, &sweep_t, &sweep_kind, &sweep_rings) &&
            sweep && !sweep->empty())
        {
            pending_sweep ps;
            ps.cloud = sweep;
            ps.t_beg = t_arrive;
            ps.t_lo = t_arrive;
            ps.t_hi = t_arrive + _feat_cfg.scan_period;
            if (!sweep_t.empty())
            {
                double rel_lo = std::numeric_limits<double>::max();
                double rel_hi = -std::numeric_limits<double>::max();
                if (sweep_kind == LPT_ABSOLUTE)
                {
                    const double sow_beg = unix_to_gps_sow(sweep_t.front());
                    for (double v : sweep_t)
                    {
                        const double rel =
                            gps_sow_diff(unix_to_gps_sow(v), sow_beg);
                        rel_lo = std::min(rel_lo, rel);
                        rel_hi = std::max(rel_hi, rel);
                    }
                }
                else
                {
                    for (double v : sweep_t)
                    {
                        rel_lo = std::min(rel_lo, v);
                        rel_hi = std::max(rel_hi, v);
                    }
                }
                if (rel_lo <= rel_hi)
                {
                    ps.t_lo = t_arrive + rel_lo;
                    ps.t_hi = t_arrive + rel_hi;
                }
            }
            ps.t_sec.swap(sweep_t);
            ps.rings.swap(sweep_rings);
            ps.kind = sweep_kind;
            _pending_sweeps.push_back(std::move(ps));
        }
        if (_pending_sweeps.empty())
            return 0;

        const int window_count = _fgo_info->rover_count;
        const double window_lo = _fgo_info->_Time[0];
        const double window_hi = _fgo_info->_Time[window_count - 1];
        const double max_pending_age =
            std::max(kPendingSweepMaxAge, _deskew_max_wait);
        while (!_pending_sweeps.empty())
        {
            const pending_sweep& front = _pending_sweeps.front();
            const bool outside_window =
                front.t_hi < window_lo - kSweepMatchTimeEps;
            const bool too_old =
                window_hi - front.t_hi > max_pending_age;
            if (!outside_window && !too_old &&
                _pending_sweeps.size() <= kPendingSweepMaxCount)
                break;
            _pending_sweeps.pop_front();
        }

        // ----  match one completed sweep to one window node -----------
        int node = -1;
        std::vector<pending_sweep> batch;
        for (int candidate_node = 0;
             candidate_node < window_count; ++candidate_node)
        {
            const double t_node = _fgo_info->_Time[candidate_node];
            if (_lidar_mounted_node_times.count(t_node) != 0)
                continue;

            size_t best_idx = _pending_sweeps.size();
            double best_center_dt = std::numeric_limits<double>::max();
            for (size_t i = 0; i < _pending_sweeps.size(); ++i)
            {
                const pending_sweep& ps = _pending_sweeps[i];
                const bool covers =
                    ps.t_lo - kSweepMatchTimeEps <= t_node &&
                    t_node <= ps.t_hi + kSweepMatchTimeEps;
                const bool inside_window =
                    ps.t_lo >= window_lo - kSweepMatchTimeEps &&
                    ps.t_hi <= window_hi + kSweepMatchTimeEps;
                if (!covers || !inside_window)
                    continue;

                const double center_dt =
                    std::fabs(t_node - 0.5 * (ps.t_lo + ps.t_hi));
                if (center_dt < best_center_dt)
                {
                    best_center_dt = center_dt;
                    best_idx = i;
                }
            }
            if (best_idx == _pending_sweeps.size())
                continue;

            node = candidate_node;
            pending_sweep ps = std::move(_pending_sweeps[best_idx]);
            _pending_sweeps.erase(
                _pending_sweeps.begin() + static_cast<std::ptrdiff_t>(best_idx));
            batch.push_back(std::move(ps));
            break;
        }

        if (batch.empty())
            return 0;

        const double t_ref = _fgo_info->_Time[node];

        // ---- 3) deskew + associate the matched sweep ------------------
        const auto lookup = [this](double t, SO3& R, Triple& P) -> bool
        {
            return _interpolateBodyPose(t, R, P);
        };

        std::vector<Triple> surf_b, edge_b;
        CloudPtr merged;
        CloudPtr merged_feats;      // <global_map_points>features only
        std::vector<pending_sweep> raws;
        raws.reserve(batch.size());
        int    added = 0;
        double max_move = 0.0;
        size_t raw_pts = 0, merged_pts = 0;
        size_t raw_edge_total = 0, raw_plane_total = 0;
        double span_rot_deg = 0.0, span_pos_m = 0.0;
        double sweep_to_kf_deg = 0.0, sweep_to_kf_m = 0.0;
        double chain_err = -1.0;   ///< max |map placement - direct placement| [m]
        bool sweep_processed = false;

        for (pending_sweep& ps : batch)
        {
            lidar_feature_set comp;
            double move = 0.0;
            double sweep_chain_err = -1.0;
            double deskew_ms = 0.0;
            double extract_ms = 0.0;
            if (!_prepareSweep(ps, t_ref, lookup, comp, move, sweep_chain_err,
                               deskew_ms, extract_ms))
                continue;
            _t_deskew += deskew_ms;
            _t_extract += extract_ms;
            sweep_processed = true;
            raw_edge_total += comp.edge.size();
            raw_plane_total += comp.plane.size();
            max_move = std::max(max_move, move);
            if (sweep_chain_err >= 0.0)
                chain_err = std::max(chain_err, sweep_chain_err);

            // how much relative motion the ramp should apply over this sweep
            {
                const double t_hi = ps.t_hi;
                SO3 Rl, Rh; Triple tl, th;
                if (lookup(ps.t_beg, Rl, tl) && lookup(t_hi, Rh, th))
                {
                    const Eigen::Matrix3d dR = Rl.transpose() * Rh;
                    const double cth = std::min(1.0, std::max(-1.0, (dR.trace() - 1.0) * 0.5));
                    span_rot_deg = std::max(span_rot_deg, std::acos(cth) * 57.29577951308232);
                    span_pos_m = std::max(span_pos_m, (th - tl).norm());
                }

                SO3 Rk; Triple tk;
                if (lookup(ps.t_beg, Rl, tl) && lookup(t_ref, Rk, tk))
                {
                    const Eigen::Matrix3d dk = Rl.transpose() * Rk;
                    const double ck = std::min(1.0, std::max(-1.0, (dk.trace() - 1.0) * 0.5));
                    sweep_to_kf_deg = std::max(sweep_to_kf_deg, std::acos(ck) * 57.29577951308232);
                    sweep_to_kf_m = std::max(sweep_to_kf_m, (tk - tl).norm());
                }
            }

            if (_use_lidar_factor)
            {
                _buildLocalMap(_fgo_info->_Ps[node], t_ref);
                const auto t_as = std::chrono::steady_clock::now();
                added += _associate(comp, node);
                _t_assoc += msSince(t_as);
                for (const lidar_feature_point& f : comp.plane)
                    surf_b.push_back(_R_bl * f.p + _t_bl);
                for (const lidar_feature_point& f : comp.edge)
                    edge_b.push_back(_R_bl * f.p + _t_bl);
            }

            if ((_build_global_map || _use_lidar_factor) && comp.cloud && !comp.cloud->empty())
            {
                if (!merged) merged.reset(new CloudType());
                *merged += *comp.cloud;
                merged_pts += comp.cloud->size();
            }

            if (_build_global_map && _map_points_features &&
                (!comp.plane.empty() || !comp.edge.empty()))
            {
                if (!merged_feats) merged_feats.reset(new CloudType());
                appendFeaturePoints(comp, *merged_feats);
            }
            raw_pts += ps.cloud ? ps.cloud->size() : 0;
            raws.push_back(ps);
        }

        const SO3 R_node_now = _fgo_info->_Rs[node];
        const Triple t_node_now = _fgo_info->_Ps[node];
        bool folded = false;
        if (!_map_kfs.empty())
        {
            SO3 R_last; Triple t_last;
            _poseOfMapKeyframe(_map_kfs.back(), R_last, t_last);
            const Eigen::Matrix3d dR = R_last.transpose() * R_node_now;
            const double cth = std::min(1.0, std::max(-1.0, (dR.trace() - 1.0) * 0.5));
            const double d_rot = std::acos(cth) * 57.29577951308232;
            const double d_pos = (t_node_now - t_last).norm();
            folded = (d_pos < _map_trans_thresh) && (d_rot < _map_rot_thresh_deg);
        }

        if (folded)
        {
            _foldIntoMapKeyframe(R_node_now, t_node_now, surf_b, edge_b, merged,
                                 merged_feats, raws);
            ++_fold_total;
        }
        else
        {
            _pushMapKeyframe(node, t_ref, surf_b, edge_b, merged, merged_feats, raws);
        }
        _first_sweep = false;
        if (sweep_processed)
            _lidar_mounted_node_times.insert(t_ref);

        int redeskewed = 0;
        const auto t_rds = std::chrono::steady_clock::now();
        for (MapKeyFrame& kf : _map_kfs)
        {
            if (!kf.cloud || kf.raws.empty() || kf.raws_lost)
                continue;
            if (kf.node < 0 || kf.node >= _fgo_info->rover_count)
                continue;
            if (kf.has_ref_used)
            {
                const Eigen::Matrix3d dRh = kf.R_ref_used.transpose() * _fgo_info->_Rs[kf.node];
                const double cthh = std::min(1.0, std::max(-1.0, (dRh.trace() - 1.0) * 0.5));
                const double d_rot_h = std::acos(cthh) * 57.29577951308232;
                const double d_pos_h = (_fgo_info->_Ps[kf.node] - kf.t_ref_used).norm();
                if (d_rot_h < kRedeskewRotDeg && d_pos_h < kRedeskewPosM)
                    continue;
            }
            if (_redeskewMapKeyframe(kf))
            {
                ++redeskewed;
                ++_redeskew_total;
            }
        }
        _t_redeskew += msSince(t_rds);

        double imu_vs_opt_deg = -1.0;
        {
            const int m = _fgo_info->rover_count;
            if (m >= 2)
            {
                IntegrationBase* pre = _fgo_info->_pre_integrations[m - 1];
                if (pre && pre->sum_dt > 1e-6)
                {
                    const Eigen::Quaterniond q_imu = pre->delta_q.normalized();
                    const Eigen::Quaterniond q_opt(_fgo_info->_Rs[m - 2].transpose() * _fgo_info->_Rs[m - 1]);
                    Eigen::Quaterniond dq = q_imu.conjugate() * q_opt;
                    dq.normalize();
                    const double cw = std::min(1.0, std::fabs(dq.w()));
                    imu_vs_opt_deg = 2.0 * std::acos(cw) * 57.29577951308232;
                }
            }
        }

        if (_debug_info)
        std::cout << "[LIDAR] batch: node=" << node << " sweeps=" << batch.size()
                  << " sweep=[" << std::fixed << std::setprecision(3)
                  << batch.front().t_beg << ", " << batch.front().t_hi << "]"
                  << " t_kf=" << t_ref
                  << " raw_pts=" << raw_pts << " merged_pts=" << merged_pts
                  << " max_deskew_move=" << max_move << " m"
                  << " ramp_motion=" << span_rot_deg << "deg/" << span_pos_m << "m"
                  << " sweep_to_kf=" << sweep_to_kf_deg << "deg/"
                  << std::setprecision(3) << sweep_to_kf_m << "m"
                  << " feats: edge=" << raw_edge_total << " plane=" << raw_plane_total
                  << " imu_vs_opt=" << imu_vs_opt_deg << "deg"
                  << " endpoint_fix=" << _endpoint_rot_deg << "deg/"
                  << std::setprecision(3) << _endpoint_pos_m << "m"
                  << " chain_err=" << chain_err << "m"
                  << " dt_lidar=" << std::setprecision(3) << _dt_lidar_imu << "s"
                  << " pose_fb=" << _pose_fallbacks << "/" << _pose_queries
                  << " window_clamp=" << _pose_clamp_left << "L/" << _pose_clamp_right << "R"
                  << " kf_fold=" << (folded ? 1 : 0) << "/" << _fold_total
                  << " redeskew=" << redeskewed << "/" << _redeskew_total
                  << " -> obs: edge=" << _edge_obs.size() << " surf=" << _surf_obs.size()
                  << " (+" << added << ")"
                  << " | rej qs=" << _assoc_q_surf << " knn=" << _assoc_rej_surf_knn
                  << " rad=" << _assoc_rej_surf_rad << " eig=" << _assoc_rej_surf_eig
                  << " plv=" << _assoc_rej_surf_plv << " res=" << _assoc_rej_surf_res
                  << " cap=" << _assoc_cap_dropped
                  << " | qe=" << _assoc_q_edge << " knn=" << _assoc_rej_edge_knn
                  << " rad=" << _assoc_rej_edge_rad << " eig=" << _assoc_rej_edge_eig
                  << " ext=" << _assoc_rej_edge_ext
                  << " | gate_max=" << std::setprecision(3) << _assoc_gate_max << "m"
                  << " res n=" << _assoc_res_n << " mean|r|=" << std::setprecision(3)
                  << (_assoc_res_abs / static_cast<double>(std::max(1, _assoc_res_n)))
                  << "m max=" << _assoc_res_max << "m" << std::endl;

        {
            const double total = _t_extract + _t_deskew + _t_submap + _t_assoc +
                                 _t_insert + _t_redeskew;
            if (_debug_info && (++_epoch_timing_n % 20 == 0 || total > 50.0))
                std::cout << "[LIDAR][timing] extract=" << std::fixed
                          << std::setprecision(1) << _t_extract
                          << " deskew=" << _t_deskew
                          << " submap+tree=" << _t_submap
                          << " assoc=" << _t_assoc
                          << " insert=" << _t_insert
                          << " (of which place=" << _t_place << ")"
                          << " redeskew=" << _t_redeskew
                          << " | stage_sum=" << total << " ms" << std::endl;
        }
        _t_extract = _t_deskew = _t_submap = _t_assoc = 0.0;
        _t_insert = _t_place = _t_redeskew = 0.0;

        _pose_queries = 0;
        _pose_fallbacks = 0;
        _pose_clamp_left = 0;
        _pose_clamp_right = 0;
        _endpoint_rot_deg = 0.0;
        _endpoint_pos_m = 0.0;
        _assoc_q_surf = _assoc_rej_surf_knn = _assoc_rej_surf_rad = 0;
        _assoc_rej_surf_eig = _assoc_rej_surf_plv = 0;
        _assoc_rej_surf_res = _assoc_cap_dropped = 0;
        _assoc_q_edge = _assoc_rej_edge_knn = _assoc_rej_edge_rad = 0;
        _assoc_rej_edge_eig = _assoc_rej_edge_ext = 0;
        _assoc_gate_max = 0.0;
        _assoc_res_n = 0; _assoc_res_abs = 0.0; _assoc_res_max = 0.0;
        return (added > 0) ? LIDAR_MEAS : 0;
    }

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

        problem.AddParameterBlock(_para_ex, SIZE_POSE,
                                  new PoseLocalParameterization());
        if (!_estimate_extrinsic)
        {
            problem.SetParameterBlockConstant(_para_ex);
        }
        else
        {
            InitialPoseFactor* prior = new InitialPoseFactor(_init_t_bl, _init_q_bl);
            prior->sqrt_info = 0.1 * Eigen::Matrix<double, 6, 6>::Identity();
            problem.AddResidualBlock(prior, NULL, _para_ex);
        }

        if (_surf_obs.empty() && _edge_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(kHuberSigma);

        for (const LidarSurfObs& obs : _surf_obs)
        {
            if (!use_pp) break;
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;

            LidarPlaneFactor* f = new LidarPlaneFactor(obs.p_l, obs.n_w, obs.d_w,
                                                       obs.sqrt_info);
            problem.AddResidualBlock(f, loss,
                                     _fgo_info->_para_pose[obs.node], _para_ex);
        }

        for (const LidarEdgeObs& obs : _edge_obs)
        {
            if (!use_scan) break;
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
        _fgo_info->addr_shift[reinterpret_cast<std::uintptr_t>(_para_ex)] = _para_ex;

        if (!_fgo_info->time_to_margin())
            return;
        if (_surf_obs.empty() && _edge_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(kHuberSigma);

        bool second_new =
            _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW;
        int drop = second_new ? _fgo_info->_margin_drop_index : 0;
        // Mirror fgo_info::slide_window(): an invalid SECOND_NEW drop falls
        // back to MARGIN_OLD, otherwise its LiDAR factors would survive the
        // marginalization and then be silently deleted by slide_window().
        if (second_new &&
            (drop <= 0 || drop >= _fgo_info->rover_count - 1))
        {
            second_new = false;
            drop = 0;
        }
        if (drop < 0 || drop >= _fgo_info->rover_count)
            return;

        int surf_margin = 0;
        int edge_margin = 0;
        for (const LidarSurfObs& obs : _surf_obs)
        {
            if (!use_pp) break;
            if (obs.node != drop)
                continue;

            LidarPlaneFactor* f = new LidarPlaneFactor(obs.p_l, obs.n_w, obs.d_w,
                                                       obs.sqrt_info);
            ResidualBlockInfo* info = new ResidualBlockInfo(
                f, loss,
                std::vector<double*>{_fgo_info->_para_pose[drop], _para_ex},
                std::vector<int>{0});
            _fgo_info->marginalization_info->addResidualBlockInfo(info);
            ++surf_margin;
        }

        for (const LidarEdgeObs& obs : _edge_obs)
        {
            if (!use_scan) break;
            if (obs.node != drop)
                continue;

            LidarEdgeFactor* f = new LidarEdgeFactor(obs.p_l, obs.A_w, obs.B_w,
                                                     obs.sqrt_info);
            ResidualBlockInfo* info = new ResidualBlockInfo(
                f, loss,
                std::vector<double*>{_fgo_info->_para_pose[drop], _para_ex},
                std::vector<int>{0});
            _fgo_info->marginalization_info->addResidualBlockInfo(info);
            ++edge_margin;
        }

        if (_debug_info && (second_new || drop == 0))
            std::cout << "[LIDAR][margin] "
                      << (second_new ? "SECOND_NEW" : "OLD")
                      << " drop=" << drop
                      << " surf=" << surf_margin
                      << " edge=" << edge_margin << std::endl;
    }

    void lidarprocesser::slide_window()
    {
        const bool second_new =
            _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW;
        const int drop = second_new ? _fgo_info->_margin_drop_index : 0;
        const int last = drop + 1;
        setLeavingKeyframePose(_fgo_info->_leave_R, _fgo_info->_leave_T,
                               _fgo_info->_leave_V);

        if (_build_global_map)
        {
            CloudPtr merged;
            CloudPtr merged_feats;
            double kf_time = -1.0;
            for (const MapKeyFrame& kf : _map_kfs)
            {
                if (kf.node != drop || !kf.cloud || kf.cloud->empty())
                    continue;
                if (!merged)
                {
                    merged.reset(new CloudType());
                    kf_time = kf.time;
                }
                if (kf.has_ref_used)
                {
                    const Eigen::Matrix3d D = kf.R_ref_used.transpose() * _leave_R;
                    const double cth = std::min(1.0, std::max(-1.0, (D.trace() - 1.0) * 0.5));
                    const double d_rot = std::acos(cth) * 57.29577951308232;
                    const double d_pos = (_leave_t - kf.t_ref_used).norm();

                    CloudPtr anchored = _reanchorCloud(kf.cloud, kf.R_ref_used,
                                                       kf.t_ref_used, _leave_R, _leave_t);
                    *merged += *anchored;
                    if (kf.feats && !kf.feats->empty())
                    {
                        if (!merged_feats) merged_feats.reset(new CloudType());
                        *merged_feats += *_reanchorCloud(kf.feats, kf.R_ref_used,
                                                         kf.t_ref_used, _leave_R, _leave_t);
                    }
                }
                else
                {
                    *merged += *kf.cloud;
                    if (kf.feats && !kf.feats->empty())
                    {
                        if (!merged_feats) merged_feats.reset(new CloudType());
                        *merged_feats += *kf.feats;
                    }
                }
            }

            if (merged && !merged->empty())
            {
                const SO3 R_wl = _leave_R * _R_bl;
                const Triple t_wl = _leave_t + _leave_R * _t_bl;
                _mapInsertKeyframe(kf_time, R_wl, t_wl, merged, merged_feats);
            }
        }

        for (MapKeyFrame& kf : _map_kfs)
        {
            if (kf.node == drop)
            {
                kf.R_e_b = _leave_R;
                kf.t_e_b = _leave_t;
            }
            if (second_new)
            {
                if (kf.node == last) kf.node = drop;
                else if (kf.node == drop) kf.node = -1;
            }
            else
            {
                if (kf.node == drop) kf.node = -1;
                else if (kf.node > drop) --kf.node;
            }
        }

        _leave_valid = false;

        const auto remap_node = [&](int& obs_node)
        {
            if (second_new)
            {
                if (obs_node == last) obs_node = drop;
                else if (obs_node == drop) obs_node = -1;
            }
            else
            {
                if (obs_node == drop) obs_node = -1;
                else if (obs_node > drop) --obs_node;
            }
        };
        for (LidarSurfObs& obs : _surf_obs)
            remap_node(obs.node);
        for (LidarEdgeObs& obs : _edge_obs)
            remap_node(obs.node);

        _surf_obs.erase(std::remove_if(_surf_obs.begin(), _surf_obs.end(),
            [](const LidarSurfObs& o) { return o.node < 0; }), _surf_obs.end());
        _edge_obs.erase(std::remove_if(_edge_obs.begin(), _edge_obs.end(),
            [](const LidarEdgeObs& o) { return o.node < 0; }), _edge_obs.end());
    }
}
