#include "hwa_lidar_globalmap.h"
#include "hwa_base_globaltrans.h"
#include "hwa_base_posetrans.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <type_traits>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>

using namespace std;

namespace hwa_lidar
{
    namespace
    {
        inline void hsvToRgb(float h, float s, float v, uint8_t& r, uint8_t& g, uint8_t& b)
        {
            h = std::fmod(std::max(h, 0.0f), 360.0f);
            const float c = v * s;
            const float x = c * (1.0f - std::fabs(std::fmod(h / 60.0f, 2.0f) - 1.0f));
            const float m = v - c;
            float rr = 0.0f, gg = 0.0f, bb = 0.0f;
            if (h < 60.0f)       { rr = c; gg = x; }
            else if (h < 120.0f) { rr = x; gg = c; }
            else if (h < 180.0f) { gg = c; bb = x; }
            else if (h < 240.0f) { gg = x; bb = c; }
            else if (h < 300.0f) { rr = x; bb = c; }
            else                 { rr = c; bb = x; }
            r = static_cast<uint8_t>(std::min(1.0f, std::max(0.0f, rr + m)) * 255.0f);
            g = static_cast<uint8_t>(std::min(1.0f, std::max(0.0f, gg + m)) * 255.0f);
            b = static_cast<uint8_t>(std::min(1.0f, std::max(0.0f, bb + m)) * 255.0f);
        }

        /// Blue -> cyan -> green -> yellow -> red rainbow, t in [0, 1].
        inline void rainbowColor(float t, uint8_t& r, uint8_t& g, uint8_t& b)
        {
            t = std::min(1.0f, std::max(0.0f, t));
            hsvToRgb((1.0f - t) * 240.0f, 0.95f, 1.0f, r, g, b);
        }

        inline double percentileSorted(const std::vector<float>& sorted, double p)
        {
            if (sorted.empty())
                return 0.0;
            const double idx = p * static_cast<double>(sorted.size() - 1);
            const size_t i0 = static_cast<size_t>(std::floor(idx));
            const size_t i1 = std::min(i0 + 1, sorted.size() - 1);
            const double w = idx - static_cast<double>(i0);
            return (1.0 - w) * sorted[i0] + w * sorted[i1];
        }

        /// Key of the ground-grid cell a local ENU position falls into.
        inline long long groundCellKey(double east, double north, double cell)
        {
            const int64_t i = static_cast<int64_t>(std::floor(east / cell));
            const int64_t j = static_cast<int64_t>(std::floor(north / cell));
            const uint64_t key = (static_cast<uint64_t>(static_cast<uint32_t>(i)) << 32) |
                                 static_cast<uint32_t>(j);
            return static_cast<long long>(key);
        }

        /// Voxel-merge a cloud, averaging position plus the per-point scalar of
        /// the cell (rgb for the coloured map, intensity for the raw one).
        ///
        /// Hand-written on purpose: pcl::VoxelGrid either drops the extra field
        /// (downsample_all_data = false, which produced a completely colourless
        /// map) or averages it as an integer (garbage colours).  The key packs
        /// 21 bits per axis = +/-1e6 voxels (>150 km at 0.15 m leaf), far beyond
        /// the extent of the anchored local frame.
        template <typename PointT>
        inline void voxelMergeCloud(const pcl::PointCloud<PointT>& in, double leaf,
                                    pcl::PointCloud<PointT>& out)
        {
            struct voxel_acc
            {
                double x = 0.0, y = 0.0, z = 0.0;
                double s0 = 0.0, s1 = 0.0, s2 = 0.0;   // rgb, or intensity in s0
                int n = 0;
            };

            std::map<uint64_t, voxel_acc> voxel;   // ordered => reproducible
            const double inv = 1.0 / leaf;
            for (const PointT& p : in.points)
            {
                const int64_t i = static_cast<int64_t>(std::floor(p.x * inv));
                const int64_t j = static_cast<int64_t>(std::floor(p.y * inv));
                const int64_t k = static_cast<int64_t>(std::floor(p.z * inv));
                const uint64_t key = (static_cast<uint64_t>(i & 0x1FFFFF) << 42) |
                                     (static_cast<uint64_t>(j & 0x1FFFFF) << 21) |
                                     static_cast<uint64_t>(k & 0x1FFFFF);
                voxel_acc& a = voxel[key];
                a.x += p.x; a.y += p.y; a.z += p.z;
                if constexpr (std::is_same<PointT, pcl::PointXYZRGB>::value)
                {
                    a.s0 += p.r; a.s1 += p.g; a.s2 += p.b;
                }
                else
                {
                    a.s0 += p.intensity;
                }
                a.n++;
            }

            out.clear();
            out.reserve(voxel.size());
            for (const auto& kv : voxel)
            {
                const voxel_acc& a = kv.second;
                PointT q;
                q.x = static_cast<float>(a.x / a.n);
                q.y = static_cast<float>(a.y / a.n);
                q.z = static_cast<float>(a.z / a.n);
                if constexpr (std::is_same<PointT, pcl::PointXYZRGB>::value)
                {
                    q.r = static_cast<uint8_t>(std::lround(a.s0 / a.n));
                    q.g = static_cast<uint8_t>(std::lround(a.s1 / a.n));
                    q.b = static_cast<uint8_t>(std::lround(a.s2 / a.n));
                }
                else
                {
                    q.intensity = static_cast<float>(a.s0 / a.n);
                }
                out.push_back(q);
            }
        }

        /// extents of a cloud, used for the save diagnostics
        template <typename PointT>
        inline void cloudExtent(const pcl::PointCloud<PointT>& c,
                                double& xlo, double& ylo, double& zlo,
                                double& xhi, double& yhi, double& zhi)
        {
            xlo = ylo = zlo = 0.0;
            xhi = yhi = zhi = 0.0;
            if (c.empty())
                return;
            xlo = xhi = c.points[0].x;
            ylo = yhi = c.points[0].y;
            zlo = zhi = c.points[0].z;
            for (const PointT& q : c.points)
            {
                xlo = std::min<double>(xlo, q.x); xhi = std::max<double>(xhi, q.x);
                ylo = std::min<double>(ylo, q.y); yhi = std::max<double>(yhi, q.y);
                zlo = std::min<double>(zlo, q.z); zhi = std::max<double>(zhi, q.z);
            }
        }
    }  // namespace

    MAP_COLOR_MODE str2mapcolor(const std::string& s)
    {
        string t = s;
        transform(t.begin(), t.end(), t.begin(), ::toupper);
        if (t == "INTENSITY") return MAP_COLOR_INTENSITY;
        if (t == "NORMAL")    return MAP_COLOR_NORMAL;
        if (t == "SEQUENCE")  return MAP_COLOR_SEQUENCE;
        // "none"/"off"/"raw": write XYZI and let the viewer colour the map
        // (CloudCompare scalar field) - this is what LIO-SAM's export does.
        if (t == "NONE" || t == "OFF" || t == "RAW" || t == "NOCOLOR")
            return MAP_COLOR_NONE;
        return MAP_COLOR_HEIGHT;
    }

    std::string mapcolor2str(MAP_COLOR_MODE m)
    {
        switch (m)
        {
        case MAP_COLOR_INTENSITY: return "intensity";
        case MAP_COLOR_NORMAL:    return "normal";
        case MAP_COLOR_SEQUENCE:  return "sequence";
        case MAP_COLOR_NONE:      return "none";
        default:                  return "height";
        }
    }

    bool str2mapframe_enu(const std::string& s)
    {
        string t = s;
        transform(t.begin(), t.end(), t.begin(), ::toupper);
        // Anything that is not ENU keeps the historical anchored-ECEF frame.
        return (t == "ENU" || t == "ZUP" || t == "Z_UP");
    }

    void lidar_global_map::reset()
    {
        _kfs.clear();
        _stored_points = 0;
        _corrected = false;
        _budget_warned = false;
        _anchor_set = false;      // the next keyframe re-anchors the frame
    }

    size_t lidar_global_map::storedPointCount() const
    {
        return _stored_points;
    }

    bool lidar_global_map::addKeyframe(double time, const SO3& R_wl, const Triple& t_wl,
                                       const CloudPtr& cloud,
                                       const SO3& dR, const Triple& dt)
    {
        if (!cloud || cloud->empty())
            return false;

        if (_stored_points >= cfg_.max_stored_points)
        {
            if (!_budget_warned)
            {
                _budget_warned = true;
                std::cout << "[MAP] point budget (" << cfg_.max_stored_points
                          << ") reached; further keyframes are not stored" << std::endl;
            }
            return false;
        }

        KeyFrame kf;
        kf.time = time;
        if (!_anchor_set)
        {
            _anchor = t_wl;
            _anchor_set = true;
        }
        // Keep the raw (sliding-window) pose so a later pose-graph
        // re-optimization can re-derive the corrected pose from it, and store
        // the entry directly in the corrected frame with the correction that
        // is valid at insertion time (PGPoseGraph::getPoseCorrectionAt).
        kf.R_raw = R_wl;
        kf.t_raw = t_wl;
        kf.R = dR * R_wl;
        kf.t = dR * t_wl + dt;
        kf.cloud.reset(new CloudType());

        kf.cloud->reserve(cloud->size());
        for (const PointType& p : cloud->points)
        {
            if (!pcl::isFinite(p))
                continue;
            const double rng = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
            if (rng < cfg_.min_range || rng > cfg_.max_range)
                continue;
            kf.cloud->push_back(p);
        }
        if (kf.cloud->empty())
            return false;

        if (cfg_.store_leaf > 1e-6)
        {
            CloudPtr filtered(new CloudType());
            pcl::VoxelGrid<PointType> vg;
            vg.setInputCloud(kf.cloud);
            vg.setLeafSize(static_cast<float>(cfg_.store_leaf),
                           static_cast<float>(cfg_.store_leaf),
                           static_cast<float>(cfg_.store_leaf));
            // PCL's VoxelGrid discards the non-xyz fields unless this is set,
            // which silently zeroed the intensity of every stored point.
            vg.setDownsampleAllData(true);
            vg.filter(*filtered);
            kf.cloud.swap(filtered);
        }
        if (kf.cloud->empty())
            return false;

        kf.cloud->width = static_cast<uint32_t>(kf.cloud->size());
        kf.cloud->height = 1;

        if (cfg_.color_mode == MAP_COLOR_NORMAL)
            _computeNormals(kf);

        _stored_points += kf.cloud->size();
        _kfs.push_back(std::move(kf));
        return true;
    }

    void lidar_global_map::_computeNormals(KeyFrame& kf) const
    {
        if (!kf.cloud || kf.cloud->size() < 5)
            return;

        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(kf.cloud);

        const int k = std::max(3, cfg_.normal_knn);
        std::vector<int> idx;
        std::vector<float> d2;

        kf.normal.assign(kf.cloud->size(), Eigen::Vector3f(0.0f, 0.0f, 1.0f));
        for (size_t i = 0; i < kf.cloud->size(); i++)
        {
            const int found = tree.nearestKSearch(kf.cloud->points[i], k, idx, d2);
            if (found < 3)
                continue;

            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (int j = 0; j < found; j++)
            {
                const PointType& p = kf.cloud->points[idx[j]];
                mean += Eigen::Vector3d(p.x, p.y, p.z);
            }
            mean /= static_cast<double>(found);

            Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
            for (int j = 0; j < found; j++)
            {
                const PointType& p = kf.cloud->points[idx[j]];
                const Eigen::Vector3d e = Eigen::Vector3d(p.x, p.y, p.z) - mean;
                cov += e * e.transpose();
            }

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
            kf.normal[i] = es.eigenvectors().col(0).normalized().cast<float>();
        }
    }

    size_t lidar_global_map::updateCorrections(const std::vector<map_kf_pose>& pg_kfs,
                                               double time_tol)
    {
        if (pg_kfs.empty() || _kfs.empty())
            return 0;

        std::vector<size_t> order(pg_kfs.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = i;
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
            return pg_kfs[a].time < pg_kfs[b].time;
        });

        const auto nearest = [&](double t) -> const map_kf_pose*
        {
            auto it = std::lower_bound(order.begin(), order.end(), t,
                [&](size_t o, double v) { return pg_kfs[o].time < v; });
            const map_kf_pose* best = nullptr;
            double best_dt = time_tol;
            if (it != order.end())
            {
                const double dt = std::fabs(pg_kfs[*it].time - t);
                if (dt <= best_dt) { best_dt = dt; best = &pg_kfs[*it]; }
            }
            if (it != order.begin())
            {
                auto prev = std::prev(it);
                const double dt = std::fabs(pg_kfs[*prev].time - t);
                if (dt <= best_dt) { best = &pg_kfs[*prev]; }
            }
            return best;
        };

        size_t changed = 0;
        for (KeyFrame& kf : _kfs)
        {
            const map_kf_pose* pg = nearest(kf.time);
            if (!pg)
                continue;

            // 4DoF (yaw + translation) correction implied by the PG keyframe,
            // written as a rigid transform so the local pitch/roll of the map
            // keyframe survive untouched.
            const Eigen::Matrix3d dR = pg->R * pg->R_raw.transpose();
            const Eigen::Vector3d dt = pg->t - dR * pg->t_raw;

            const SO3 Rn = dR * kf.R_raw;
            const Triple tn = dR * kf.t_raw + dt;

            if ((Rn - kf.R).norm() > 1e-9 || (tn - kf.t).norm() > 1e-6)
                ++changed;

            kf.R = Rn;
            kf.t = tn;
        }

        if (changed > 0)
            _corrected = true;
        return changed;
    }

    bool lidar_global_map::keyframeCloudEcef(size_t index, std::vector<Triple>& out) const
    {
        out.clear();
        if (index >= _kfs.size())
            return false;

        const KeyFrame& kf = _kfs[index];
        if (!kf.cloud || kf.cloud->empty())
            return false;

        out.reserve(kf.cloud->size());
        for (const PointType& p : kf.cloud->points)
        {
            // stored pose is the current (pose-graph corrected) one
            out.push_back(kf.R * Eigen::Vector3d(p.x, p.y, p.z) + kf.t);
        }
        return !out.empty();
    }

    void lidar_global_map::_colorize(const KeyFrame& kf, size_t kf_index,
                                     const Eigen::Matrix3d& C_e_enu,
                                     const Eigen::Vector3d& p0,
                                     const ground_map_t& ground, double ground_cell,
                                     double ground_fallback, double ilo, double ihi,
                                     CloudRGBPtr& out) const
    {
        const double span_h = std::max(cfg_.height_max - cfg_.height_min, 1e-6);
        const double span_i = std::max(ihi - ilo, 1e-6);
        const double kf_den = std::max<double>(_kfs.size() > 0 ? _kfs.size() - 1 : 1, 1.0);

        const Eigen::Matrix3d R = kf.R;
        const Eigen::Vector3d t = kf.t;
        // local UP of the ENU frame = ellipsoid normal at p0 (C maps ENU->ECEF)
        const Eigen::Vector3d up = C_e_enu.col(2);

        // Ground lookup without a hash per point: the points of one sweep are
        // spatially coherent, so caching the last cell is enough.
        long long last_cell = std::numeric_limits<long long>::min();
        double last_ground = ground_fallback;

        for (size_t i = 0; i < kf.cloud->size(); i++)
        {
            const PointType& p = kf.cloud->points[i];
            const Eigen::Vector3d pw = R * Eigen::Vector3d(p.x, p.y, p.z) + t;

            float v = 0.0f;
            switch (cfg_.color_mode)
            {
            case MAP_COLOR_INTENSITY:
                v = static_cast<float>((p.intensity - ilo) / span_i);
                break;
            case MAP_COLOR_SEQUENCE:
                v = static_cast<float>(static_cast<double>(kf_index) / kf_den);
                break;
            case MAP_COLOR_NORMAL:
            {
                Eigen::Vector3d n(0.0, 0.0, 1.0);
                if (i < kf.normal.size())
                    n = (R * kf.normal[i].cast<double>()).normalized();
                // horizontal (ground / roof) -> 0, vertical (wall) -> 1
                v = static_cast<float>(1.0 - std::fabs(n.dot(up)));
                break;
            }
            case MAP_COLOR_HEIGHT:
            default:
            {
                const Eigen::Vector3d enu = C_e_enu.transpose() * (pw - p0);
                const long long key = groundCellKey(enu.x(), enu.y(), ground_cell);
                if (key != last_cell)
                {
                    last_cell = key;
                    const auto it = ground.find(key);
                    last_ground = (it != ground.end()) ? it->second : ground_fallback;
                }
                const double h_above_ground = enu.z() - last_ground;
                v = static_cast<float>((h_above_ground - cfg_.height_min) / span_h);
                break;
            }
            }

            uint8_t r, g, b;
            rainbowColor(v, r, g, b);

            pcl::PointXYZRGB q;
            // File coordinates, relative to the map anchor.  The float cast must
            // happen *after* the offset, otherwise the 6.4e6 m ECEF magnitude is
            // rounded to a 0.5 m lattice before it can be subtracted.
            //   output_enu == false -> ECEF axes (anchored)
            //   output_enu == true  -> local ENU (X east, Y north, Z up)
            Eigen::Vector3d rel;
            if (cfg_.output_enu)
                rel = C_e_enu.transpose() * (pw - p0);
            else
                rel = pw - _anchor;
            q.x = static_cast<float>(rel.x());
            q.y = static_cast<float>(rel.y());
            q.z = static_cast<float>(rel.z());
            q.r = r; q.g = g; q.b = b;
            out->push_back(q);
        }
    }

    CloudRGBPtr lidar_global_map::buildGlobalCloud(bool downsample) const
    {
        CloudRGBPtr merged(new CloudRGBType());
        if (_kfs.empty())
            return merged;

        // Local ENU frame at the first keyframe: C maps ENU -> ECEF, so C.col(2)
        // is the local UP, i.e. the ELLIPSOID normal - which is what ENU means.
        // It is NOT the geocentric radial p0.normalized(): the two differ by up
        // to ~0.19 deg (max at 45 deg latitude), which tilts a "height" measured
        // along it by ~3 m per km of north-south extent.  Cart2Geod supplies the
        // geodetic latitude/longitude that define the normal.
        // Frame origin: the anchor of the first stored keyframe.  It is frozen
        // at insertion, while _kfs.front().t moves when the pose graph corrects
        // that keyframe - so the anchor is the stable origin (and it is what the
        // PCD header reports).
        const Eigen::Vector3d p0 = _anchor_set ? _anchor : _kfs.front().t;
        const Eigen::Matrix3d C = hwa_base::Cen(hwa_base::Cart2Geod(p0, false));

        // Ground reference: a coarse grid over the local ENU plane, each cell
        // holding a low percentile of the UP coordinate of the points inside it.
        // A single plane through the whole map (or its lowest point) would colour
        // the far end of a slope as if it were elevated.  cell <= 0 keeps the
        // single-cell fallback.
        const double cell = (cfg_.ground_cell > 1e-6) ? cfg_.ground_cell : 1e9;
        std::unordered_map<long long, std::vector<float>> cells;
        std::vector<float> intens;
        size_t total = 0;
        for (const KeyFrame& kf : _kfs)
            total += kf.cloud ? kf.cloud->size() : 0;
        if (total == 0)
            return merged;
        intens.reserve(total);
        cells.reserve(1024);

        for (const KeyFrame& kf : _kfs)
        {
            if (!kf.cloud) continue;
            for (const PointType& p : kf.cloud->points)
            {
                const Eigen::Vector3d pw = kf.R * Eigen::Vector3d(p.x, p.y, p.z) + kf.t;
                const Eigen::Vector3d enu = C.transpose() * (pw - p0);
                intens.push_back(p.intensity);
                cells[groundCellKey(enu.x(), enu.y(), cell)].push_back(
                    static_cast<float>(enu.z()));
            }
        }

        // reduce every cell to its local ground level
        ground_map_t ground;
        ground.reserve(cells.size());
        double ground_min = std::numeric_limits<double>::max();
        for (auto& kv : cells)
        {
            std::sort(kv.second.begin(), kv.second.end());
            const double g = percentileSorted(kv.second, 0.05);
            ground[kv.first] = static_cast<float>(g);
            ground_min = std::min(ground_min, g);
        }
        cells.clear();   // the per-cell samples are no longer needed
        const double ground_h = (ground_min < std::numeric_limits<double>::max())
                                ? ground_min : 0.0;

        double ilo = cfg_.intensity_lo;
        double ihi = cfg_.intensity_hi;
        if (!(ihi > ilo))
        {
            std::vector<float> sorted = intens;
            std::sort(sorted.begin(), sorted.end());
            ilo = percentileSorted(sorted, 0.02);
            ihi = percentileSorted(sorted, 0.98);
            if (!(ihi > ilo)) { ilo = 0.0; ihi = 1.0; }
        }

        merged->reserve(total);
        for (size_t ki = 0; ki < _kfs.size(); ki++)
        {
            if (!_kfs[ki].cloud) continue;
            _colorize(_kfs[ki], ki, C, p0, ground, cell, ground_h, ilo, ihi, merged);
        }

        // The stored clouds are already at 'store_leaf' resolution, so an
        // output leaf finer than that is a no-op.  Taking the coarser of the
        // two keeps the parameter meaningful (and it is the pass that merges
        // the overlapping regions of neighbouring keyframes).
        //
        // The merge is done by hand (see voxelMergeCloud): the geometry and the
        // three colour channels are averaged separately.
        const double out_leaf = std::max(cfg_.output_leaf, cfg_.store_leaf);
        if (downsample && out_leaf > 1e-6)
        {
            CloudRGBPtr filtered(new CloudRGBType());
            voxelMergeCloud(*merged, out_leaf, *filtered);
            merged.swap(filtered);
        }

        merged->width = static_cast<uint32_t>(merged->size());
        merged->height = 1;
        merged->is_dense = false;
        return merged;
    }

    CloudPtr lidar_global_map::buildGlobalCloudRaw(bool downsample) const
    {
        CloudPtr merged(new CloudType());
        if (_kfs.empty())
            return merged;

        // Same local frame as the coloured map: the anchor of the first stored
        // keyframe is subtracted *before* the float cast, so the file keeps a
        // ~1e-5 m resolution instead of the ~0.5 m a float32 has at ECEF
        // magnitudes.  The anchor goes into the PCD header, i.e.
        // ECEF = file_point + anchor stays recoverable.
        const Eigen::Vector3d anchor = _anchor_set ? _anchor : _kfs.front().t;
        // ENU basis of the output frame (only needed when output_enu is on):
        // C maps ENU -> ECEF, so C.transpose() maps ECEF -> local east/north/up.
        const Eigen::Matrix3d C =
            cfg_.output_enu ? hwa_base::Cen(hwa_base::Cart2Geod(anchor, false))
                            : Eigen::Matrix3d::Identity();

        size_t total = 0;
        for (const KeyFrame& kf : _kfs)
            total += kf.cloud ? kf.cloud->size() : 0;
        if (total == 0)
            return merged;

        // Every keyframe is transformed by its CURRENT pose, so a pose-graph
        // correction moves the whole map (same as the coloured variant).
        merged->reserve(total);
        for (const KeyFrame& kf : _kfs)
        {
            if (!kf.cloud)
                continue;
            const Eigen::Matrix3d R = kf.R;
            const Eigen::Vector3d t = kf.t;
            for (const PointType& p : kf.cloud->points)
            {
                const Eigen::Vector3d pw = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
                PointType q;
                const Eigen::Vector3d rel =
                    cfg_.output_enu ? Eigen::Vector3d(C.transpose() * (pw - anchor))
                                    : Eigen::Vector3d(pw - anchor);
                q.x = static_cast<float>(rel.x());
                q.y = static_cast<float>(rel.y());
                q.z = static_cast<float>(rel.z());
                q.intensity = p.intensity;   // the viewer's scalar field
                merged->push_back(q);
            }
        }

        const double out_leaf = std::max(cfg_.output_leaf, cfg_.store_leaf);
        if (downsample && out_leaf > 1e-6)
        {
            CloudPtr filtered(new CloudType());
            voxelMergeCloud(*merged, out_leaf, *filtered);
            merged.swap(filtered);
        }

        merged->width = static_cast<uint32_t>(merged->size());
        merged->height = 1;
        merged->is_dense = false;
        return merged;
    }

    bool lidar_global_map::saveToFile(const std::string& path, bool downsample) const
    {
        if (_kfs.empty())
        {
            std::cout << "[MAP] nothing to save (no lidar keyframes)" << std::endl;
            return false;
        }

        // MAP_COLOR_NONE exports an XYZI cloud (no rgb field at all) so the
        // viewer - e.g. CloudCompare's scalar field - owns the colour ramp.
        // Everything else keeps the rainbow-coloured XYZRGB cloud.
        const bool uncolored = (cfg_.color_mode == MAP_COLOR_NONE);
        CloudRGBPtr cloud = uncolored ? CloudRGBPtr() : buildGlobalCloud(downsample);
        CloudPtr cloud_raw = uncolored ? buildGlobalCloudRaw(downsample) : CloudPtr();
        const size_t npts = uncolored ? cloud_raw->size() : cloud->size();
        if (npts == 0)
        {
            std::cout << "[MAP] nothing to save (empty global cloud)" << std::endl;
            return false;
        }

        // ---- the cloud is already in the local frame -------------------
        // buildGlobalCloud()/buildGlobalCloudRaw() subtract the map anchor
        // *before* the float cast, so the float32 resolution here is ~1e-5 m
        // instead of the 0.5 m it would be at ECEF magnitudes.  Only report and
        // record it.
        const Eigen::Vector3d anchor = _anchor_set ? _anchor : _kfs.front().t;

        double xlo = 0.0, ylo = 0.0, zlo = 0.0;
        double xhi = 0.0, yhi = 0.0, zhi = 0.0;
        if (uncolored)
            cloudExtent(*cloud_raw, xlo, ylo, zlo, xhi, yhi, zhi);
        else
            cloudExtent(*cloud, xlo, ylo, zlo, xhi, yhi, zhi);

        namespace fs = std::filesystem;
        const fs::path p(path);
        if (p.has_parent_path())
        {
            std::error_code ec;
            fs::create_directories(p.parent_path(), ec);
        }

        const int ret = uncolored ? pcl::io::savePCDFileBinary(path, *cloud_raw)
                                  : pcl::io::savePCDFileBinary(path, *cloud);
        if (ret == 0)
        {
            // Comment lines are ignored by every PCD reader, so this keeps the
            // file standard compliant while making the frame self-describing.
            std::ifstream ifs(path, std::ios::binary);
            if (ifs)
            {
                std::ostringstream buf;
                buf << ifs.rdbuf();
                ifs.close();
                std::string content = buf.str();

                std::ostringstream cmt;
                cmt << std::fixed << std::setprecision(6);
                if (cfg_.output_enu)
                {
                    // Self-describing z-up frame: the origin in both ECEF and
                    // geodetic coordinates plus the exact ENU->ECEF rotation.
                    const Eigen::Vector3d blh = hwa_base::Cart2Geod(anchor, false);
                    const Eigen::Matrix3d C = hwa_base::Cen(blh);
                    cmt << "# local_frame: ENU (X east, Y north, Z up) anchored at the first map keyframe\n";
                    cmt << "#   origin ECEF = (" << anchor.x() << ", " << anchor.y()
                        << ", " << anchor.z() << ")\n";
                    cmt << "#   origin geodetic(lat_deg, lon_deg, h_m) = ("
                        << blh.x() * 57.29577951308232 << ", "
                        << blh.y() * 57.29577951308232 << ", " << blh.z() << ")\n";
                    cmt << "#   ECEF = C_enu2ecef * pcd_point + origin, with C_enu2ecef =\n";
                    for (int i = 0; i < 3; ++i)
                        cmt << "#     " << C(i, 0) << " " << C(i, 1) << " " << C(i, 2) << "\n";
                }
                else
                {
                    cmt << "# local_frame: ECEF = pcd_point + ("
                        << anchor.x() << ", " << anchor.y() << ", " << anchor.z() << ")\n";
                }
                if (uncolored)
                    cmt << "# fields: x y z intensity (NO rgb; pick the colour "
                           "scale in the viewer)\n";

                const size_t pos = content.find('\n');
                if (pos != std::string::npos)
                {
                    content.insert(pos + 1, cmt.str());
                    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
                    if (ofs)
                    {
                        ofs.write(content.data(), static_cast<std::streamsize>(content.size()));
                    }
                }
            }
        }

        if (ret == 0)
        {
            const double eff_leaf = std::max(cfg_.output_leaf, cfg_.store_leaf);
            std::cout << "[MAP] saved " << npts << " points from "
                      << _kfs.size() << " keyframes (color="
                      << mapcolor2str(cfg_.color_mode)
                      << (uncolored ? " -> XYZI, no rgb" : " -> XYZRGB")
                      << ", frame=" << (cfg_.output_enu ? "enu(z-up)" : "ecef")
                      << ", leaf=" << std::fixed << std::setprecision(3) << eff_leaf
                      << " m"
                      << ", " << (corrected() ? "pose-graph corrected" : "raw poses")
                      << ") to " << path << std::endl;
            if (cfg_.output_enu)
            {
                std::cout << "[MAP] written in the local ENU frame (X east, Y north, "
                             "Z up) at the first keyframe: ECEF = C_enu2ecef*point + ("
                          << std::fixed << std::setprecision(3)
                          << anchor.x() << ", " << anchor.y() << ", " << anchor.z()
                          << ") m (both written into the PCD header), extent=("
                          << (xhi - xlo) << ", " << (yhi - ylo) << ", "
                          << (zhi - zlo) << ") m, float32 step ~1e-5 m" << std::endl;
            }
            else
            {
                std::cout << "[MAP] written in a LOCAL frame (ECEF = point + anchor): anchor=("
                          << std::fixed << std::setprecision(3)
                          << anchor.x() << ", " << anchor.y() << ", " << anchor.z()
                          << ") m, extent=(" << (xhi - xlo) << ", " << (yhi - ylo) << ", "
                          << (zhi - zlo) << ") m, float32 step ~1e-5 m" << std::endl;
            }
            return true;
        }

        std::cerr << "[MAP] failed to write " << path << std::endl;
        return false;
    }

}  // namespace hwa_lidar
