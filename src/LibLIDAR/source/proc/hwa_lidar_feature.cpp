#include "hwa_lidar_feature.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <unordered_map>

#include <pcl/filters/filter.h>
#include <pcl/kdtree/kdtree_flann.h>

using namespace std;

namespace hwa_lidar
{
    LIDAR_SCAN_TYPE str2lidartype(const std::string& s)
    {
        string t = s;
        transform(t.begin(), t.end(), t.begin(), ::toupper);
        if (t == "LIVOX" || t == "SOLID" || t == "NONREPETITIVE")
            return LIDAR_LIVOX;
        return LIDAR_VELODYNE;
    }

    std::string lidartype2str(LIDAR_SCAN_TYPE t)
    {
        return (t == LIDAR_LIVOX) ? "livox" : "velodyne";
    }

    lidar_feature_extractor* create_lidar_feature_extractor(
        LIDAR_SCAN_TYPE type, const lidar_feature_config& cfg)
    {
        if (type == LIDAR_LIVOX)
            return new lidar_feature_livox(cfg);
        return new lidar_feature_velodyne(cfg);
    }

    namespace
    {
        /// Normalize an angle into [-pi, pi).
        inline double wrapPi(double a)
        {
            while (a >= M_PI)  a -= 2.0 * M_PI;
            while (a < -M_PI)  a += 2.0 * M_PI;
            return a;
        }

        /// Velodyne vertical-angle -> ring index (LOAM convention).
        inline int velodyneRing(double angle_deg, int n_scans)
        {
            int scanID = -1;
            if (n_scans == 16)
            {
                scanID = int((angle_deg + 15.0) / 2.0 + 0.5);
            }
            else if (n_scans == 32)
            {
                scanID = int((angle_deg + 92.0 / 3.0) * 3.0 / 4.0);
            }
            else if (n_scans == 64)
            {
                if (angle_deg >= -8.83)
                    scanID = int((2.0 - angle_deg) * 3.0 + 0.5);
                else
                    scanID = n_scans / 2 + int((-8.83 - angle_deg) * 2.0 + 0.5);
                if (angle_deg > 2.0 || angle_deg < -24.33 || scanID > 50)
                    return -1;
            }
            else
            {
                return -1;
            }

            if (scanID < 0 || scanID > n_scans - 1)
                return -1;
            return scanID;
        }

        struct VoxelKey
        {
            int x, y, z;
            bool operator==(const VoxelKey& o) const
            {
                return x == o.x && y == o.y && z == o.z;
            }
        };

        struct VoxelHash
        {
            size_t operator()(const VoxelKey& k) const
            {
                return ((size_t)k.x * 73856093) ^
                       ((size_t)k.y * 19349663) ^
                       ((size_t)k.z * 83492791);
            }
        };

        inline VoxelKey voxelOf(const Triple& p, double leaf)
        {
            VoxelKey k;
            k.x = static_cast<int>(std::floor(p.x() / leaf));
            k.y = static_cast<int>(std::floor(p.y() / leaf));
            k.z = static_cast<int>(std::floor(p.z() / leaf));
            return k;
        }
    }  // namespace

    // ================================================================
    // Velodyne : ring based LOAM sweep
    // ================================================================
    bool lidar_feature_velodyne::extract(const CloudPtr& in, double t_beg,
                                         lidar_feature_set& out,
                                         const std::vector<double>* t_rel_in)
    {
        out.clear();
        out.t_beg = t_beg;
        out.t_end = t_beg + cfg_.scan_period;

        if (!in || in->empty())
            return false;

        CloudPtr cloud(new CloudType());
        std::vector<int> idx;
        pcl::removeNaNFromPointCloud(*in, *cloud, idx);
        if (cloud->empty())
            return false;

        const int cloudSize = static_cast<int>(cloud->size());

        // ---- azimuth sweep range -------------------------------------
        double startOri = -std::atan2(cloud->points[0].y, cloud->points[0].x);
        double endOri = -std::atan2(cloud->points[cloudSize - 1].y,
                                    cloud->points[cloudSize - 1].x) + 2.0 * M_PI;
        if (endOri - startOri > 3.0 * M_PI)
            endOri -= 2.0 * M_PI;
        else if (endOri - startOri < M_PI)
            endOri += 2.0 * M_PI;
        const double oriSpan = std::max(endOri - startOri, 1e-6);

        // ---- ring partition + per-point sweep time --------------------
        std::vector<CloudType> scans(cfg_.n_scans);
        std::vector<std::vector<double>> relTime(cfg_.n_scans);
        out.cloud.reset(new CloudType());
        out.cloud->reserve(cloudSize);

        bool halfPassed = false;
        for (int i = 0; i < cloudSize; i++)
        {
            const PointType& pt = cloud->points[i];
            if (!pcl::isFinite(pt))
                continue;

            const double rng = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
            if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance)
                continue;

            const double angle = std::atan2(pt.z, std::sqrt(pt.x * pt.x + pt.y * pt.y))
                                 * 180.0 / M_PI;
            const int ring = velodyneRing(angle, cfg_.n_scans);
            if (ring < 0)
                continue;

            double ori = -std::atan2(pt.y, pt.x);
            if (!halfPassed)
            {
                if (ori < startOri - M_PI / 2.0)
                    ori += 2.0 * M_PI;
                else if (ori > startOri + M_PI * 3.0 / 2.0)
                    ori -= 2.0 * M_PI;
                if (ori - startOri > M_PI)
                    halfPassed = true;
            }
            else
            {
                ori += 2.0 * M_PI;
                if (ori < endOri - M_PI * 3.0 / 2.0)
                    ori += 2.0 * M_PI;
                else if (ori > endOri + M_PI / 2.0)
                    ori -= 2.0 * M_PI;
            }

            // Point time: a dataset time column wins; otherwise it is estimated
            // from the azimuth progress.  Note that 'ori' has already been
            // unfolded above, so (ori - startOri) grows monotonically over the
            // sweep and must NOT be wrapped (wrapping folds the second half of
            // the sweep to a negative time, which the clamp below turns into 0).
            double dt;
            if (t_rel_in && t_rel_in->size() == in->points.size())
                dt = (*t_rel_in)[idx[i]];
            else if (cfg_.intensity_is_time)
                dt = pt.intensity;
            else
                dt = cfg_.scan_period * (ori - startOri) / oriSpan;
            dt = std::min(std::max(dt, 0.0), cfg_.scan_period);

            scans[ring].push_back(pt);
            relTime[ring].push_back(dt);
            out.cloud->push_back(pt);
            out.t_rel.push_back(dt);
        }
        out.cloud->width = static_cast<uint32_t>(out.cloud->size());
        out.cloud->height = 1;

        // ============ DBG-A: 方位角排序 / t_rel 分布 / ring 分布 ============
        {
            static int dbgSweep = 0;
            const bool verbose = (dbgSweep++ % 10 == 0);
            // 方位角是否单调（决定 t_rel 公式是否成立）
            int backSteps = 0; double oriPrev = 0; bool first = true;
            double tmin = 1e30, tmax = -1e30; int tZero = 0, tMax = 0;
            int ringCnt[256] = { 0 }; int droppedRing = 0, droppedRange = 0;
            for (int i = 0; i < (int)in->size(); ++i) {
                const PointType& p = in->points[i];
                if (!pcl::isFinite(p)) continue;
                const double rng = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance) { droppedRange++; continue; }
                const double ang = atan2(p.z, sqrt(p.x * p.x + p.y * p.y)) * 180.0 / M_PI;
                const int r = velodyneRing(ang, cfg_.n_scans);
                if (r < 0) { droppedRing++; continue; }
                ringCnt[r]++;
                const double ori = -atan2(p.y, p.x);
                if (first) { oriPrev = ori; first = false; }
                else { if (wrapPi(ori - oriPrev) < -1e-3) backSteps++; oriPrev = ori; }
            }
            for (double d : out.t_rel) {
                if (d < tmin) tmin = d; if (d > tmax) tmax = d;
                if (d <= 1e-9) tZero++; if (d >= cfg_.scan_period - 1e-9) tMax++;
            }
            std::cout<<"[DBG-A] sweep="<<dbgSweep<<" pts_in="<<in->size()<<" kept="<<out.t_rel.size()
                     <<" t_rel=["<<tmin<<","<<tmax<<"] span="<<tmax - tmin
                     <<"  t=0:"<<tZero<<" t=period:"<<tMax<<"  scan_period="<<cfg_.scan_period<<"\n";
            std::cout << "[DBG-A] azimuth: span="<<oriSpan<<" rad, backward_steps="<<backSteps<<" (0 = 单调递增，越大越说明点序/旋转方向不符)\n";
            std::cout << "[DBG-A] rings: dropped_by_ring="<<droppedRing<<" dropped_by_range="<<droppedRange<<"  N_SCAN="<<cfg_.n_scans<<"  used_rings=";
            for (int r = 0; r < cfg_.n_scans; ++r) if (ringCnt[r]) std::cout<<r<<":"<<ringCnt[r]<<" ";
            std::cout<<"\n";
            if (verbose) {
                // intensity 范围：确认 t 是否被塞进 intensity 列
                double imin = 1e30, imax = -1e30;
                for (const auto& p : in->points) { if (p.intensity < imin) imin = p.intensity; if (p.intensity > imax) imax = p.intensity; }
                std::cout << "[DBG-A] intensity=["<<imin<<", "<<imax<<"] intensity_is_time="<<(int)cfg_.intensity_is_time<<"\n";
            }
        }

        // ---- per-ring curvature --------------------------------------
        struct Candidate
        {
            double curvature;
            int ring;
            int index;
        };
        std::vector<Candidate> candidates;

        for (int r = 0; r < cfg_.n_scans; r++)
        {
            const int n = static_cast<int>(scans[r].size());
            if (n < 12)
                continue;

            std::vector<bool> usable(n, false);
            for (int i = 5; i < n - 5; i++)
            {
                const PointType& pi = scans[r].points[i];
                double diff = 0.0;
                for (int j = -5; j <= 5; j++)
                {
                    if (j == 0) continue;
                    const PointType& pj = scans[r].points[i + j];
                    diff += std::fabs(pi.x - pj.x) + std::fabs(pi.y - pj.y) +
                            std::fabs(pi.z - pj.z);
                }
                usable[i] = true;
                candidates.push_back(Candidate{diff, r, i});
            }
        }

        if (candidates.empty())
            return false;

        const auto byCurvature = [](const Candidate& a, const Candidate& b)
        {
            return a.curvature > b.curvature;
        };
        std::sort(candidates.begin(), candidates.end(), byCurvature);

        // LOAM marks the +-5 neighbourhood of a selected feature as used so
        // that the features stay spread over the ring.
        std::vector<std::vector<bool>> picked(cfg_.n_scans);
        for (int r = 0; r < cfg_.n_scans; r++)
            picked[r].assign(scans[r].size(), false);

        const auto push = [&](const Candidate& c, std::vector<lidar_feature_point>& dst)
        {
            const PointType& pt = scans[c.ring].points[c.index];
            lidar_feature_point fp;
            fp.p = Triple(pt.x, pt.y, pt.z);
            fp.t_rel = relTime[c.ring][c.index];
            fp.ring = c.ring;
            dst.push_back(fp);
        };

        const auto neighbourhoodFree = [&](const Candidate& c)
        {
            const int n = static_cast<int>(picked[c.ring].size());
            for (int j = -5; j <= 5; j++)
            {
                const int k = c.index + j;
                if (k < 0 || k >= n) continue;
                if (picked[c.ring][k]) return false;
            }
            return true;
        };

        const auto markUsed = [&](const Candidate& c)
        {
            const int n = static_cast<int>(picked[c.ring].size());
            for (int j = -5; j <= 5; j++)
            {
                const int k = c.index + j;
                if (k < 0 || k >= n) continue;
                picked[c.ring][k] = true;
            }
        };

        // sharp: largest curvature first
        for (size_t i = 0; i < candidates.size() &&
                           static_cast<int>(out.edge.size()) < cfg_.max_edge; i++)
        {
            if (!neighbourhoodFree(candidates[i]))
                continue;
            // reject points on a vertical wall/ground boundary (LOAM)
            const Candidate& c = candidates[i];
            const int n = static_cast<int>(scans[c.ring].size());
            const PointType& pi = scans[c.ring].points[c.index];
            const PointType& pn = scans[c.ring].points[std::min(c.index + 5, n - 1)];
            const PointType& pf = scans[c.ring].points[std::max(c.index - 5, 0)];
            const double d1 = std::sqrt(pn.x * pn.x + pn.y * pn.y + pn.z * pn.z);
            const double d2 = std::sqrt(pf.x * pf.x + pf.y * pf.y + pf.z * pf.z);
            const double d0 = std::sqrt(pi.x * pi.x + pi.y * pi.y + pi.z * pi.z);
            if (std::fabs(d1 - d2) > 0.1 * std::min(d1, d2) &&
                std::fabs(2.0 * d0 - d1 - d2) > 0.2 * d0)
                continue;

            push(c, out.edge);
            markUsed(c);
        }

        // flat: smallest curvature first
        for (size_t i = candidates.size(); i-- > 0 &&
                            static_cast<int>(out.plane.size()) < cfg_.max_plane;)
        {
            if (!neighbourhoodFree(candidates[i]))
                continue;
            if (candidates[i].curvature > 0.02)   // not planar enough
                break;
            push(candidates[i], out.plane);
            markUsed(candidates[i]);
        }

        return !out.edge.empty() || !out.plane.empty();
    }

    // ================================================================
    // Livox : non-repetitive, k-NN curvature
    // ================================================================
    bool lidar_feature_livox::extract(const CloudPtr& in, double t_beg,
                                      lidar_feature_set& out,
                                      const std::vector<double>* t_rel_in)
    {
        out.clear();
        out.t_beg = t_beg;
        out.t_end = t_beg + cfg_.scan_period;

        if (!in || in->empty())
            return false;

        CloudPtr cloud(new CloudType());
        std::vector<int> idx;
        pcl::removeNaNFromPointCloud(*in, *cloud, idx);
        if (cloud->size() < static_cast<size_t>(cfg_.k_neighbors) + 1)
            return false;

        // ---- keep the finite / in-range points, remember the sweep order --
        CloudPtr valid(new CloudType());
        std::vector<double> tRel;
        valid->reserve(cloud->size());
        tRel.reserve(cloud->size());

        const int total = static_cast<int>(cloud->size());
        for (int i = 0; i < total; i++)
        {
            const PointType& pt = cloud->points[i];
            if (!pcl::isFinite(pt))
                continue;
            const double rng = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
            if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance)
                continue;

            valid->push_back(pt);
            // A solid state lidar has no ring structure, so the sweep time is
            // taken from the point order (unless the driver encodes it in the
            // intensity column).
            double dt = (t_rel_in && t_rel_in->size() == in->points.size())
                            ? (*t_rel_in)[idx[i]]
                            : (cfg_.intensity_is_time
                                   ? static_cast<double>(pt.intensity)
                                   : cfg_.scan_period * (static_cast<double>(i) /
                                                         std::max(total - 1, 1)));
            tRel.push_back(std::min(std::max(dt, 0.0), cfg_.scan_period));
        }

        const int n = static_cast<int>(valid->size());
        if (n < cfg_.k_neighbors + 1)
            return false;

        // ---- k-NN curvature -------------------------------------------
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(valid);

        std::vector<float> curvature(n, 0.0f);
        std::vector<int> nnIdx;
        std::vector<float> nnDist;
        const int k = std::min(cfg_.k_neighbors, n - 1);

        out.cloud = valid;
        out.t_rel = tRel;

        for (int i = 0; i < n; i++)
        {
            if (tree.nearestKSearch(valid->points[i], k + 1, nnIdx, nnDist) <= 1)
                continue;

            const PointType& pi = valid->points[i];
            double diff = 0.0;
            for (size_t j = 1; j < nnIdx.size(); j++)
            {
                const PointType& pj = valid->points[nnIdx[j]];
                diff += std::fabs(pi.x - pj.x) + std::fabs(pi.y - pj.y) +
                        std::fabs(pi.z - pj.z);
            }
            const double rng = std::sqrt(pi.x * pi.x + pi.y * pi.y + pi.z * pi.z);
            curvature[i] = static_cast<float>(diff / (k * std::max(rng, 1e-3)));
        }

        // ---- voxel uniformisation -------------------------------------
        // The non-repetitive pattern concentrates many points in the centre of
        // the FOV; keeping only the best candidate per voxel keeps the feature
        // distribution usable for registration.
        const double leaf = std::max(cfg_.voxel_leaf, 1e-3);
        std::unordered_map<VoxelKey, int, VoxelHash> bestEdge;   // voxel -> point
        std::unordered_map<VoxelKey, int, VoxelHash> bestPlane;

        for (int i = 0; i < n; i++)
        {
            const PointType& pt = valid->points[i];
            const VoxelKey key = voxelOf(Triple(pt.x, pt.y, pt.z), leaf);

            auto e = bestEdge.find(key);
            if (e == bestEdge.end() || curvature[i] > curvature[e->second])
                bestEdge[key] = i;

            auto p = bestPlane.find(key);
            if (p == bestPlane.end() || curvature[i] < curvature[p->second])
                bestPlane[key] = i;
        }

        std::vector<int> edgeIdx, planeIdx;
        edgeIdx.reserve(bestEdge.size());
        planeIdx.reserve(bestPlane.size());
        for (const auto& kv : bestEdge)
            edgeIdx.push_back(kv.second);
        for (const auto& kv : bestPlane)
            planeIdx.push_back(kv.second);

        // keep the strongest edges, capped
        std::sort(edgeIdx.begin(), edgeIdx.end(),
            [&](int a, int b) { return curvature[a] > curvature[b]; });
        if (static_cast<int>(edgeIdx.size()) > cfg_.max_edge)
            edgeIdx.resize(cfg_.max_edge);

        std::sort(planeIdx.begin(), planeIdx.end(),
            [&](int a, int b) { return curvature[a] < curvature[b]; });
        if (static_cast<int>(planeIdx.size()) > cfg_.max_plane)
            planeIdx.resize(cfg_.max_plane);

        const auto toFeature = [&](int i)
        {
            const PointType& pt = valid->points[i];
            lidar_feature_point fp;
            fp.p = Triple(pt.x, pt.y, pt.z);
            fp.t_rel = tRel[i];
            fp.ring = 0;
            return fp;
        };

        for (int i : edgeIdx)
            out.edge.push_back(toFeature(i));
        for (int i : planeIdx)
            out.plane.push_back(toFeature(i));

        return !out.edge.empty() || !out.plane.empty();
    }

    // ================================================================
    // Motion compensation
    // ================================================================
    bool lidar_deskew(const lidar_feature_set& in,
                      double t_ref,
                      const lidar_pose_lookup& lookup,
                      const SO3& R_bl,
                      const Triple& t_bl,
                      lidar_feature_set& out)
    {
        out.clear();
        out.t_beg = t_ref;
        out.t_end = t_ref;

        if (!lookup)
            return false;

        SO3 R_ref, R_i;
        Triple t_ref_p, t_i;
        if (!lookup(t_ref, R_ref, t_ref_p))
            return false;

        const SO3 R_ref_T = R_ref.transpose();
        const SO3 R_bl_T = R_bl.transpose();

        // The sweep timestamp is the measurement origin; t_ref is only the
        // epoch the compensated cloud is expressed in.  Using t_ref as the
        // origin would shift every point time by (t_ref - sweep start), i.e.
        // by the motion between the keyframe and the sweep.
        const double t_sweep = (in.t_beg > 0.0) ? in.t_beg : t_ref;

        // Evaluate the pose provider only at the two ends of the sweep and
        // interpolate in between (linear position, slerp rotation): calling it
        // per point costs ~20x more and the intra-sweep motion is smooth.
        sweep_pose_ramp ramp;
        {
            double tr_lo = 0.0, tr_hi = 0.0;
            bool have = false;
            auto scan = [&](double v) {
                if (!have) { tr_lo = tr_hi = v; have = true; }
                else { tr_lo = std::min(tr_lo, v); tr_hi = std::max(tr_hi, v); }
            };
            for (const lidar_feature_point& f : in.edge)  scan(f.t_rel);
            for (const lidar_feature_point& f : in.plane) scan(f.t_rel);
            for (double v : in.t_rel) scan(v);
            if (!have || !ramp.init(lookup, t_sweep + tr_lo, t_sweep + tr_hi))
                return false;
        }

        const auto compensate = [&](const std::vector<lidar_feature_point>& src,
                                    std::vector<lidar_feature_point>& dst)
        {
            dst.reserve(src.size());
            for (const lidar_feature_point& f : src)
            {
                ramp.at(t_sweep, f.t_rel, R_i, t_i);

                // lidar frame at t_point -> body -> ECEF
                const Triple p_b = R_bl * f.p + t_bl;
                const Triple p_w = R_i * p_b + t_i;

                // ECEF -> body at t_ref -> lidar frame at t_ref
                const Triple p_b_ref = R_ref_T * (p_w - t_ref_p);
                lidar_feature_point g;
                g.p = R_bl_T * (p_b_ref - t_bl);
                g.t_rel = f.t_rel;
                g.ring = f.ring;
                dst.push_back(g);
            }
        };

        compensate(in.edge, out.edge);
        compensate(in.plane, out.plane);

        if (in.cloud && !in.cloud->empty() && in.t_rel.size() == in.cloud->size())
            lidar_deskew_cloud(in.cloud, in.t_rel, t_sweep, t_ref, lookup, R_bl, t_bl, out.cloud);

        return !out.edge.empty() || !out.plane.empty();
    }

    bool lidar_deskew_cloud(const CloudPtr& in,
                            const std::vector<double>& t_rel,
                            double t_sweep,
                            double t_ref,
                            const lidar_pose_lookup& lookup,
                            const SO3& R_bl,
                            const Triple& t_bl,
                            CloudPtr& out)
    {
        out.reset(new CloudType());
        if (!in || !lookup)
            return false;
        if (in->empty() || t_rel.size() != in->size())
            return false;

        SO3 R_ref, R_i;
        Triple t_ref_p, t_i;
        if (!lookup(t_ref, R_ref, t_ref_p))
            return false;

        const SO3 R_ref_T = R_ref.transpose();
        const SO3 R_bl_T = R_bl.transpose();

        sweep_pose_ramp ramp;
        {
            double tr_lo = t_rel[0], tr_hi = t_rel[0];
            for (double v : t_rel) { tr_lo = std::min(tr_lo, v); tr_hi = std::max(tr_hi, v); }
            if (!ramp.init(lookup, t_sweep + tr_lo, t_sweep + tr_hi))
                return false;
        }

        out->reserve(in->size());
        for (size_t k = 0; k < in->size(); k++)
        {
            const PointType& src = in->points[k];
            if (!pcl::isFinite(src))
                continue;

            ramp.at(t_sweep, t_rel[k], R_i, t_i);

            const Triple p_b = R_bl * Triple(src.x, src.y, src.z) + t_bl;
            const Triple p_w = R_i * p_b + t_i;
            const Triple p_ref = R_bl_T * (R_ref_T * (p_w - t_ref_p) - t_bl);

            PointType dst;
            dst.x = static_cast<float>(p_ref.x());
            dst.y = static_cast<float>(p_ref.y());
            dst.z = static_cast<float>(p_ref.z());
            dst.intensity = src.intensity;
            out->push_back(dst);
        }

        out->width = static_cast<uint32_t>(out->size());
        out->height = 1;
        return !out->empty();
    }

}  // namespace hwa_lidar
