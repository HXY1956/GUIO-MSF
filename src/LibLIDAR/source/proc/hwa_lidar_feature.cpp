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

        /// DEBUG / A-B switch (2026-09-23): ignore the per-point sweep time,
        /// i.e. treat every sweep as if it were measured instantaneously.  The
        /// motion compensation then becomes an identity, so a run with this on
        /// isolates "how much of the map error comes from the deskew / time
        /// base" from everything else (the map placement metric `at` and the
        /// LiDAR residual both react immediately).  Diagnostics follow:
        /// max_deskew_move / ramp_motion collapse to ~0 in the batch line.
        /// Default false = normal behaviour; flip, rebuild, run once.
        const bool kIgnorePointTime = false;

        /// Vertical angle -> ring index.
        ///
        /// The classic LOAM formula it used to contain assumes a VLP-16/32/64
        /// beam pattern: non-uniform beams inside +-15 deg.  A sensor with
        /// uniformly spaced beams (e.g. Ouster, +-16.6 deg) is mapped by that
        /// formula onto a subset of the ring ids - the runtime log showed
        /// `used_rings=... 1:49 2:407 ... 11:889 15:981`, i.e. rings 1/2 got an
        /// order of magnitude fewer points than the rest - so the +-5
        /// neighbourhood used to estimate the curvature then spanned *different
        /// beams* and the resulting "plane"/"edge" features were meaningless.
        /// Feeding those features into the LiDAR factors is why enabling them
        /// made the trajectory drift instead of stabilising it.
        ///
        /// A uniform assignment over the sweep's own vertical-angle range is used
        /// instead: exactly one ring per beam for a uniform sensor, and still an
        /// angularly local band for a VLP (its beams are ~2 deg apart).
        inline int velodyneRing(double angle_deg, int n_scans, double angle_min, double angle_max)
        {
            if (n_scans <= 0)
                return -1;
            const double span = angle_max - angle_min;
            if (span < 1e-3)
                return -1;
            const double bin = (angle_deg - angle_min) / span * static_cast<double>(n_scans);
            const int id = static_cast<int>(std::floor(bin));
            if (id < 0 || id >= n_scans)
                return -1;
            return id;
        }

        inline int azimuthColumn(const PointType& pt, int columns)
        {
            if (columns <= 0)
                return -1;
            double az = std::atan2(static_cast<double>(pt.y),
                                   static_cast<double>(pt.x)) + M_PI;
            const double two_pi = 2.0 * M_PI;
            az -= two_pi * std::floor(az / two_pi);
            int col = static_cast<int>(std::floor(az / two_pi * columns));
            return std::max(0, std::min(columns - 1, col));
        }

        inline int circularColumnGap(int a, int b, int columns)
        {
            const int d = std::abs(a - b);
            return std::min(d, std::max(0, columns - d));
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
        // ================================================================
        // Plane patch validation (MSF lidar_frame::ExtractPlanarPatches)
        //
        // A "plane" candidate is only kept when its own k-NN neighbourhood
        // really spans ONE plane.  Without this the factor stage can only
        // reject a bad plane point indirectly, through whatever neighbourhood
        // it happens to find in the map, so a point whose own neighbourhood is
        // non-planar - wall/ground boundary, occlusion edge, moving object,
        // sparse far beam - can enter the feature map and the residuals.
        //
        // Checks (MSF ExtractPlanarPatches / CalPlanarPatch):
        //   1. k-NN(kPatchKnn) inside the filtered sweep, the last neighbour
        //      within kPatchBaseDist + kPatchRangeGain * range,
        //   2. the neighbourhood is flat: lambda0 <= kPatchFlatRatio*lambda1,
        //   3. every neighbour lies within kPatchValidDist of the fitted plane
        //      (MSF "planeValid"),
        //   4. the PCA normal and the least-squares (A x + B y + C z + 1 = 0)
        //      normal agree within kPatchNormalTol (MSF delta_norm); the LS
        //      form is skipped when the plane passes through the sensor, where
        //      that parameterisation is ill conditioned.
        //
        // The distance gate is scaled with the point range: MSF uses a fixed
        // 2 m, which is about 5 beams for a VLP-16 beam pattern but only about
        // 1 beam for a uniform 16-beam sensor at 50 m, so a fixed gate would
        // silently discard the whole far field - the part of the cloud that
        // constrains yaw.
        // ================================================================
        int validatePlanePatches(std::vector<lidar_feature_point>& plane,
                                 const CloudPtr& ref)
        {
            const int    kPatchKnn = 8;
            const double kPatchBaseDist = 2.0;    // MSF: pointSearchSqDis[7] < 4
            const double kPatchRangeGain = 0.06;  // + 6% of the point range
            const double kPatchValidDist = 0.2;   // MSF planeValid [m]
            const double kPatchFlatRatio = 0.1;   // lambda0 <= 0.1 * lambda1
            const double kPatchNormalTol = 0.2;   // MSF delta_norm

            if (plane.empty() || !ref || ref->empty())
                return 0;

            pcl::KdTreeFLANN<PointType> tree;
            tree.setInputCloud(ref);

            std::vector<lidar_feature_point> kept;
            kept.reserve(plane.size());

            std::vector<int> nnIdx(kPatchKnn);
            std::vector<float> nnDist2(kPatchKnn);

            for (const lidar_feature_point& f : plane)
            {
                PointType q;
                q.x = static_cast<float>(f.p.x());
                q.y = static_cast<float>(f.p.y());
                q.z = static_cast<float>(f.p.z());
                q.intensity = 0.0f;

                const int found = tree.nearestKSearch(q, kPatchKnn, nnIdx, nnDist2);
                if (found < kPatchKnn)
                    continue;

                const double rng = f.p.norm();
                const double max_dist = kPatchBaseDist + kPatchRangeGain * rng;
                if (nnDist2[found - 1] > max_dist * max_dist)
                    continue;

                Triple mean = Triple::Zero();
                for (int k = 0; k < found; k++)
                {
                    const PointType& p = ref->points[nnIdx[k]];
                    mean += Triple(p.x, p.y, p.z);
                }
                mean /= static_cast<double>(found);

                Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
                for (int k = 0; k < found; k++)
                {
                    const PointType& p = ref->points[nnIdx[k]];
                    const Triple d = Triple(p.x, p.y, p.z) - mean;
                    cov += d * d.transpose();
                }
                cov /= static_cast<double>(found);

                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
                const Eigen::Vector3d& lam = es.eigenvalues();
                if (!(lam(0) <= kPatchFlatRatio * lam(1)) || lam(1) <= 0.0)
                    continue;

                const Eigen::Vector3d n = es.eigenvectors().col(0);

                // every neighbour must actually lie on the fitted plane
                bool on_plane = true;
                for (int k = 0; k < found; k++)
                {
                    const PointType& p = ref->points[nnIdx[k]];
                    const Triple d = Triple(p.x, p.y, p.z) - mean;
                    if (std::fabs(d.dot(n)) > kPatchValidDist)
                    {
                        on_plane = false;
                        break;
                    }
                }
                if (!on_plane)
                    continue;

                // MSF cross check: PCA normal vs the least squares normal of
                // A x + B y + C z + 1 = 0 (skipped when ill conditioned).
                Eigen::MatrixXd A(found, 3);
                Eigen::MatrixXd rhs = Eigen::MatrixXd::Constant(found, 1, -1.0);
                for (int k = 0; k < found; k++)
                {
                    const PointType& p = ref->points[nnIdx[k]];
                    A(k, 0) = p.x;
                    A(k, 1) = p.y;
                    A(k, 2) = p.z;
                }
                const Eigen::Vector3d nls = A.colPivHouseholderQr().solve(rhs);
                if (nls.norm() > 1e-3)
                {
                    const Eigen::Vector3d nl = nls.normalized();
                    if (std::min((n - nl).norm(), (n + nl).norm()) > kPatchNormalTol)
                        continue;
                }

                kept.push_back(f);
            }

            const int dropped = static_cast<int>(plane.size() - kept.size());
            plane.swap(kept);
            return dropped;
        }
    }  // namespace

    // ================================================================
    // Velodyne : ring based LOAM sweep
    // ================================================================
    bool lidar_feature_velodyne::extract(const CloudPtr& in, double t_beg,
                                         lidar_feature_set& out,
                                         const std::vector<double>* t_rel_in,
                                         const std::vector<int>* ring_in,
                                         const CloudPtr* projection_in)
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

        const bool have_projection =
            projection_in && *projection_in &&
            (*projection_in)->size() == in->points.size();
        const CloudPtr& projection = have_projection ? *projection_in : in;
        const bool have_rings = ring_in && ring_in->size() == projection->points.size();
        const int image_cols = std::max(32, cfg_.range_image_cols);

        // ---- vertical angle range (fallback when ring is unavailable) --
        double angle_min = 0.0, angle_max = 0.0;
        if (!have_rings)
        {
            bool first = true;
            for (const PointType& pt : projection->points)
            {
                const double rng = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
                if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance)
                    continue;
                const double ang = std::atan2(pt.z, std::sqrt(pt.x * pt.x + pt.y * pt.y)) * 180.0 / M_PI;
                if (first) { angle_min = angle_max = ang; first = false; }
                angle_min = std::min(angle_min, ang);
                angle_max = std::max(angle_max, ang);
            }
            if (first)
                return false;
        }

        // ---- LIO-SAM style range image --------------------------------
        //
        // A row is a physical beam and a column is a quantised azimuth bin.
        // Collisions are resolved exactly like imageProjection.cpp: keep the
        // first point occupying a cell.  Feature neighbours are later taken
        // in row-major order and rejected across empty-column gaps, so neither
        // the packet order nor a jump to another beam can influence the
        // smoothness neighbourhood.
        struct RangeCell
        {
            int index = -1;
            int column = -1;
        };
        std::vector<RangeCell> image(
            static_cast<size_t>(std::max(cfg_.n_scans, 1)) * image_cols);

        const double start_ori = -std::atan2(projection->points.front().y,
                                             projection->points.front().x);
        int occupied = 0;
        int collisions = 0;
        for (int i = 0; i < cloudSize; i++)
        {
            const PointType& pt = cloud->points[i];
            const PointType& geo = projection->points[idx[i]];
            if (!pcl::isFinite(pt) || !pcl::isFinite(geo))
                continue;

            const double rng =
                std::sqrt(geo.x * geo.x + geo.y * geo.y + geo.z * geo.z);
            if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance)
                continue;

            int ring = -1;
            if (have_rings)
            {
                ring = (*ring_in)[idx[i]];
            }
            else
            {
                const double angle =
                    std::atan2(geo.z, std::sqrt(geo.x * geo.x + geo.y * geo.y))
                    * 180.0 / M_PI;
                ring = velodyneRing(angle, cfg_.n_scans, angle_min, angle_max);
            }
            if (ring < 0 || ring >= cfg_.n_scans)
                continue;

            const int column = azimuthColumn(geo, image_cols);
            RangeCell& cell = image[static_cast<size_t>(ring) * image_cols + column];
            if (cell.index >= 0)
            {
                ++collisions;
                continue;
            }
            cell.index = i;
            cell.column = column;
            ++occupied;
        }

        std::vector<CloudType> scans(cfg_.n_scans);
        std::vector<std::vector<double>> relTime(cfg_.n_scans);
        std::vector<std::vector<int>> scanColumns(cfg_.n_scans);
        out.cloud.reset(new CloudType());
        out.cloud->reserve(occupied);
        out.t_rel.reserve(occupied);

        for (int r = 0; r < cfg_.n_scans; r++)
        {
            for (int col = 0; col < image_cols; col++)
            {
                const RangeCell& cell =
                    image[static_cast<size_t>(r) * image_cols + col];
                if (cell.index < 0)
                    continue;

                const int i = cell.index;
                const PointType& pt = cloud->points[i];
                const PointType& geo = projection->points[i];
                double dt = 0.0;
                if (t_rel_in && t_rel_in->size() == in->points.size())
                {
                    dt = (*t_rel_in)[idx[i]];
                }
                else if (cfg_.intensity_is_time)
                {
                    dt = geo.intensity;
                }
                else
                {
                    const double ori = -std::atan2(geo.y, geo.x);
                    const double d_ori = wrapPi(ori - start_ori);
                    dt = cfg_.scan_period *
                         std::max(0.0, d_ori) / (2.0 * M_PI);
                }
                dt = std::min(std::max(dt, 0.0), cfg_.scan_period);
                if (kIgnorePointTime)
                    dt = 0.0;

                scans[r].push_back(pt);
                relTime[r].push_back(dt);
                scanColumns[r].push_back(cell.column);
                out.cloud->push_back(pt);
                out.t_rel.push_back(dt);
            }
        }
        out.cloud->width = static_cast<uint32_t>(out.cloud->size());
        out.cloud->height = 1;

        // ============ DBG-A: range image / t_rel / ring diagnostics ============
        {
            static int dbgSweep = 0;
            const bool verbose = (dbgSweep++ % 10 == 0);
            int backSteps = 0; double oriPrev = 0; bool first = true;
            double tmin = 1e30, tmax = -1e30; int tZero = 0, tMax = 0;
            int ringCnt[256] = { 0 }; int droppedRing = 0, droppedRange = 0;
            for (int i = 0; i < (int)projection->size(); ++i) {
                const PointType& p = projection->points[i];
                if (!pcl::isFinite(p)) continue;
                const double rng = sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
                if (rng < cfg_.close_threshold || rng > cfg_.max_edge_distance) { droppedRange++; continue; }
                int r = -1;
                if (have_rings)
                    r = (*ring_in)[idx[i]];
                else {
                    const double ang = atan2(p.z, sqrt(p.x * p.x + p.y * p.y)) * 180.0 / M_PI;
                    r = velodyneRing(ang, cfg_.n_scans, angle_min, angle_max);
                }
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
                     <<" range_image="<<cfg_.n_scans<<"x"<<image_cols
                     <<" occupied="<<occupied<<" collisions="<<collisions
                     <<" t_rel=["<<tmin<<","<<tmax<<"] span="<<tmax - tmin
                     <<"  t=0:"<<tZero<<" t=period:"<<tMax<<"  scan_period="<<cfg_.scan_period<<"\n";
            std::cout << "[DBG-A] input packet order: backward_azimuth_steps="<<backSteps<<"\n";
            std::cout << "[DBG-A] rings: dropped_by_ring="<<droppedRing<<" dropped_by_range="<<droppedRange<<"  N_SCAN="<<cfg_.n_scans<<"  used_rings=";
            for (int r = 0; r < cfg_.n_scans; ++r) if (ringCnt[r]) std::cout<<r<<":"<<ringCnt[r]<<" ";
            std::cout<<"\n";
            if (verbose) {
                // intensity 范围：确认 t 是否被塞进 intensity 列
                double imin = 1e30, imax = -1e30;
                for (const auto& p : projection->points) { if (p.intensity < imin) imin = p.intensity; if (p.intensity > imax) imax = p.intensity; }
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
        const int kNeighborHalfSpan = 5;
        const int kMaxColumnGap = 10;

        for (int r = 0; r < cfg_.n_scans; r++)
        {
            const int n = static_cast<int>(scans[r].size());
            if (n < 12)
                continue;

            for (int i = 0; i < n; i++)
            {
                const PointType& pi = scans[r].points[i];
                double diff = 0.0;
                int neighbours = 0;
                for (int dir : {-1, 1})
                {
                    for (int step = 1; step <= kNeighborHalfSpan; step++)
                    {
                        const int k = i + dir * step;
                        if (k < 0 || k >= n)
                            break;
                        if (circularColumnGap(scanColumns[r][i],
                                              scanColumns[r][k],
                                              image_cols) > kMaxColumnGap)
                            break;
                        const PointType& pj = scans[r].points[k];
                        diff += std::fabs(pi.x - pj.x) +
                                std::fabs(pi.y - pj.y) +
                                std::fabs(pi.z - pj.z);
                        ++neighbours;
                    }
                }
                if (neighbours < 6)
                    continue;

                // LOAM smoothness normalised by the point range, so the value is
                // an ANGLE (rad) and the planarity test below is scale free.
                // The raw L1 sum over +-5 neighbours grows with the range and
                // the point spacing: a perfectly flat wall at 10 m already gives
                // ~0.5, so the former absolute cut-off of 0.02 could never be
                // met and 'plane' stayed empty for every sweep (plane=0 in the
                // logs), silently disabling all plane factors of the LiDAR.
                const double rng = std::max(
                    std::sqrt(static_cast<double>(pi.x) * pi.x + static_cast<double>(pi.y) * pi.y +
                              static_cast<double>(pi.z) * pi.z), 1.0);
                candidates.push_back(
                    Candidate{diff / (static_cast<double>(neighbours) * rng), r, i});
            }
        }

        if (candidates.empty())
            return false;

        const auto byCurvature = [](const Candidate& a, const Candidate& b)
        {
            return a.curvature > b.curvature;
        };

        // LOAM marks the +-5 neighbourhood of a selected feature as used so
        // that the features stay spread over the ring.
        std::vector<std::vector<bool>> picked(cfg_.n_scans);
        for (int r = 0; r < cfg_.n_scans; r++)
            picked[r].assign(scans[r].size(), false);
        // which points actually became edges (the surface cloud is
        // "everything else", so this has to be tracked separately from the
        // +-5 mask above)
        std::vector<std::vector<bool>> is_edge(cfg_.n_scans);
        for (int r = 0; r < cfg_.n_scans; r++)
            is_edge[r].assign(scans[r].size(), false);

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
            if (picked[c.ring][c.index])
                return false;
            for (int dir : {-1, 1})
            {
                for (int step = 1; step <= kNeighborHalfSpan; step++)
                {
                    const int k = c.index + dir * step;
                    if (k < 0 || k >= n)
                        break;
                    if (circularColumnGap(scanColumns[c.ring][c.index],
                                          scanColumns[c.ring][k],
                                          image_cols) > kMaxColumnGap)
                        break;
                    if (picked[c.ring][k])
                        return false;
                }
            }
            return true;
        };

        const auto markUsed = [&](const Candidate& c)
        {
            const int n = static_cast<int>(picked[c.ring].size());
            picked[c.ring][c.index] = true;
            for (int dir : {-1, 1})
            {
                for (int step = 1; step <= kNeighborHalfSpan; step++)
                {
                    const int k = c.index + dir * step;
                    if (k < 0 || k >= n)
                        break;
                    if (circularColumnGap(scanColumns[c.ring][c.index],
                                          scanColumns[c.ring][k],
                                          image_cols) > kMaxColumnGap)
                        break;
                    picked[c.ring][k] = true;
                }
            }
        };

        const auto neighbourAt = [&](const Candidate& c, int dir)
        {
            const int n = static_cast<int>(scans[c.ring].size());
            int index = c.index;
            for (int step = 1; step <= kNeighborHalfSpan; step++)
            {
                const int k = c.index + dir * step;
                if (k < 0 || k >= n)
                    break;
                if (circularColumnGap(scanColumns[c.ring][c.index],
                                      scanColumns[c.ring][k],
                                      image_cols) > kMaxColumnGap)
                    break;
                index = k;
            }
            return index;
        };

        // =====================================================================
        // Edge layout ported from LIO-SAM (featureExtraction.cpp):
        // every ring is split into 6 sub-regions and at most kEdgePerSector
        // points of a sub-region become edges.  The previous behaviour - a
        // GLOBAL top-K over the whole sweep - lets one strong structure (a
        // nearby wall, a tree) consume the entire edge budget: the rest of the
        // FOV then has no edge features at all, and the rotations lose their
        // lever arms.
        // =====================================================================
        const int    kSectors = 6;              // LIO-SAM: 6 sub-regions per ring
        const int    kEdgePerSector = 20;       // LIO-SAM: largestPickedNum <= 20
        const double kEdgeCurvatureRad = 0.08;  // "rougher than planar" floor
        const int    kUnlimited = 1 << 30;
        const int    edge_cap = (cfg_.max_edge > 0) ? cfg_.max_edge : kUnlimited;

        std::vector<std::vector<int>> ring_cand(cfg_.n_scans);
        for (size_t i = 0; i < candidates.size(); i++)
            ring_cand[candidates[i].ring].push_back(static_cast<int>(i));

        for (int r = 0; r < cfg_.n_scans; r++)
        {
            const std::vector<int>& cidx = ring_cand[r];
            if (cidx.empty())
                continue;
            const int n = static_cast<int>(scans[r].size());
            for (int s = 0; s < kSectors; s++)
            {
                const int sp = n * s / kSectors;
                const int ep = n * (s + 1) / kSectors - 1;      // inclusive
                if (sp > ep)
                    continue;

                std::vector<int> local;
                for (int ci : cidx)
                    if (candidates[ci].index >= sp && candidates[ci].index <= ep)
                        local.push_back(ci);
                if (local.empty())
                    continue;
                std::sort(local.begin(), local.end(),
                    [&](int a, int b) { return byCurvature(candidates[a], candidates[b]); });

                int taken = 0;
                for (int ci : local)
                {
                    if (taken >= kEdgePerSector)
                        break;
                    if (static_cast<int>(out.edge.size()) >= edge_cap)
                        break;
                    const Candidate& c = candidates[ci];
                    if (c.curvature <= kEdgeCurvatureRad)   // sorted: the rest is smoother
                        break;
                    if (!neighbourhoodFree(c))
                        continue;
                    // reject points on a vertical wall/ground boundary (LOAM)
                    const PointType& pi = scans[c.ring].points[c.index];
                    const PointType& pn = scans[c.ring].points[neighbourAt(c, 1)];
                    const PointType& pf = scans[c.ring].points[neighbourAt(c, -1)];
                    const double d1 = std::sqrt(pn.x * pn.x + pn.y * pn.y + pn.z * pn.z);
                    const double d2 = std::sqrt(pf.x * pf.x + pf.y * pf.y + pf.z * pf.z);
                    const double d0 = std::sqrt(pi.x * pi.x + pi.y * pi.y + pi.z * pi.z);
                    if (std::fabs(d1 - d2) > 0.1 * std::min(d1, d2) &&
                        std::fabs(2.0 * d0 - d1 - d2) > 0.2 * d0)
                        continue;

                    push(c, out.edge);
                    is_edge[c.ring][c.index] = true;
                    markUsed(c);
                    ++taken;
                }
            }
        }

        // =====================================================================
        // Surface (plane) cloud, ported from LIO-SAM: EVERY point that did not
        // become an edge, voxel-downsampled - not "the flattest N points".  The
        // old flatness ranking filled the whole plane budget with the flattest
        // surface of the sweep (in a campus scene almost always the ground), so
        // the point-to-plane residuals only constrained the vertical / attitude
        // directions and could not correct yaw or x-y drift.  LIO-SAM's surface
        // set always contains walls, poles and curbs, which is what makes its
        // scan-to-map able to correct all directions.
        //
        // The per-point quality gate moves to the association stage
        // (_associate(), kPlaneValidDist = 0.2 m), exactly as in LIO-SAM; the
        // selection-side validatePlanePatches() is therefore not applied here.
        //
        // The averaging is done by hand (not pcl::VoxelGrid) so the feature
        // keeps its averaged measurement time for diagnostics; coordinates
        // being averaged are already in the deskewed reference frame.
        // =====================================================================
        {
            const double leaf = std::max(cfg_.voxel_leaf, 1e-3);
            struct SurfAcc
            {
                double x = 0.0, y = 0.0, z = 0.0, t_rel = 0.0;
                int    n = 0;
                int    ring = 0;
            };
            std::map<long long, SurfAcc> vox;      // ordered => reproducible
            for (int r = 0; r < cfg_.n_scans; r++)
            {
                const int n = static_cast<int>(scans[r].size());
                for (int i = 0; i < n; i++)
                {
                    if (is_edge[r][i])
                        continue;
                    const PointType& p = scans[r].points[i];
                    const long long ix = static_cast<long long>(std::floor(p.x / leaf));
                    const long long iy = static_cast<long long>(std::floor(p.y / leaf));
                    const long long iz = static_cast<long long>(std::floor(p.z / leaf));
                    const long long key = ((ix & 0x1FFFFF) << 42) |
                                          ((iy & 0x1FFFFF) << 21) |
                                           (iz & 0x1FFFFF);
                    SurfAcc& a = vox[key];
                    if (a.n == 0)
                        a.ring = r;
                    a.x += p.x; a.y += p.y; a.z += p.z;
                    a.t_rel += relTime[r][i];
                    a.n++;
                }
            }

            const int plane_cap = (cfg_.max_plane > 0) ? cfg_.max_plane : kUnlimited;
            out.plane.reserve(vox.size());
            for (std::map<long long, SurfAcc>::const_iterator it = vox.begin();
                 it != vox.end() && static_cast<int>(out.plane.size()) < plane_cap; ++it)
            {
                const SurfAcc& a = it->second;
                lidar_feature_point fp;
                fp.p = Triple(a.x / a.n, a.y / a.n, a.z / a.n);
                fp.t_rel = a.t_rel / a.n;
                fp.ring = a.ring;
                out.plane.push_back(fp);
            }

            // ---- diagnostics (every 20th sweep): counts + the two properties
            // that decide whether the LiDAR can really correct the pose: the
            // distribution of the surface normals (a ground-only set cannot fix
            // yaw / x-y) and the spatial spread.
            static int layout_dbg = 0;
            const int kDiagKnn = 8;      // k-NN for the sampled PCA normals
            if (layout_dbg++ % 20 == 0)
            {
                int horiz = 0, vert = 0, obli = 0;
                if (out.plane.size() >= kDiagKnn)
                {
                    CloudPtr pc(new CloudType());
                    pc->reserve(out.plane.size());
                    for (const lidar_feature_point& f : out.plane)
                    {
                        PointType q;
                        q.x = static_cast<float>(f.p.x());
                        q.y = static_cast<float>(f.p.y());
                        q.z = static_cast<float>(f.p.z());
                        q.intensity = 0.0f;
                        pc->push_back(q);
                    }
                    pcl::KdTreeFLANN<PointType> tree;
                    tree.setInputCloud(pc);
                    const size_t step = std::max<size_t>(1, out.plane.size() / 200);
                    std::vector<int> nn(kDiagKnn);
                    std::vector<float> d2(kDiagKnn);
                    for (size_t k = 0; k < out.plane.size(); k += step)
                    {
                        if (tree.nearestKSearch(pc->points[k], kDiagKnn, nn, d2) < kDiagKnn)
                            continue;
                        Triple mean = Triple::Zero();
                        for (int j = 0; j < kDiagKnn; j++)
                            mean += Triple(pc->points[nn[j]].x, pc->points[nn[j]].y,
                                           pc->points[nn[j]].z);
                        mean /= static_cast<double>(kDiagKnn);
                        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
                        for (int j = 0; j < kDiagKnn; j++)
                        {
                            const Triple d = Triple(pc->points[nn[j]].x, pc->points[nn[j]].y,
                                                    pc->points[nn[j]].z) - mean;
                            cov += d * d.transpose();
                        }
                        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(cov);
                        if (!(es.eigenvalues()(0) <= 0.3 * es.eigenvalues()(1)))
                            continue;
                        const double nz = std::fabs(es.eigenvectors().col(0).z());
                        if (nz >= 0.8)      ++horiz;
                        else if (nz <= 0.3) ++vert;
                        else                ++obli;
                    }
                }

                std::map<long long, int> cells;      // 1 m XY cells
                for (const lidar_feature_point& f : out.plane)
                {
                    const long long ix = static_cast<long long>(std::floor(f.p.x()));
                    const long long iy = static_cast<long long>(std::floor(f.p.y()));
                    cells[((ix & 0x3FFFFF) << 22) | (iy & 0x3FFFFF)]++;
                }
                long top = 0;
                if (!cells.empty())
                {
                    std::vector<int> c;
                    c.reserve(cells.size());
                    for (std::map<long long, int>::iterator it = cells.begin();
                         it != cells.end(); ++it)
                        c.push_back(it->second);
                    std::sort(c.begin(), c.end(),
                              [](int a, int b) { return a > b; });
                    const size_t k10 = std::max<size_t>(1, c.size() / 10);
                    for (size_t i = 0; i < k10; i++) top += c[i];
                }
                std::cout << "[DBG-A] feats(lio-sam layout): edge=" << out.edge.size()
                          << " surface=" << out.plane.size()
                          << " | normals: horiz=" << horiz << " vert=" << vert
                          << " obli=" << obli << " (sampled "
                          << horiz + vert + obli << ")"
                          << " | 1m cells=" << cells.size() << " top10%="
                          << (out.plane.empty() ? 0
                                                : static_cast<int>(100 * top / out.plane.size()))
                          << "%" << std::endl;
            }
        }

        return !out.edge.empty() || !out.plane.empty();
    }

    // ================================================================
    // Livox : non-repetitive, k-NN curvature
    // ================================================================
    bool lidar_feature_livox::extract(const CloudPtr& in, double t_beg,
                                      lidar_feature_set& out,
                                      const std::vector<double>* t_rel_in,
                                      const std::vector<int>*,
                                      const CloudPtr*)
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
            tRel.push_back(kIgnorePointTime ? 0.0
                                           : std::min(std::max(dt, 0.0), cfg_.scan_period));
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

        // keep the strongest edges, capped (max_edge/max_plane <= 0 = no cap)
        std::sort(edgeIdx.begin(), edgeIdx.end(),
            [&](int a, int b) { return curvature[a] > curvature[b]; });
        if (cfg_.max_edge > 0 && static_cast<int>(edgeIdx.size()) > cfg_.max_edge)
            edgeIdx.resize(cfg_.max_edge);

        std::sort(planeIdx.begin(), planeIdx.end(),
            [&](int a, int b) { return curvature[a] < curvature[b]; });
        if (cfg_.max_plane > 0 && static_cast<int>(planeIdx.size()) > cfg_.max_plane)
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

        // ---- plane patch validation: reject "plane" points whose own k-NN
        // neighbourhood does not span one consistent plane.
        {
            const int plane_in = static_cast<int>(out.plane.size());
            const int dropped = validatePlanePatches(out.plane, out.cloud);
            static int patch_dbg = 0;
            if (plane_in > 0 && (patch_dbg++ % 20 == 0))
                std::cout << "[DBG-A] plane patch check: in=" << plane_in
                          << " kept=" << out.plane.size()
                          << " dropped=" << dropped << "\n";
        }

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
