#include "hwa_fgo_lidarprocesser.h"
#include "hwa_set_lidar.h"
#include "hwa_base_globaltrans.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <unordered_map>

using namespace std;

namespace hwa_fgo
{
    namespace
    {
        const int    kPatchKnn = 10;
        const int    kLineKnn = 5;
        const int    kPatchMinSupport = 6;
        const int    kLineMinSupport = 5;
        const double kPlanarRatio = 0.10;  ///< l0 / l1 below this -> planar
        const double kLineRatio = 3.0;     ///< l2 / l1 above this -> line-like
        const double kPatchMergeNormalDot = 0.985; ///< ~10 deg
        const double kPatchMergeOffset = 0.15;
        const double kPatchMergeRadius = 1.0;
        const double kLineMergeDirectionDot = 0.97; ///< ~14 deg
        const double kLineMergeDistance = 0.20;
        const double kLineMergeGap = 0.50;
        const double kPlaneAssociationMaxScore = 0.35;
        const double kLineAssociationMaxScore = 1.0;
        const size_t kAssocMaxPlaneObsPerNode = 40;
        const size_t kAssocMaxLineObsPerNode = 100;
        const double kAssocSubmapRadius = 50.0;
        const double kAssocSubmapRecent = 10.0;
        // Recent active keyframes are already expressed by the current window
        // poses and provide the local geometry needed by a new sweep.
        const double kEdgeSigmaRatio = 2.0;
        const double kHuberSigma = 3.0;      ///< Huber switch of the lidar residuals, in units of sigma
        const double kPlanePatchValidDist = 0.2;
        const double kPlanePatchMinExtent = 0.30;
        const double kLineMaxThickness = 0.20;
        const double kLineMinLength = 0.40;
        const size_t kMaxPlaneObs = 400;
        const size_t kMaxLineObs = 800;
        const int    kMaxRawSweepsPerKeyframe = 8;
        const double kRedeskewRotDeg = 0.02;
        const double kRedeskewPosM = 0.002;
        const size_t kPlacedVoxelMax = 500000;
        const size_t kPendingSweepMaxCount = 64;
        const double kPendingSweepMaxAge = 1.0;
        const double kSweepMatchTimeEps = 1e-4;
        const size_t kPlaneSeedMax = 6000;
        const size_t kLineSeedMax = 2500;
        const size_t kPlaneFeatureMax = 300;
        const size_t kLineFeatureMax = 200;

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

        struct PlaneCandidate
        {
            LidarPlaneFeature feature;
            std::vector<int> support;
        };

        struct LineCandidate
        {
            LidarLineFeature feature;
            std::vector<int> support;
        };

        inline CloudPtr pointsToCloud(const std::vector<Triple>& points)
        {
            CloudPtr cloud(new CloudType());
            cloud->reserve(points.size());
            for (const Triple& p : points)
            {
                PointType q;
                toXYZ(p, q);
                cloud->push_back(q);
            }
            return cloud;
        }

        inline void canonicalDirection(Eigen::Vector3d& direction)
        {
            direction.normalize();
            Eigen::Index dominant = 0;
            direction.cwiseAbs().maxCoeff(&dominant);
            if (direction(dominant) < 0.0)
                direction = -direction;
        }

        bool fitPlaneCandidate(const std::vector<Triple>& points,
                               const std::vector<int>& indices,
                               const std::vector<int>& source_nodes,
                               double position_sigma,
                               double angle_sigma,
                               LidarPlaneFeature& feature)
        {
            if (indices.size() < static_cast<size_t>(kPatchMinSupport))
                return false;

            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (int index : indices)
                mean += points[static_cast<size_t>(index)];
            mean /= static_cast<double>(indices.size());

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            for (int index : indices)
            {
                const Eigen::Vector3d d =
                    points[static_cast<size_t>(index)] - mean;
                covariance.noalias() += d * d.transpose();
            }
            covariance /= static_cast<double>(indices.size());

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
            if (solver.info() != Eigen::Success)
                return false;
            const Eigen::Vector3d& eigenvalues = solver.eigenvalues();
            if (eigenvalues(1) <= 1e-8)
                return false;
            if (eigenvalues(0) > kPlanarRatio * eigenvalues(1))
                return false;

            const Eigen::Vector3d normal = solver.eigenvectors().col(0);
            for (int index : indices)
            {
                const Eigen::Vector3d d =
                    points[static_cast<size_t>(index)] - mean;
                if (std::fabs(d.dot(normal)) > kPlanePatchValidDist)
                    return false;
            }

            Eigen::Vector3d tangent_a, tangent_b;
            if (!lidar_feature_factor::makeBasis(normal, tangent_a, tangent_b))
                return false;

            double min_a = std::numeric_limits<double>::max();
            double max_a = -std::numeric_limits<double>::max();
            double min_b = std::numeric_limits<double>::max();
            double max_b = -std::numeric_limits<double>::max();
            for (int index : indices)
            {
                const Eigen::Vector3d d =
                    points[static_cast<size_t>(index)] - mean;
                const double a = d.dot(tangent_a);
                const double b = d.dot(tangent_b);
                min_a = std::min(min_a, a);
                max_a = std::max(max_a, a);
                min_b = std::min(min_b, b);
                max_b = std::max(max_b, b);
            }
            const double extent =
                std::max(max_a - min_a, max_b - min_b);
            if (extent < kPlanePatchMinExtent)
                return false;

            Eigen::Vector3d oriented_normal = normal;
            canonicalDirection(oriented_normal);

            const double flatness =
                std::sqrt(std::max(0.0, eigenvalues(0) /
                    std::max(eigenvalues(1), 1e-12)));
            const double fitted_angle_sigma = std::max(angle_sigma,
                flatness / std::sqrt(static_cast<double>(indices.size())));

            feature.centroid = mean;
            feature.normal = oriented_normal;
            feature.covariance = covariance;
            feature.support_count = static_cast<int>(indices.size());
            feature.extent = extent;
            feature.fit_rms =
                std::sqrt(std::max(0.0, eigenvalues(0)));
            feature.support_points.clear();
            feature.support_points.reserve(indices.size());
            for (int index : indices)
                feature.support_points.push_back(
                    points[static_cast<size_t>(index)]);
            std::unordered_map<int, std::vector<Eigen::Vector3d>>
                source_points;
            for (int index : indices)
            {
                if (index < 0 ||
                    static_cast<size_t>(index) >= source_nodes.size())
                    continue;
                const int source = source_nodes[static_cast<size_t>(index)];
                if (source >= 0)
                    source_points[source].push_back(
                        points[static_cast<size_t>(index)]);
            }
            feature.source_support.clear();
            feature.source_support.reserve(source_points.size());
            for (auto& item : source_points)
                feature.source_support.push_back(
                    {item.first, std::move(item.second)});
            feature.source_keyframe_ids.clear();
            for (int index : indices)
            {
                if (index >= 0 &&
                    static_cast<size_t>(index) < source_nodes.size())
                    feature.source_keyframe_ids.push_back(
                        source_nodes[static_cast<size_t>(index)]);
            }
            std::sort(feature.source_keyframe_ids.begin(),
                      feature.source_keyframe_ids.end());
            feature.source_keyframe_ids.erase(
                std::unique(feature.source_keyframe_ids.begin(),
                            feature.source_keyframe_ids.end()),
                feature.source_keyframe_ids.end());
            feature.sqrt_information.setZero();
            feature.sqrt_information.diagonal() <<
                1.0 / position_sigma,
                1.0 / fitted_angle_sigma,
                1.0 / fitted_angle_sigma;
            return true;
        }

        bool fitLineCandidate(const std::vector<Triple>& points,
                              const std::vector<int>& indices,
                              const std::vector<int>& source_nodes,
                              double position_sigma,
                              double angle_sigma,
                              LidarLineFeature& feature)
        {
            if (indices.size() < static_cast<size_t>(kLineMinSupport))
                return false;

            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (int index : indices)
                mean += points[static_cast<size_t>(index)];
            mean /= static_cast<double>(indices.size());

            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            for (int index : indices)
            {
                const Eigen::Vector3d d =
                    points[static_cast<size_t>(index)] - mean;
                covariance.noalias() += d * d.transpose();
            }
            covariance /= static_cast<double>(indices.size());

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
            if (solver.info() != Eigen::Success)
                return false;
            const Eigen::Vector3d& eigenvalues = solver.eigenvalues();
            if (eigenvalues(2) <= 1e-8)
                return false;
            if (eigenvalues(2) <= kLineRatio * eigenvalues(1))
                return false;
            if (std::sqrt(std::max(0.0, eigenvalues(1) + eigenvalues(0))) >
                kLineMaxThickness)
                return false;

            Eigen::Vector3d direction = solver.eigenvectors().col(2);
            canonicalDirection(direction);

            double min_t = std::numeric_limits<double>::max();
            double max_t = -std::numeric_limits<double>::max();
            for (int index : indices)
            {
                const double t =
                    (points[static_cast<size_t>(index)] - mean).dot(direction);
                min_t = std::min(min_t, t);
                max_t = std::max(max_t, t);
            }
            const double length = max_t - min_t;
            if (length < kLineMinLength)
                return false;

            const double lateral =
                std::sqrt(std::max(0.0, eigenvalues(1) /
                    std::max(eigenvalues(2), 1e-12)));
            const double fitted_angle_sigma = std::max(angle_sigma,
                lateral / std::sqrt(static_cast<double>(indices.size())));

            feature.centroid = mean;
            feature.direction = direction;
            feature.covariance = covariance;
            feature.support_count = static_cast<int>(indices.size());
            feature.length = length;
            feature.fit_rms = std::sqrt(
                std::max(0.0, eigenvalues(1) + eigenvalues(0)));
            feature.support_points.clear();
            feature.support_points.reserve(indices.size());
            for (int index : indices)
                feature.support_points.push_back(
                    points[static_cast<size_t>(index)]);
            std::unordered_map<int, std::vector<Eigen::Vector3d>>
                source_points;
            for (int index : indices)
            {
                if (index < 0 ||
                    static_cast<size_t>(index) >= source_nodes.size())
                    continue;
                const int source = source_nodes[static_cast<size_t>(index)];
                if (source >= 0)
                    source_points[source].push_back(
                        points[static_cast<size_t>(index)]);
            }
            feature.source_support.clear();
            feature.source_support.reserve(source_points.size());
            for (auto& item : source_points)
                feature.source_support.push_back(
                    {item.first, std::move(item.second)});
            feature.source_keyframe_ids.clear();
            for (int index : indices)
            {
                if (index >= 0 &&
                    static_cast<size_t>(index) < source_nodes.size())
                    feature.source_keyframe_ids.push_back(
                        source_nodes[static_cast<size_t>(index)]);
            }
            std::sort(feature.source_keyframe_ids.begin(),
                      feature.source_keyframe_ids.end());
            feature.source_keyframe_ids.erase(
                std::unique(feature.source_keyframe_ids.begin(),
                            feature.source_keyframe_ids.end()),
                feature.source_keyframe_ids.end());
            feature.sqrt_information.setZero();
            feature.sqrt_information.block<3, 3>(0, 0) =
                Eigen::Matrix3d::Identity() / position_sigma;
            feature.sqrt_information.block<3, 3>(3, 3) =
                Eigen::Matrix3d::Identity() / fitted_angle_sigma;
            return true;
        }

        bool mergePlaneCandidates(const std::vector<Triple>& points,
                                  const std::vector<int>& source_nodes,
                                  double position_sigma,
                                  double angle_sigma,
                                  std::vector<PlaneCandidate>& candidates,
                                  bool support_overlap,
                                  double support_radius)
        {
            if (candidates.size() < 2)
                return false;

            std::vector<Triple> centers;
            centers.reserve(candidates.size());
            for (const PlaneCandidate& candidate : candidates)
                centers.push_back(candidate.feature.centroid);
            CloudPtr center_cloud = pointsToCloud(centers);
            pcl::KdTreeFLANN<PointType> tree;
            tree.setInputCloud(center_cloud);

            std::vector<int> parent(candidates.size());
            for (size_t i = 0; i < parent.size(); ++i)
                parent[i] = static_cast<int>(i);
            std::function<int(int)> find_root = [&](int index)
            {
                if (parent[index] != index)
                    parent[index] = find_root(parent[index]);
                return parent[index];
            };
            auto unite = [&](int a, int b)
            {
                const int ra = find_root(a);
                const int rb = find_root(b);
                if (ra != rb)
                    parent[rb] = ra;
            };

            const int count = static_cast<int>(candidates.size());
            const int k = std::min(8, count);
            std::vector<int> indices(k);
            std::vector<float> distances(k);
            for (int i = 0; i < count; ++i)
            {
                const int found = tree.nearestKSearch(
                    center_cloud->points[static_cast<size_t>(i)], k,
                    indices, distances);
                for (int j = 1; j < found; ++j)
                {
                    const int other = indices[static_cast<size_t>(j)];
                    const LidarPlaneFeature& a = candidates[i].feature;
                    const LidarPlaneFeature& b =
                        candidates[static_cast<size_t>(other)].feature;
                    if (std::fabs(a.normal.dot(b.normal)) <
                        kPatchMergeNormalDot)
                        continue;
                    if (std::fabs(a.normal.dot(
                            b.centroid - a.centroid)) >
                        kPatchMergeOffset)
                        continue;
                    const double radius =
                        kPatchMergeRadius +
                        0.20 * (a.extent + b.extent);
                    bool connected =
                        (a.centroid - b.centroid).squaredNorm() <=
                        radius * radius;
                    if (!connected && support_overlap)
                    {
                        for (const Eigen::Vector3d& pa : a.support_points)
                        {
                            for (const Eigen::Vector3d& pb :
                                 b.support_points)
                            {
                                if ((pa - pb).squaredNorm() <=
                                    support_radius * support_radius)
                                {
                                    connected = true;
                                    break;
                                }
                            }
                            if (connected)
                                break;
                        }
                    }
                    if (!connected)
                        continue;
                    unite(i, other);
                }
            }

            std::unordered_map<int, std::vector<int>> clusters;
            for (int i = 0; i < count; ++i)
                clusters[find_root(i)].push_back(i);

            std::vector<PlaneCandidate> merged;
            merged.reserve(clusters.size());
            for (const auto& entry : clusters)
            {
                std::vector<int> support;
                for (int candidate : entry.second)
                {
                    support.insert(support.end(),
                                   candidates[static_cast<size_t>(candidate)]
                                       .support.begin(),
                                   candidates[static_cast<size_t>(candidate)]
                                       .support.end());
                }
                std::sort(support.begin(), support.end());
                support.erase(std::unique(support.begin(), support.end()),
                              support.end());

                PlaneCandidate candidate;
                if (fitPlaneCandidate(points, support, source_nodes,
                                      position_sigma,
                                      angle_sigma, candidate.feature))
                {
                    candidate.support.swap(support);
                    merged.push_back(std::move(candidate));
                }
            }
            candidates.swap(merged);
            return true;
        }

        double lineOverlap(const LidarLineFeature& a,
                           const LidarLineFeature& b)
        {
            const Eigen::Vector3d direction = b.direction;
            const double a_lo =
                (a.centroid - 0.5 * a.length * a.direction -
                 b.centroid).dot(direction);
            const double a_hi =
                (a.centroid + 0.5 * a.length * a.direction -
                 b.centroid).dot(direction);
            const double overlap =
                std::min(std::max(a_lo, a_hi), 0.5 * b.length) -
                std::max(std::min(a_lo, a_hi), -0.5 * b.length);
            return std::max(0.0, overlap);
        }

        bool mergeLineCandidates(const std::vector<Triple>& points,
                                 const std::vector<int>& source_nodes,
                                 double position_sigma,
                                 double angle_sigma,
                                 std::vector<LineCandidate>& candidates)
        {
            if (candidates.size() < 2)
                return false;

            std::vector<Triple> centers;
            centers.reserve(candidates.size());
            for (const LineCandidate& candidate : candidates)
                centers.push_back(candidate.feature.centroid);
            CloudPtr center_cloud = pointsToCloud(centers);
            pcl::KdTreeFLANN<PointType> tree;
            tree.setInputCloud(center_cloud);

            std::vector<int> parent(candidates.size());
            for (size_t i = 0; i < parent.size(); ++i)
                parent[i] = static_cast<int>(i);
            std::function<int(int)> find_root = [&](int index)
            {
                if (parent[index] != index)
                    parent[index] = find_root(parent[index]);
                return parent[index];
            };
            auto unite = [&](int a, int b)
            {
                const int ra = find_root(a);
                const int rb = find_root(b);
                if (ra != rb)
                    parent[rb] = ra;
            };

            const int count = static_cast<int>(candidates.size());
            const int k = std::min(8, count);
            std::vector<int> indices(k);
            std::vector<float> distances(k);
            for (int i = 0; i < count; ++i)
            {
                const int found = tree.nearestKSearch(
                    center_cloud->points[static_cast<size_t>(i)], k,
                    indices, distances);
                for (int j = 1; j < found; ++j)
                {
                    const int other = indices[static_cast<size_t>(j)];
                    const LidarLineFeature& a = candidates[i].feature;
                    const LidarLineFeature& b =
                        candidates[static_cast<size_t>(other)].feature;
                    if (std::fabs(a.direction.dot(b.direction)) <
                        kLineMergeDirectionDot)
                        continue;

                    const Eigen::Vector3d delta = b.centroid - a.centroid;
                    const double along = delta.dot(a.direction);
                    const Eigen::Vector3d perpendicular =
                        delta - along * a.direction;
                    if (perpendicular.norm() > kLineMergeDistance)
                        continue;
                    if (std::fabs(along) >
                        (0.5 * (a.length + b.length) + kLineMergeGap))
                        continue;
                    unite(i, other);
                }
            }

            std::unordered_map<int, std::vector<int>> clusters;
            for (int i = 0; i < count; ++i)
                clusters[find_root(i)].push_back(i);

            std::vector<LineCandidate> merged;
            merged.reserve(clusters.size());
            for (const auto& entry : clusters)
            {
                std::vector<int> support;
                for (int candidate : entry.second)
                {
                    support.insert(support.end(),
                                   candidates[static_cast<size_t>(candidate)]
                                       .support.begin(),
                                   candidates[static_cast<size_t>(candidate)]
                                       .support.end());
                }
                std::sort(support.begin(), support.end());
                support.erase(std::unique(support.begin(), support.end()),
                              support.end());

                LineCandidate candidate;
                if (fitLineCandidate(points, support, source_nodes,
                                     position_sigma,
                                     angle_sigma, candidate.feature))
                {
                    candidate.support.swap(support);
                    merged.push_back(std::move(candidate));
                }
            }
            candidates.swap(merged);
            return true;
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
        _solver_time_limit = lset->lidar_solver_time_limit();
        _map_search_radius = lset->map_search_radius();
        _map_trans_thresh = lset->keyframe_trans_thresh();
        _map_rot_thresh_rad = lset->keyframe_rot_thresh();
        _dt_lidar_imu = lset->dt_lidar_imu();

        _diag_level = lset->lidar_debug_level();
        _debug_info = (_diag_level > 0);
        hwa_fgo::lidar_debug_enabled() = _debug_info;

        _R_bl = R_lidar_imu;
        _t_bl = t_lidar_imu;

        // A structure cannot localise its centre more precisely than the
        // feature voxel that formed it.  Keep the configured noise as a lower
        // bound and never let a large patch count inflate the information.
        const double map_sigma_floor = 0.5 * std::max(_feat_cfg.voxel_leaf, 1e-3);
        _plane_position_sigma =
            std::max(_fgo_info->_laser_cloud_error, map_sigma_floor);
        _line_position_sigma = kEdgeSigmaRatio * _plane_position_sigma;
        _plane_angle_sigma = 0.03;
        _line_angle_sigma = 0.04;

        _initExtrinsicBlock();
        _loadExtrinsicPriorConfiguration(lset);
        _initGlobalMap(lset);

        std::cout << "[LIDAR] fgo lidar processor: type=" << lidartype2str(_scan_type)
                  << " scans=" << _feat_cfg.n_scans
                  << " sweep=" << std::fixed << std::setprecision(3) << _feat_cfg.scan_period << " s"
                  << " factor=" << (_use_lidar_factor ? "on" : "off")
                  << " estimate_ext=" << (_estimate_extrinsic ? "on" : "off")
                  << " pp=" << (use_pp ? "on" : "off")
                  << " scan=" << (use_scan ? "on" : "off")
                  << " attach=sliding_window_nodes"
                  << " submap=active+frozen"
                  << " source_link=plane:on/line:on"
                  << " source_select=nearest-time"
                  << " range_image=" << _feat_cfg.n_scans << "x"
                  << _feat_cfg.range_image_cols
                  << " patch_sigma=" << std::setprecision(3)
                  << _plane_position_sigma << " m"
                  << " line_sigma=" << _line_position_sigma << " m"
                  << " solver_time=" << _solver_time_limit << " s"
                  << " debug=" << _diag_level
                  << std::endl;
        if (!use_pp && !use_scan)
            std::cout << "[LIDAR][WARN] <use_pp> and <use_scan> are both false; "
                         "no plane/edge lidar residual will be built" << std::endl;
        else if (use_pp)
            std::cout << "[LIDAR] plane estimation uses merged plane patches "
                         "with one structure factor per Submap patch"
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
        _feat_cfg.range_image_cols = lset->range_image_cols();
        _feat_cfg.intensity_is_time = lset->intensity_is_time();

        _extractor = create_lidar_feature_extractor(_scan_type, _feat_cfg);

        _use_lidar_factor = lset->use_lidar_factor();
        _estimate_extrinsic = lset->estimate_extrinsic();
        _map_kf_size = lset->map_keyframe_size();
        _solver_time_limit = lset->lidar_solver_time_limit();
        _map_search_radius = lset->map_search_radius();

        _map_trans_thresh = lset->keyframe_trans_thresh();
        _map_rot_thresh_rad = lset->keyframe_rot_thresh();
        _dt_lidar_imu = lset->dt_lidar_imu();

        _diag_level = lset->lidar_debug_level();
        _debug_info = (_diag_level > 0);
        hwa_fgo::lidar_debug_enabled() = _debug_info;

        _R_bl = R_lidar_imu;
        _t_bl = t_lidar_imu;

        const double map_sigma_floor = 0.5 * std::max(_feat_cfg.voxel_leaf, 1e-3);
        _plane_position_sigma =
            std::max(_fgo_info->_laser_cloud_error, map_sigma_floor);
        _line_position_sigma = kEdgeSigmaRatio * _plane_position_sigma;
        _plane_angle_sigma = 0.03;
        _line_angle_sigma = 0.04;

        _initExtrinsicBlock();
        _loadExtrinsicPriorConfiguration(lset);
        _initGlobalMap(lset);
    }

    lidarprocesser::~lidarprocesser()
    {
        if (_estimate_extrinsic)
        {
            const Eigen::Quaterniond q(
                _para_ex[6], _para_ex[3], _para_ex[4], _para_ex[5]);
            Eigen::Quaterniond error =
                _init_q_bl.conjugate() * q.normalized();
            error.normalize();
            std::cout << "[LIDAR][EXT] final online estimate"
                      << " t=(" << _para_ex[0] << ", "
                      << _para_ex[1] << ", " << _para_ex[2] << ")"
                      << " delta_t="
                      << Eigen::Vector3d(
                             _para_ex[0] - _init_t_bl.x(),
                             _para_ex[1] - _init_t_bl.y(),
                             _para_ex[2] - _init_t_bl.z()).norm()
                      << " m delta_rot="
                      << Eigen::AngleAxisd(error).angle() *
                             57.29577951308232
                      << " deg" << std::endl;
        }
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

    void lidarprocesser::_loadExtrinsicPriorConfiguration(
        set_lidar* lset)
    {
        const Triple rotation_cov =
            lset->initial_lidar_extrinsic_rotation_cov();
        const Triple translation_cov =
            lset->initial_lidar_extrinsic_translation_cov();
        constexpr double kDegToRad =
            0.017453292519943295769;
        for (int i = 0; i < 3; ++i)
        {
            // Rotation covariance is specified in deg^2.
            _extrinsic_rotation_sigma(i) =
                std::max(1e-9, std::sqrt(
                    std::max(0.0, rotation_cov(i)))) *
                kDegToRad;
            // Translation covariance is specified in m^2.
            _extrinsic_translation_sigma(i) =
                std::max(1e-9, std::sqrt(
                    std::max(0.0, translation_cov(i))));
        }
        if (_estimate_extrinsic)
            std::cout << "[LIDAR][EXT] online LiDAR-IMU extrinsic enabled"
                      << " sigma_rot_deg=("
                      << (_extrinsic_rotation_sigma / kDegToRad).transpose()
                      << ") sigma_t_m=("
                      << _extrinsic_translation_sigma.transpose() << ")"
                      << std::endl;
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
        if (pg_kfs.empty())
            return 0;

        size_t changed = 0;
        if (_build_global_map && _global_map.keyframeCount() > 0)
            changed += _global_map.updateCorrections(pg_kfs);

        if (changed > 0)
        {
            std::cout << "[MAP] pose-graph correction applied to " << changed
                      << " map records, factor_map_version=" << _map_version
                      << std::endl;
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

    bool lidarprocesser::_poseOfSubmapKeyframe(
        const MapKeyFrame& kf, SO3& R_s_b, Triple& t_s_b) const
    {
        SO3 R_e_b;
        Triple t_e_b;
        if (kf.node >= 0 && kf.node < _fgo_info->rover_count)
        {
            R_e_b = _fgo_info->_Rs[kf.node];
            t_e_b = _fgo_info->_Ps[kf.node];
        }
        else
        {
            R_e_b = kf.R_e_b;
            t_e_b = kf.t_e_b;
        }

        const SO3 R_raw = R_e_b;
        const Triple t_raw = t_e_b;
        Eigen::Matrix3d dR;
        Triple dt;
        const bool has_correction =
            _pose_correction && _pose_correction(kf.time, dR, dt);
        // The estimator factors connect raw FGO node poses.  Applying a PG
        // correction only to the reference side would place the same factor in
        // two different coordinate conventions.  PG corrections remain in the
        // global-map/visualisation path.

        if (_fgo_info->_local_window)
        {
            R_s_b = _fgo_info->_rotToLocal(R_e_b);
            t_s_b = _fgo_info->_toLocal(t_e_b);
        }
        else
        {
            R_s_b = R_e_b;
            t_s_b = t_e_b;
        }

        if (_diag_level >= 2)
        {
            const Eigen::Matrix3d D = R_raw.transpose() * R_e_b;
            const double cth = std::min(1.0,
                std::max(-1.0, (D.trace() - 1.0) * 0.5));
            std::cout << "[LIDAR][DIAG][submap_pose] build=" << _submap_build_seq
                      << " map_version=" << _map_version
                      << " node=" << kf.node
                      << " time=" << std::fixed << std::setprecision(6)
                      << kf.time
                      << " live=" << (_isLiveMapKeyframe(kf) ? 1 : 0)
                      << " pg_correction=" << (has_correction ? 1 : 0)
                      << " estimator_pg_applied=0"
                      << " correction_rot=" << std::setprecision(6)
                      << std::acos(cth) * 57.29577951308232
                      << " deg correction_t=" << (t_e_b - t_raw).norm()
                      << " m raw_ecef_norm=" << t_raw.norm()
                      << " used_ecef_norm=" << t_e_b.norm()
                      << " solver_pos=" << t_s_b.transpose()
                      << std::endl;
        }
        return true;
    }

    void lidarprocesser::_buildLocalMap(const Triple& p_cur, double t_cur)
    {
        const auto t_submap = std::chrono::steady_clock::now();
        ++_submap_build_seq;
        ++_map_version;
        _submap_planes.clear();
        _submap_lines.clear();

        std::vector<Triple> plane_seeds;
        std::vector<Triple> line_seeds;
        std::vector<int> plane_sources;
        std::vector<int> line_sources;
        plane_seeds.reserve(kPlaneSeedMax);
        line_seeds.reserve(kLineSeedMax);

        size_t used = 0;
        size_t selected_frozen = 0;
        size_t selected_live = 0;
        for (size_t ki = _map_kfs.size(); ki-- > 0;)
        {
            const MapKeyFrame& kf = _map_kfs[ki];
            SO3 R;
            Triple t;
            _poseOfSubmapKeyframe(kf, R, t);
            const bool recent = (t_cur - kf.time) <= kAssocSubmapRecent;
            const bool nearby = (t - p_cur).norm() <= kAssocSubmapRadius;
            if (!recent && !nearby)
                continue;
            ++used;
            if (_isLiveMapKeyframe(kf))
                ++selected_live;
            else
                ++selected_frozen;

            if (use_pp)
            {
                for (const Triple& p_b : kf.surf)
                {
                    if (plane_seeds.size() >= kPlaneSeedMax)
                        break;
                    plane_seeds.push_back(R * p_b + t);
                    plane_sources.push_back(kf.node);
                }
            }
            if (use_scan)
            {
                for (const Triple& p_b : kf.edge)
                {
                    if (line_seeds.size() >= kLineSeedMax)
                        break;
                    line_seeds.push_back(R * p_b + t);
                    line_sources.push_back(kf.node);
                }
            }
            if ((!use_pp || plane_seeds.size() >= kPlaneSeedMax) &&
                (!use_scan || line_seeds.size() >= kLineSeedMax))
                break;
        }

        if (use_pp)
            _submap_planes = _extractPlaneFeatures(
                plane_seeds, plane_sources, _map_version);
        if (use_scan)
            _submap_lines = _extractLineFeatures(
                line_seeds, line_sources, _map_version);

        if (_diag_level >= 1)
            std::cout << "[LIDAR][DIAG][submap] build="
                      << _submap_build_seq << " map_version=" << _map_version
                      << " t=" << std::fixed << std::setprecision(3) << t_cur
                      << " mode=active+frozen"
                      << " total_kfs=" << _map_kfs.size()
                      << " selected_kfs=" << used
                      << " selected_frozen=" << selected_frozen
                      << " selected_live=" << selected_live
                      << " plane_seed=" << plane_seeds.size()
                      << " line_seed=" << line_seeds.size()
                      << " plane_patch=" << _submap_planes.size()
                      << " line_segment=" << _submap_lines.size()
                      << std::endl;
        if (_diag_level >= 3)
        {
            for (const LidarPlaneFeature& feature : _submap_planes)
                _logFeatureGeometry("submap_plane", feature, t_cur);
            for (const LidarLineFeature& feature : _submap_lines)
                _logFeatureGeometry("submap_line", feature, t_cur);
        }

        _plane_obs.clear();
        _line_obs.clear();
        _t_submap += msSince(t_submap);
    }
    void lidarprocesser::_logFeatureGeometry(
        const char* kind, const LidarPlaneFeature& feature,
        double node_time) const
    {
        std::cout << "[LIDAR][DIAG][feature] kind=" << kind
                  << " map_version=" << feature.map_version
                  << " build=" << _submap_build_seq
                  << " node_time=" << std::fixed << std::setprecision(6)
                  << node_time
                  << " id=" << feature.id
                  << " n=" << feature.support_count
                  << " extent=" << std::setprecision(4) << feature.extent
                  << " fit_rms=" << feature.fit_rms
                  << " center=(" << feature.centroid.transpose() << ')'
                  << " normal=(" << feature.normal.transpose() << ')'
                  << " cov_diag=(" << feature.covariance.diagonal().transpose()
                  << ')'
                  << " range=" << feature.centroid.norm()
                  << " source_nodes=";
        for (int source : feature.source_keyframe_ids)
            std::cout << source << ';';
        std::cout << std::endl;
    }

    void lidarprocesser::_logFeatureGeometry(
        const char* kind, const LidarLineFeature& feature,
        double node_time) const
    {
        std::cout << "[LIDAR][DIAG][feature] kind=" << kind
                  << " map_version=" << feature.map_version
                  << " build=" << _submap_build_seq
                  << " node_time=" << std::fixed << std::setprecision(6)
                  << node_time
                  << " id=" << feature.id
                  << " n=" << feature.support_count
                  << " length=" << std::setprecision(4) << feature.length
                  << " fit_rms=" << feature.fit_rms
                  << " center=(" << feature.centroid.transpose() << ')'
                  << " direction=(" << feature.direction.transpose() << ')'
                  << " cov_diag=(" << feature.covariance.diagonal().transpose()
                  << ')'
                  << " range=" << feature.centroid.norm()
                  << " source_nodes=";
        for (int source : feature.source_keyframe_ids)
            std::cout << source << ';';
        std::cout << std::endl;
    }

    std::vector<LidarPlaneFeature> lidarprocesser::_extractPlaneFeatures(
        const std::vector<Triple>& seeds,
        const std::vector<int>& source_nodes, size_t map_version)
    {
        std::vector<Triple> points;
        points.reserve(seeds.size());
        std::unordered_set<uint64_t> occupied;
        occupied.reserve(seeds.size());
        for (const Triple& point : seeds)
        {
            const uint64_t key = _voxelKey(point, 0.10);
            if (!occupied.insert(key).second)
                continue;
            points.push_back(point);
            if (points.size() >= kPlaneSeedMax)
                break;
        }
        if (points.size() < static_cast<size_t>(kPatchMinSupport))
            return {};

        CloudPtr cloud = pointsToCloud(points);
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(cloud);

        const int count = static_cast<int>(points.size());
        const int k = std::min(kPatchKnn, count);
        std::vector<int> indices(k);
        std::vector<float> distances(k);
        std::vector<PlaneCandidate> candidates;
        candidates.reserve(static_cast<size_t>(count));

        for (int i = 0; i < count; ++i)
        {
            const int found = tree.nearestKSearch(
                cloud->points[static_cast<size_t>(i)], k,
                indices, distances);
            if (found < kPatchMinSupport)
                continue;

            PlaneCandidate candidate;
            if (!fitPlaneCandidate(points, indices, source_nodes,
                                   _plane_position_sigma,
                                   _plane_angle_sigma, candidate.feature))
                continue;
            candidate.support.assign(indices.begin(), indices.begin() + found);
            candidates.push_back(std::move(candidate));
        }

        mergePlaneCandidates(points, source_nodes, _plane_position_sigma,
                             _plane_angle_sigma, candidates,
                             false,
                             std::max(_map_search_radius,
                                      static_cast<double>(
                                          _feat_cfg.voxel_leaf)));
        std::stable_sort(candidates.begin(), candidates.end(),
            [](const PlaneCandidate& a, const PlaneCandidate& b)
            {
                return a.feature.support_count > b.feature.support_count;
            });
        if (candidates.size() > kPlaneFeatureMax)
            candidates.resize(kPlaneFeatureMax);

        std::vector<LidarPlaneFeature> features;
        features.reserve(candidates.size());
        int next_id = _next_plane_id;
        for (PlaneCandidate& candidate : candidates)
        {
            candidate.feature.id = next_id++;
            candidate.feature.map_version = map_version;
            features.push_back(std::move(candidate.feature));
        }
        _next_plane_id = next_id;
        return features;
    }

    std::vector<LidarLineFeature> lidarprocesser::_extractLineFeatures(
        const std::vector<Triple>& seeds,
        const std::vector<int>& source_nodes, size_t map_version)
    {
        std::vector<Triple> points;
        points.reserve(seeds.size());
        std::unordered_set<uint64_t> occupied;
        occupied.reserve(seeds.size());
        for (const Triple& point : seeds)
        {
            const uint64_t key = _voxelKey(point, 0.10);
            if (!occupied.insert(key).second)
                continue;
            points.push_back(point);
            if (points.size() >= kLineSeedMax)
                break;
        }
        if (points.size() < static_cast<size_t>(kLineMinSupport))
            return {};

        CloudPtr cloud = pointsToCloud(points);
        pcl::KdTreeFLANN<PointType> tree;
        tree.setInputCloud(cloud);

        const int count = static_cast<int>(points.size());
        const int k = std::min(kLineKnn, count);
        std::vector<int> indices(k);
        std::vector<float> distances(k);
        std::vector<LineCandidate> candidates;
        candidates.reserve(static_cast<size_t>(count));

        for (int i = 0; i < count; ++i)
        {
            const int found = tree.nearestKSearch(
                cloud->points[static_cast<size_t>(i)], k,
                indices, distances);
            if (found < kLineMinSupport)
                continue;

            LineCandidate candidate;
            if (!fitLineCandidate(points, indices, source_nodes,
                                  _line_position_sigma,
                                  _line_angle_sigma, candidate.feature))
                continue;
            candidate.support.assign(indices.begin(), indices.begin() + found);
            candidates.push_back(std::move(candidate));
        }

        mergeLineCandidates(points, source_nodes, _line_position_sigma,
                            _line_angle_sigma, candidates);
        std::stable_sort(candidates.begin(), candidates.end(),
            [](const LineCandidate& a, const LineCandidate& b)
            {
                return a.feature.support_count > b.feature.support_count;
            });
        if (candidates.size() > kLineFeatureMax)
            candidates.resize(kLineFeatureMax);

        std::vector<LidarLineFeature> features;
        features.reserve(candidates.size());
        int next_id = _next_line_id;
        for (LineCandidate& candidate : candidates)
        {
            candidate.feature.id = next_id++;
            candidate.feature.map_version = map_version;
            features.push_back(std::move(candidate.feature));
        }
        _next_line_id = next_id;
        return features;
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
        std::vector<Triple> surf_l, edge_l;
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

    int lidarprocesser::_associate(
        const std::vector<LidarPlaneFeature>& current_planes,
        const std::vector<LidarLineFeature>& current_lines,
        int node, const SO3& R_s_b, const Triple& t_s_b)
    {
        int added = 0;
        SO3 R_query = R_s_b;
        Triple t_query = t_s_b;

        // Plane patch association.  The current patches are grouped by the
        // reference id before a factor is emitted: many current observations of
        // one structure must not restore the old per-point weighting.
        struct PlaneMatch
        {
            int reference = -1;
            double score = std::numeric_limits<double>::max();
            double normal_angle = 0.0;
            double offset = 0.0;
            double tangent = 0.0;
            const char* reject = "no_ref";
        };
        struct PlaneGateStats
        {
            bool normal = false;
            bool offset = false;
            bool footprint = false;
            bool score = false;
            double best_score = std::numeric_limits<double>::max();
            double best_angle_deg = 0.0;
            double best_offset = 0.0;
            double best_tangent = 0.0;
        };
        std::vector<PlaneMatch> plane_matches(current_planes.size());
        std::vector<PlaneGateStats> plane_gate_stats(current_planes.size());
        int plane_matched_features = 0;
        int plane_rej_normal = 0, plane_rej_offset = 0;
        int plane_rej_footprint = 0, plane_rej_score = 0;
        for (size_t i = 0; i < current_planes.size(); ++i)
        {
            if (!use_pp || _submap_planes.empty())
                break;
            ++_assoc_q_surf;
            const LidarPlaneFeature& current = current_planes[i];
            const Eigen::Vector3d centroid_s =
                R_query * (_R_bl * current.centroid + _t_bl) + t_query;
            const Eigen::Vector3d normal_s =
                R_query * _R_bl * current.normal;
            std::vector<Eigen::Vector3d> current_support;
            current_support.reserve(current.support_points.size());
            for (const Eigen::Vector3d& point_l : current.support_points)
            {
                const Eigen::Vector3d point_b =
                    _R_bl * point_l + _t_bl;
                current_support.push_back(R_query * point_b + t_query);
            }
            double best_reject_metric = std::numeric_limits<double>::max();
            auto reject_as = [&](const char* reason, double metric)
            {
                if (metric < best_reject_metric)
                {
                    best_reject_metric = metric;
                    plane_matches[i].reject = reason;
                }
            };
            if (centroid_s.norm() > _assoc_gate_max)
                _assoc_gate_max = centroid_s.norm();

            for (size_t j = 0; j < _submap_planes.size(); ++j)
            {
                const LidarPlaneFeature& reference = _submap_planes[j];
                const double normal_dot =
                    std::fabs(reference.normal.dot(normal_s));
                if (normal_dot < 0.978)
                {
                    ++_assoc_rej_surf_normal;
                    reject_as("normal", 1.0 - normal_dot);
                    continue;
                }
                plane_gate_stats[i].normal = true;
                const Eigen::Vector3d delta =
                    centroid_s - reference.centroid;
                const double plane_offset =
                    std::fabs(reference.normal.dot(delta));
                if (plane_offset > std::max(0.35,
                                            0.50 * _plane_position_sigma))
                {
                    ++_assoc_rej_surf_offset;
                    reject_as("plane_offset", plane_offset);
                    continue;
                }
                plane_gate_stats[i].offset = true;
                const Eigen::Vector3d tangent =
                    delta - reference.normal.dot(delta) * reference.normal;
                const double footprint_radius =
                    0.50 * (current.extent + reference.extent) + 0.35;
                double tangent_metric = tangent.norm();
                if (tangent_metric > footprint_radius)
                {
                    ++_assoc_rej_surf_footprint;
                    reject_as("footprint", tangent_metric);
                    continue;
                }
                plane_gate_stats[i].footprint = true;

                const double angle_error =
                    std::acos(std::min(1.0, normal_dot));
                const double score =
                    tangent_metric + 2.0 * angle_error +
                    0.5 * plane_offset;
                if (score < plane_gate_stats[i].best_score)
                {
                    plane_gate_stats[i].best_score = score;
                    plane_gate_stats[i].best_angle_deg =
                        angle_error * 57.29577951308232;
                    plane_gate_stats[i].best_offset = plane_offset;
                    plane_gate_stats[i].best_tangent = tangent_metric;
                }
                if (score > kPlaneAssociationMaxScore)
                {
                    ++_assoc_rej_surf_footprint;
                    reject_as("score", score);
                    continue;
                }
                plane_gate_stats[i].score = true;
                if (score < plane_matches[i].score)
                {
                    plane_matches[i].reference = static_cast<int>(j);
                    plane_matches[i].score = score;
                    plane_matches[i].normal_angle = angle_error;
                    plane_matches[i].offset = plane_offset;
                    plane_matches[i].tangent = tangent_metric;
                    plane_matches[i].reject = "accepted";
                }
            }
        }

        std::unordered_map<int, std::pair<double, size_t>> plane_reverse;
        for (size_t i = 0; i < plane_matches.size(); ++i)
        {
            const int ref = plane_matches[i].reference;
            if (ref < 0)
                continue;
            auto it = plane_reverse.find(ref);
            if (it == plane_reverse.end() ||
                plane_matches[i].score < it->second.first)
                plane_reverse[ref] =
                    std::make_pair(plane_matches[i].score, i);
        }
        int plane_rej_mutual = 0;
        int plane_gate_normal = 0, plane_gate_offset = 0;
        int plane_gate_footprint = 0, plane_gate_score = 0;
        for (size_t i = 0; i < plane_matches.size(); ++i)
        {
            if (plane_gate_stats[i].normal)
                ++plane_gate_normal;
            if (plane_gate_stats[i].offset)
                ++plane_gate_offset;
            if (plane_gate_stats[i].footprint)
                ++plane_gate_footprint;
            if (plane_gate_stats[i].score)
                ++plane_gate_score;
            const int ref = plane_matches[i].reference;
            if (ref >= 0 &&
                plane_reverse[ref].second != i)
            {
                plane_matches[i].reference = -1;
                plane_matches[i].reject = "non_mutual";
            }
            if (plane_matches[i].reference >= 0)
                ++plane_matched_features;
            else if (std::string(plane_matches[i].reject) == "normal")
                ++plane_rej_normal;
            else if (std::string(plane_matches[i].reject) == "plane_offset")
                ++plane_rej_offset;
            else if (std::string(plane_matches[i].reject) == "footprint")
                ++plane_rej_footprint;
            else if (std::string(plane_matches[i].reject) == "score")
                ++plane_rej_score;
            else if (std::string(plane_matches[i].reject) == "non_mutual")
                ++plane_rej_mutual;
            if (_diag_level >= 2)
            {
                const LidarPlaneFeature& current = current_planes[i];
                std::cout << "[LIDAR][DIAG][assoc] kind=plane node=" << node
                          << " node_time=" << std::fixed << std::setprecision(6)
                          << _fgo_info->_Time[node]
                          << " current=" << current.id
                          << " ref=" << (plane_matches[i].reference >= 0
                               ? _submap_planes[static_cast<size_t>(
                                     plane_matches[i].reference)].id : -1)
                          << " result=" << plane_matches[i].reject
                          << " score=" << std::setprecision(5)
                          << plane_matches[i].score
                          << " normal_deg=" <<
                             plane_matches[i].normal_angle * 57.29577951308232
                          << " offset=" << plane_matches[i].offset
                          << " tangent=" << plane_matches[i].tangent
                          << std::endl;
            }
        }

        std::unordered_map<int, std::vector<size_t>> plane_groups;
        _assoc_matched_surf += plane_matched_features;
        for (size_t i = 0; i < plane_matches.size(); ++i)
        {
            if (plane_matches[i].reference >= 0)
                plane_groups[plane_matches[i].reference].push_back(i);
        }

        std::vector<std::pair<double, LidarPlaneObs>> plane_candidates;
        plane_candidates.reserve(plane_groups.size());
        auto nearestActiveSource = [&](const std::vector<int>& sources,
                                       double node_time)
        {
            int selected = -1;
            double best_dt = std::numeric_limits<double>::max();
            for (int source : sources)
            {
                if (source < 0 || source >= _fgo_info->rover_count ||
                    source == node)
                    continue;
                const double dt =
                    std::fabs(_fgo_info->_Time[source] - node_time);
                if (dt < best_dt)
                {
                    best_dt = dt;
                    selected = source;
                }
            }
            return selected;
        };
        for (const auto& entry : plane_groups)
        {
            const LidarPlaneFeature& reference =
                _submap_planes[static_cast<size_t>(entry.first)];
            double weight_sum = 0.0;
            Eigen::Vector3d centroid_l = Eigen::Vector3d::Zero();
            Eigen::Vector3d normal_l = Eigen::Vector3d::Zero();
            double score = 0.0;
            for (size_t current_index : entry.second)
            {
                const LidarPlaneFeature& current =
                    current_planes[current_index];
                const double weight =
                    static_cast<double>(std::max(1, current.support_count));
                const Eigen::Vector3d normal_s =
                    R_query * _R_bl * current.normal;
                const double sign =
                    normal_s.dot(reference.normal) < 0.0 ? -1.0 : 1.0;
                centroid_l += weight * current.centroid;
                normal_l += sign * weight * current.normal;
                weight_sum += weight;
                score += plane_matches[current_index].score;
            }
            _assoc_folded_surf +=
                static_cast<int>(entry.second.size()) - 1;

            LidarPlaneObs observation;
            observation.node = node;
            observation.node_time = _fgo_info->_Time[node];
            observation.factor_id = _next_factor_id++;
            observation.current_feature_id =
                current_planes[entry.second.front()].id;
            observation.reference_feature_id = reference.id;
            observation.reference_source_nodes =
                reference.source_keyframe_ids;
            observation.reference_source_node =
                nearestActiveSource(
                    reference.source_keyframe_ids,
                    observation.node_time);
            if (observation.reference_source_node >= 0)
            {
                const int source = observation.reference_source_node;
                const SO3 R_source = _fgo_info->_local_window
                    ? SO3(_fgo_info->_rotToLocal(_fgo_info->_Rs[source]))
                    : _fgo_info->_Rs[source];
                const Triple t_source = _fgo_info->_local_window
                    ? _fgo_info->_toLocal(_fgo_info->_Ps[source])
                    : _fgo_info->_Ps[source];
                observation.reference_centroid_source =
                    R_source.transpose() *
                    (reference.centroid - t_source);
                observation.reference_normal_source =
                    R_source.transpose() * reference.normal;
            }
            observation.merged_current_count =
                static_cast<int>(entry.second.size());
            observation.map_version = _map_version;
            observation.raw_R_e_b = _fgo_info->_Rs[node];
            observation.raw_t_e_b = _fgo_info->_Ps[node];
            observation.centroid_l = centroid_l / weight_sum;
            observation.normal_l = normal_l.normalized();
            observation.reference_centroid = reference.centroid;
            observation.reference_normal = reference.normal;
            observation.sqrt_information = reference.sqrt_information;
            observation.relative_sqrt_information.setZero();
            observation.relative_sqrt_information(0, 0) =
                reference.sqrt_information(0, 0);
            observation.relative_sqrt_information.block<3, 3>(1, 1) =
                Eigen::Matrix3d::Identity() *
                reference.sqrt_information(1, 1);
            plane_candidates.emplace_back(
                score / static_cast<double>(entry.second.size()),
                observation);
        }

        if (plane_candidates.size() > kAssocMaxPlaneObsPerNode)
        {
            std::partial_sort(plane_candidates.begin(),
                plane_candidates.begin() +
                    static_cast<std::ptrdiff_t>(kAssocMaxPlaneObsPerNode),
                plane_candidates.end(),
                [](const std::pair<double, LidarPlaneObs>& a,
                   const std::pair<double, LidarPlaneObs>& b)
                { return a.first < b.first; });
            _assoc_cap_dropped += static_cast<int>(
                plane_candidates.size() - kAssocMaxPlaneObsPerNode);
            plane_candidates.resize(kAssocMaxPlaneObsPerNode);
        }

        for (const auto& candidate : plane_candidates)
        {
            _plane_obs.push_back(candidate.second);
            ++_assoc_res_n;
            _assoc_res_abs += candidate.first;
            _assoc_res_max = std::max(_assoc_res_max, candidate.first);
        }
        added += static_cast<int>(plane_candidates.size());
        while (_plane_obs.size() > kMaxPlaneObs)
            _plane_obs.erase(_plane_obs.begin());

        // Line segment association uses direction, perpendicular distance and
        // interval overlap.  Parallel but spatially distinct edges do not pass
        // the last gate.
        struct LineMatch
        {
            int reference = -1;
            double score = std::numeric_limits<double>::max();
            double direction_angle = 0.0;
            double perpendicular = 0.0;
            double overlap_ratio = 0.0;
            const char* reject = "no_ref";
        };
        std::vector<LineMatch> line_matches(current_lines.size());
        int line_matched_features = 0;
        int line_rej_direction = 0, line_rej_distance = 0;
        int line_rej_overlap = 0, line_rej_score = 0;
        for (size_t i = 0; i < current_lines.size(); ++i)
        {
            if (!use_scan || _submap_lines.empty())
                break;
            ++_assoc_q_edge;
            const LidarLineFeature& current = current_lines[i];
            const Eigen::Vector3d centroid_s =
                R_query * (_R_bl * current.centroid + _t_bl) + t_query;
            const Eigen::Vector3d direction_s =
                R_query * _R_bl * current.direction;
            std::vector<Eigen::Vector3d> current_support;
            current_support.reserve(current.support_points.size());
            for (const Eigen::Vector3d& point_l : current.support_points)
            {
                const Eigen::Vector3d point_b =
                    _R_bl * point_l + _t_bl;
                current_support.push_back(R_query * point_b + t_query);
            }
            double best_reject_metric = std::numeric_limits<double>::max();
            auto reject_as = [&](const char* reason, double metric)
            {
                if (metric < best_reject_metric)
                {
                    best_reject_metric = metric;
                    line_matches[i].reject = reason;
                }
            };

            for (size_t j = 0; j < _submap_lines.size(); ++j)
            {
                const LidarLineFeature& reference = _submap_lines[j];
                const double direction_dot =
                    std::fabs(reference.direction.dot(direction_s));
                if (direction_dot < 0.985)
                {
                    ++_assoc_rej_edge_dir;
                    reject_as("direction", 1.0 - direction_dot);
                    continue;
                }
                const Eigen::Vector3d delta =
                    centroid_s - reference.centroid;
                const double along = reference.direction.dot(delta);
                double perpendicular =
                    (delta - along * reference.direction).norm();
                double overlap = 0.0;
                double overlap_denominator =
                    std::min(current.length, reference.length);
                bool support_overlap = false;
                if (perpendicular > std::max(0.30,
                                             0.75 * _line_position_sigma))
                {
                    ++_assoc_rej_edge_dist;
                    reject_as("distance", perpendicular);
                    continue;
                }

                LidarLineFeature oriented_current = current;
                oriented_current.centroid = centroid_s;
                oriented_current.direction =
                    direction_s.dot(reference.direction) < 0.0
                        ? -direction_s : direction_s;
                if (!support_overlap)
                    overlap = lineOverlap(oriented_current, reference);
                const double overlap_ratio =
                    overlap /
                    std::max(overlap_denominator, 1e-6);
                if (overlap_ratio < 0.20)
                {
                    ++_assoc_rej_edge_overlap;
                    reject_as("overlap", 0.20 - overlap_ratio);
                    continue;
                }

                const double angle_error =
                    std::acos(std::min(1.0, direction_dot));
                const double score =
                    perpendicular + std::fabs(along) * (1.0 - overlap_ratio) +
                    2.0 * angle_error;
                if (score > kLineAssociationMaxScore)
                {
                    ++_assoc_rej_edge_overlap;
                    reject_as("score", score);
                    continue;
                }
                if (score < line_matches[i].score)
                {
                    line_matches[i].reference = static_cast<int>(j);
                    line_matches[i].score = score;
                    line_matches[i].direction_angle = angle_error;
                    line_matches[i].perpendicular = perpendicular;
                    line_matches[i].overlap_ratio = overlap_ratio;
                    line_matches[i].reject = "accepted";
                }
            }
        }

        std::unordered_map<int, std::pair<double, size_t>> line_reverse;
        for (size_t i = 0; i < line_matches.size(); ++i)
        {
            const int ref = line_matches[i].reference;
            if (ref < 0)
                continue;
            auto it = line_reverse.find(ref);
            if (it == line_reverse.end() ||
                line_matches[i].score < it->second.first)
                line_reverse[ref] =
                    std::make_pair(line_matches[i].score, i);
        }
        int line_rej_mutual = 0;
        for (size_t i = 0; i < line_matches.size(); ++i)
        {
            const int ref = line_matches[i].reference;
            if (ref >= 0 &&
                line_reverse[ref].second != i)
            {
                line_matches[i].reference = -1;
                line_matches[i].reject = "non_mutual";
            }
            if (line_matches[i].reference >= 0)
                ++line_matched_features;
            else if (std::string(line_matches[i].reject) == "direction")
                ++line_rej_direction;
            else if (std::string(line_matches[i].reject) == "distance")
                ++line_rej_distance;
            else if (std::string(line_matches[i].reject) == "overlap")
                ++line_rej_overlap;
            else if (std::string(line_matches[i].reject) == "score")
                ++line_rej_score;
            else if (std::string(line_matches[i].reject) == "non_mutual")
                ++line_rej_mutual;
            if (_diag_level >= 2)
            {
                const LidarLineFeature& current = current_lines[i];
                std::cout << "[LIDAR][DIAG][assoc] kind=line node=" << node
                          << " node_time=" << std::fixed << std::setprecision(6)
                          << _fgo_info->_Time[node]
                          << " current=" << current.id
                          << " ref=" << (line_matches[i].reference >= 0
                               ? _submap_lines[static_cast<size_t>(
                                     line_matches[i].reference)].id : -1)
                          << " result=" << line_matches[i].reject
                          << " score=" << std::setprecision(5)
                          << line_matches[i].score
                          << " direction_deg=" <<
                             line_matches[i].direction_angle *
                             57.29577951308232
                          << " perpendicular=" <<
                             line_matches[i].perpendicular
                          << " overlap_ratio=" <<
                             line_matches[i].overlap_ratio
                          << std::endl;
            }
        }

        std::unordered_map<int, std::vector<size_t>> line_groups;
        _assoc_matched_edge += line_matched_features;
        for (size_t i = 0; i < line_matches.size(); ++i)
        {
            if (line_matches[i].reference >= 0)
                line_groups[line_matches[i].reference].push_back(i);
        }

        std::vector<std::pair<double, LidarLineObs>> line_candidates;
        line_candidates.reserve(line_groups.size());
        for (const auto& entry : line_groups)
        {
            const LidarLineFeature& reference =
                _submap_lines[static_cast<size_t>(entry.first)];
            double weight_sum = 0.0;
            Eigen::Vector3d centroid_l = Eigen::Vector3d::Zero();
            Eigen::Vector3d direction_l = Eigen::Vector3d::Zero();
            double score = 0.0;
            for (size_t current_index : entry.second)
            {
                const LidarLineFeature& current =
                    current_lines[current_index];
                const double weight =
                    static_cast<double>(std::max(1, current.support_count));
                const Eigen::Vector3d direction_s =
                    R_query * _R_bl * current.direction;
                const double sign =
                    direction_s.dot(reference.direction) < 0.0 ? -1.0 : 1.0;
                centroid_l += weight * current.centroid;
                direction_l += sign * weight * current.direction;
                weight_sum += weight;
                score += line_matches[current_index].score;
            }
            _assoc_folded_edge +=
                static_cast<int>(entry.second.size()) - 1;

            LidarLineObs observation;
            observation.node = node;
            observation.node_time = _fgo_info->_Time[node];
            observation.factor_id = _next_factor_id++;
            observation.current_feature_id =
                current_lines[entry.second.front()].id;
            observation.reference_feature_id = reference.id;
            observation.reference_source_nodes =
                reference.source_keyframe_ids;
            observation.reference_source_node =
                nearestActiveSource(
                    reference.source_keyframe_ids,
                    observation.node_time);
            if (observation.reference_source_node >= 0)
            {
                const int source = observation.reference_source_node;
                const SO3 R_source = _fgo_info->_local_window
                    ? SO3(_fgo_info->_rotToLocal(_fgo_info->_Rs[source]))
                    : _fgo_info->_Rs[source];
                const Triple t_source = _fgo_info->_local_window
                    ? _fgo_info->_toLocal(_fgo_info->_Ps[source])
                    : _fgo_info->_Ps[source];
                observation.reference_centroid_source =
                    R_source.transpose() *
                    (reference.centroid - t_source);
                observation.reference_direction_source =
                    R_source.transpose() * reference.direction;
            }
            observation.merged_current_count =
                static_cast<int>(entry.second.size());
            observation.map_version = _map_version;
            observation.raw_R_e_b = _fgo_info->_Rs[node];
            observation.raw_t_e_b = _fgo_info->_Ps[node];
            const size_t first_current = entry.second.front();
            observation.current_length =
                current_lines[first_current].length;
            observation.reference_length = reference.length;
            observation.association_perpendicular =
                line_matches[first_current].perpendicular;
            observation.overlap_ratio =
                line_matches[first_current].overlap_ratio;
            observation.direction_angle_deg =
                line_matches[first_current].direction_angle *
                57.29577951308232;
            observation.centroid_l = centroid_l / weight_sum;
            observation.direction_l = direction_l.normalized();
            observation.reference_centroid = reference.centroid;
            observation.reference_direction = reference.direction;
            observation.sqrt_information =
                1.0 *
                reference.sqrt_information;
            if (observation.reference_source_node >= 0)
            {
            }
            line_candidates.emplace_back(
                score / static_cast<double>(entry.second.size()),
                observation);
        }

        if (line_candidates.size() > kAssocMaxLineObsPerNode)
        {
            std::partial_sort(line_candidates.begin(),
                line_candidates.begin() +
                    static_cast<std::ptrdiff_t>(kAssocMaxLineObsPerNode),
                line_candidates.end(),
                [](const std::pair<double, LidarLineObs>& a,
                   const std::pair<double, LidarLineObs>& b)
                { return a.first < b.first; });
            _assoc_cap_dropped += static_cast<int>(
                line_candidates.size() - kAssocMaxLineObsPerNode);
            line_candidates.resize(kAssocMaxLineObsPerNode);
        }

        for (const auto& candidate : line_candidates)
        {
            _line_obs.push_back(candidate.second);
            ++_assoc_res_n;
            _assoc_res_abs += candidate.first;
            _assoc_res_max = std::max(_assoc_res_max, candidate.first);
        }
        added += static_cast<int>(line_candidates.size());
        while (_line_obs.size() > kMaxLineObs)
            _line_obs.erase(_line_obs.begin());

        if (_diag_level >= 1)
        {
            std::vector<double> score_fail_score;
            std::vector<double> score_fail_angle;
            std::vector<double> score_fail_offset;
            std::vector<double> score_fail_tangent;
            for (const PlaneGateStats& gate : plane_gate_stats)
            {
                if (!gate.footprint || gate.score)
                    continue;
                score_fail_score.push_back(gate.best_score);
                score_fail_angle.push_back(gate.best_angle_deg);
                score_fail_offset.push_back(gate.best_offset);
                score_fail_tangent.push_back(gate.best_tangent);
            }
            auto median = [](std::vector<double>& values)
            {
                if (values.empty())
                    return -1.0;
                const size_t middle = values.size() / 2;
                std::nth_element(values.begin(),
                                 values.begin() +
                                     static_cast<std::ptrdiff_t>(middle),
                                 values.end());
                return values[middle];
            };
            const double score_fail_median = median(score_fail_score);
            const double score_fail_angle_median = median(score_fail_angle);
            const double score_fail_offset_median = median(score_fail_offset);
            const double score_fail_tangent_median = median(score_fail_tangent);
            std::cout << "[LIDAR][DIAG][assoc_summary] node=" << node
                      << " node_time=" << std::fixed << std::setprecision(6)
                      << _fgo_info->_Time[node]
                      << " plane_current=" << current_planes.size()
                      << " plane_matched=" << plane_matched_features
                      << " plane_rej(normal=" << plane_rej_normal
                      << ",offset=" << plane_rej_offset
                      << ",footprint=" << plane_rej_footprint
                      << ",score=" << plane_rej_score
                      << ",non_mutual=" << plane_rej_mutual << ")"
                      << " plane_gate(normal=" << plane_gate_normal
                      << ",offset=" << plane_gate_offset
                      << ",footprint=" << plane_gate_footprint
                      << ",score=" << plane_gate_score << ")"
                      << " plane_score_fail(n=" << score_fail_score.size()
                      << ",score_median=" << score_fail_median
                      << ",angle_deg_median=" << score_fail_angle_median
                      << ",offset_median=" << score_fail_offset_median
                      << ",tangent_median=" << score_fail_tangent_median
                      << ")"
                      << " plane_factor_new=" << plane_candidates.size()
                      << " plane_folded=" << _assoc_folded_surf
                      << " line_current=" << current_lines.size()
                      << " line_matched=" << line_matched_features
                      << " line_rej(direction=" << line_rej_direction
                      << ",distance=" << line_rej_distance
                      << ",overlap=" << line_rej_overlap
                      << ",score=" << line_rej_score
                      << ",non_mutual=" << line_rej_mutual << ")"
                      << " line_factor_new=" << line_candidates.size()
                      << " line_folded=" << _assoc_folded_edge
                      << std::endl;
        }

        return added;
    }

    int lidarprocesser::beginOptimizationDiagnostics()
    {
        ++_diag_solve_id;
        if (!_debug_info || _fgo_info->rover_count <= 0)
            return _diag_solve_id;

        _diag_pre_nodes.clear();
        _diag_pre_nodes.reserve(
            static_cast<size_t>(_fgo_info->rover_count));
        for (int i = 0; i < _fgo_info->rover_count; ++i)
        {
            DiagNodeSnapshot snapshot;
            snapshot.p = Triple(_fgo_info->_para_pose[i][0],
                                _fgo_info->_para_pose[i][1],
                                _fgo_info->_para_pose[i][2]);
            snapshot.R = SO3(Eigen::Quaterniond(
                _fgo_info->_para_pose[i][6],
                _fgo_info->_para_pose[i][3],
                _fgo_info->_para_pose[i][4],
                _fgo_info->_para_pose[i][5]).normalized());
            snapshot.time = _fgo_info->_Time[i];
            _diag_pre_nodes.push_back(snapshot);
        }
        _diag_pre_t_bl = Triple(_para_ex[0], _para_ex[1], _para_ex[2]);
        _diag_pre_R_bl = SO3(Eigen::Quaterniond(
            _para_ex[6], _para_ex[3], _para_ex[4], _para_ex[5])
            .normalized());

        _diagnoseLidarFactors("pre");
        return _diag_solve_id;
    }

    void lidarprocesser::endOptimizationDiagnostics(
        const ceres::Solver::Summary& summary, bool converged)
    {
        if (!_debug_info)
            return;

        _diagnoseLidarFactors("post");

        std::cout << "[LIDAR][DIAG][solve_summary] solve=" << _diag_solve_id
                  << " converged=" << (converged ? 1 : 0)
                  << " ceres_initial=" << std::scientific
                  << std::setprecision(8) << summary.initial_cost
                  << " ceres_final=" << summary.final_cost
                  << " iterations=" << summary.iterations.size()
                  << std::endl;

        const int n = std::min(
            static_cast<int>(_diag_pre_nodes.size()),
            _fgo_info->rover_count);
        for (int i = 0; i < n; ++i)
        {
            const DiagNodeSnapshot& before = _diag_pre_nodes[i];
            const Triple after_p(
                _fgo_info->_para_pose[i][0],
                _fgo_info->_para_pose[i][1],
                _fgo_info->_para_pose[i][2]);
            const SO3 after_R(Eigen::Quaterniond(
                _fgo_info->_para_pose[i][6],
                _fgo_info->_para_pose[i][3],
                _fgo_info->_para_pose[i][4],
                _fgo_info->_para_pose[i][5]).normalized());
            const SO3 dR = before.R.transpose() * after_R;
            const Eigen::AngleAxisd aa(dR);
            const Eigen::Vector3d drot =
                aa.axis() * aa.angle() * 57.29577951308232;
            std::cout << "[LIDAR][DIAG][state_delta] solve="
                      << _diag_solve_id << " node=" << i
                      << " time=" << std::fixed << std::setprecision(6)
                      << before.time << " dp=" << (after_p - before.p).norm()
                      << " m drot=" << drot.transpose()
                      << " deg rot_norm=" << drot.norm() << " deg"
                      << std::endl;
        }

        const Triple after_t_bl(_para_ex[0], _para_ex[1], _para_ex[2]);
        const SO3 after_R_bl(Eigen::Quaterniond(
            _para_ex[6], _para_ex[3], _para_ex[4], _para_ex[5])
            .normalized());
        const SO3 dRex = _diag_pre_R_bl.transpose() * after_R_bl;
        const Eigen::AngleAxisd aaex(dRex);
        std::cout << "[LIDAR][DIAG][extrinsic_delta] solve="
                  << _diag_solve_id
                  << " dt=" << (after_t_bl - _diag_pre_t_bl).norm()
                  << " m drot="
                  << (aaex.axis() * aaex.angle() *
                      57.29577951308232).transpose()
                  << " deg" << std::endl;
    }

    void lidarprocesser::recordOptimizationSummary(
        const ceres::Solver::Summary& summary, bool converged)
    {
        ++_runtime_solve_id;
        if (!_runtime_csv_ready)
        {
            std::filesystem::create_directories("output");
            _runtime_csv.open(
                "output/lidar_map_runtime.csv",
                std::ios::out | std::ios::trunc);
            if (_runtime_csv)
            {
                _runtime_csv
                    << "solve,time,map_version,reference_map,"
                       "source_selection,plane_ref,line_ref,plane_current,"
                       "line_current,plane_matched,line_matched,"
                       "plane_match_pct,line_match_pct,map_version_min,"
                       "map_version_max,mixed_map_versions,"
                       "plane_factors_window,line_factors_window,"
                       "plane_factors_new,line_factors_new,"
                       "plane_weighted_residual_rms,line_weighted_residual_rms,"
                       "plane_jacobian_max_error,line_jacobian_max_error,"
                       "hessian_condition,ceres_termination,ceres_iterations,"
                       "ceres_final_cost,converged,extrinsic_estimate_enabled,"
                       "extrinsic_tx,extrinsic_ty,extrinsic_tz,"
                       "extrinsic_delta_t,extrinsic_delta_rot_deg\n";
            }
            _runtime_csv_ready = true;
        }
        if (!_runtime_csv)
            return;

        auto plusPose = [](const double* x, const double* delta, double* out)
        {
            out[0] = x[0] + delta[0];
            out[1] = x[1] + delta[1];
            out[2] = x[2] + delta[2];
            Eigen::Quaterniond q(x[6], x[3], x[4], x[5]);
            q = (q.normalized() *
                 base_att_trans::deltaQ(
                     Eigen::Vector3d(delta[3], delta[4], delta[5])))
                    .normalized();
            out[3] = q.x();
            out[4] = q.y();
            out[5] = q.z();
            out[6] = q.w();
        };

        auto evaluate = [&](ceres::CostFunction* factor,
                            const std::vector<double*>& parameters,
                            int rows, double& residual_norm,
                            Eigen::Matrix<double, 6, 6>& hessian,
                            bool check_jacobian)
        {
            std::vector<Eigen::Matrix<double, Eigen::Dynamic, 7,
                                      Eigen::RowMajor>> blocks;
            std::vector<double*> pointers;
            for (size_t i = 0; i < parameters.size(); ++i)
            {
                blocks.emplace_back(rows, 7);
                blocks.back().setZero();
                pointers.push_back(blocks.back().data());
            }
            std::vector<double> residual(static_cast<size_t>(rows));
            factor->Evaluate(parameters.data(), residual.data(),
                             pointers.data());
            residual_norm = Eigen::Map<Eigen::VectorXd>(
                residual.data(), rows).norm();
            hessian.noalias() +=
                blocks[0].leftCols(6).transpose() *
                blocks[0].leftCols(6);
            if (!check_jacobian)
                return -1.0;

            Eigen::Matrix<double, Eigen::Dynamic, 6> numeric(rows, 6);
            std::vector<double> values[2] = {
                std::vector<double>(parameters[0], parameters[0] + 7),
                parameters.size() > 1
                    ? std::vector<double>(parameters[1], parameters[1] + 7)
                    : std::vector<double>(7, 0.0)};
            const double eps = 1e-6;
            for (int column = 0; column < 6; ++column)
            {
                double delta[6] = {0.0};
                delta[column] = eps;
                double plus[7], minus[7];
                plusPose(parameters[0], delta, plus);
                for (double& v : delta) v = -v;
                plusPose(parameters[0], delta, minus);
                std::vector<double*> pp, pm;
                std::vector<double> p0 = values[0], p1 = values[0];
                std::vector<double> s0, s1;
                if (parameters.size() > 1)
                {
                    s0.assign(parameters[1], parameters[1] + 7);
                    s1 = s0;
                }
                pp.push_back(plus);
                pm.push_back(minus);
                if (parameters.size() > 1)
                {
                    pp.push_back(s0.data());
                    pm.push_back(s1.data());
                }
                if (parameters.size() > 2)
                    pp.push_back(parameters[2]);
                if (parameters.size() > 2)
                    pm.push_back(parameters[2]);
                std::vector<double> rp(static_cast<size_t>(rows));
                std::vector<double> rm(static_cast<size_t>(rows));
                factor->Evaluate(pp.data(), rp.data(), nullptr);
                factor->Evaluate(pm.data(), rm.data(), nullptr);
                for (int row = 0; row < rows; ++row)
                    numeric(row, column) =
                        (rp[static_cast<size_t>(row)] -
                         rm[static_cast<size_t>(row)]) / (2.0 * eps);
            }
            const double scale = std::max(
                1e-12, numeric.cwiseAbs().maxCoeff());
            return (blocks[0].leftCols(6) - numeric).cwiseAbs().maxCoeff() /
                   scale;
        };

        int plane_count = 0;
        int line_count = 0;
        size_t map_version_min = std::numeric_limits<size_t>::max();
        size_t map_version_max = 0;
        int mixed_map_versions = 0;
        double plane_sq = 0.0;
        double line_sq = 0.0;
        double plane_jacobian = -1.0;
        double line_jacobian = -1.0;
        std::unordered_map<int, Eigen::Matrix<double, 6, 6>> node_hessians;
        bool checked_plane = false;
        bool checked_line = false;

        for (const LidarPlaneObs& obs : _plane_obs)
        {
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            std::unique_ptr<ceres::CostFunction> factor(
                _createPlaneFactor(obs, relative_source));
            std::vector<double*> parameters = {
                _fgo_info->_para_pose[obs.node]};
            if (relative_source)
                parameters.push_back(
                    _fgo_info->_para_pose[obs.reference_source_node]);
            parameters.push_back(_para_ex);
            double residual = 0.0;
            Eigen::Matrix<double, 6, 6> node_h =
                Eigen::Matrix<double, 6, 6>::Zero();
            const double error = evaluate(
                factor.get(), parameters,
                relative_source ? 4 : 3, residual, node_h,
                !checked_plane);
            plane_jacobian = checked_plane ? plane_jacobian : error;
            checked_plane = true;
            ++plane_count;
            plane_sq += residual * residual;
            map_version_min = std::min(map_version_min, obs.map_version);
            map_version_max = std::max(map_version_max, obs.map_version);
            if (obs.map_version != _map_version)
                ++mixed_map_versions;
            node_hessians[obs.node] += node_h;
        }

        for (const LidarLineObs& obs : _line_obs)
        {
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            std::unique_ptr<ceres::CostFunction> factor(
                _createLineFactor(obs, relative_source));
            std::vector<double*> parameters = {
                _fgo_info->_para_pose[obs.node]};
            if (relative_source)
                parameters.push_back(
                    _fgo_info->_para_pose[obs.reference_source_node]);
            parameters.push_back(_para_ex);
            double residual = 0.0;
            Eigen::Matrix<double, 6, 6> node_h =
                Eigen::Matrix<double, 6, 6>::Zero();
            const double error = evaluate(
                factor.get(), parameters, 6, residual, node_h,
                !checked_line);
            line_jacobian = checked_line ? line_jacobian : error;
            checked_line = true;
            ++line_count;
            line_sq += residual * residual;
            map_version_min = std::min(map_version_min, obs.map_version);
            map_version_max = std::max(map_version_max, obs.map_version);
            if (obs.map_version != _map_version)
                ++mixed_map_versions;
            node_hessians[obs.node] += node_h;
        }

        double condition = -1.0;
        double smallest = std::numeric_limits<double>::max();
        double largest = 0.0;
        for (const auto& item : node_hessians)
        {
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(
                item.second);
            if (eig.info() != Eigen::Success)
                continue;
            smallest = std::min(
                smallest, std::max(0.0, eig.eigenvalues().minCoeff()));
            largest = std::max(
                largest, std::max(0.0, eig.eigenvalues().maxCoeff()));
        }
        if (smallest != std::numeric_limits<double>::max())
            condition = smallest > 1e-12 ? largest / smallest : 1e30;

        const char* termination = "UNKNOWN";
        switch (summary.termination_type)
        {
        case ceres::CONVERGENCE: termination = "CONVERGENCE"; break;
        case ceres::NO_CONVERGENCE: termination = "NO_CONVERGENCE"; break;
        case ceres::FAILURE: termination = "FAILURE"; break;
        case ceres::USER_FAILURE: termination = "USER_FAILURE"; break;
        case ceres::USER_SUCCESS: termination = "USER_SUCCESS"; break;
        default: break;
        }

        const double plane_rate = _last_plane_candidates > 0
            ? 100.0 * _last_plane_matched / _last_plane_candidates : 0.0;
        const double line_rate = _last_line_candidates > 0
            ? 100.0 * _last_line_matched / _last_line_candidates : 0.0;
        const double plane_rms = plane_count > 0
            ? std::sqrt(plane_sq / plane_count) : 0.0;
        const double line_rms = line_count > 0
            ? std::sqrt(line_sq / line_count) : 0.0;
        const Eigen::Vector3d extrinsic_t(
            _para_ex[0], _para_ex[1], _para_ex[2]);
        const Eigen::Quaterniond extrinsic_q(
            _para_ex[6], _para_ex[3], _para_ex[4], _para_ex[5]);
        Eigen::Quaterniond extrinsic_error =
            _init_q_bl.conjugate() * extrinsic_q.normalized();
        extrinsic_error.normalize();
        const double extrinsic_rot_deg =
            Eigen::AngleAxisd(extrinsic_error).angle() *
            57.29577951308232;

        _runtime_csv
            << _runtime_solve_id << ',' << std::fixed << std::setprecision(6)
            << (_fgo_info->rover_count > 0
                    ? _fgo_info->_Time[_fgo_info->rover_count - 1] : 0.0)
            << ',' << _map_version << ",window,nearest-time,"
            << _last_ref_plane << ',' << _last_ref_line << ','
            << _last_plane_candidates << ',' << _last_line_candidates << ','
            << _last_plane_matched << ',' << _last_line_matched << ','
            << std::setprecision(4) << plane_rate << ',' << line_rate << ','
            << (map_version_min == std::numeric_limits<size_t>::max()
                    ? 0 : map_version_min) << ','
            << map_version_max << ',' << mixed_map_versions << ','
            << plane_count << ',' << line_count << ','
            << _last_plane_factors_new << ',' << _last_line_factors_new << ','
            << std::setprecision(8) << plane_rms << ',' << line_rms << ','
            << plane_jacobian << ',' << line_jacobian << ','
            << condition << ',' << termination << ','
            << summary.iterations.size() << ',' << summary.final_cost << ','
            << (converged ? 1 : 0) << ','
            << (_estimate_extrinsic ? 1 : 0) << ','
            << extrinsic_t.x() << ',' << extrinsic_t.y() << ','
            << extrinsic_t.z() << ','
            << (extrinsic_t - _init_t_bl).norm() << ','
            << extrinsic_rot_deg << '\n';
        _runtime_csv.flush();
    }
    void lidarprocesser::_diagnoseLidarFactors(const char* stage)
    {
        if (!_debug_info)
            return;
        if (!_diag_csv_ready)
        {
            std::filesystem::create_directories("output");
            _diag_factor_csv.open(
                "output/lidar_factor_diag.csv",
                std::ios::out | std::ios::trunc);
            if (_diag_factor_csv)
                _diag_factor_csv
                    << "solve,stage,kind,factor_id,node,node_time,"
                       "map_version,current_feature,reference_feature,"
                       "residual_norm,reference_source_node,"
                       "reference_source_nodes\n";
            _diag_csv_ready = true;
        }

        auto evaluate = [&](const LidarPlaneObs& obs)
        {
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            std::unique_ptr<ceres::CostFunction> factor(
                _createPlaneFactor(obs, relative_source));
            std::vector<double*> parameters = {
                _fgo_info->_para_pose[obs.node]};
            if (relative_source)
                parameters.push_back(
                    _fgo_info->_para_pose[obs.reference_source_node]);
            parameters.push_back(_para_ex);
            const int rows = relative_source ? 4 : 3;
            std::vector<double> residual(static_cast<size_t>(rows));
            factor->Evaluate(parameters.data(), residual.data(), nullptr);
            const double norm = Eigen::Map<Eigen::VectorXd>(
                residual.data(), rows).norm();
            if (_diag_factor_csv)
                _diag_factor_csv << _diag_solve_id << ',' << stage
                    << (relative_source ? ",plane_relative," : ",plane,")
                    << obs.factor_id << ',' << obs.node << ','
                    << std::setprecision(12) << obs.node_time << ','
                    << obs.map_version << ',' << obs.current_feature_id << ','
                    << obs.reference_feature_id << ',' << norm << ','
                    << obs.reference_source_node << ',';
            if (_diag_factor_csv)
            {
                for (size_t i = 0; i < obs.reference_source_nodes.size(); ++i)
                    _diag_factor_csv << (i ? ";" : "")
                                     << obs.reference_source_nodes[i];
                _diag_factor_csv << '\n';
            }
            if (_diag_level >= 2)
                std::cout << "[LIDAR][DIAG][factor] solve=" << _diag_solve_id
                          << " stage=" << stage << " kind=plane"
                          << " factor=" << obs.factor_id << " node=" << obs.node
                          << " residual=" << std::scientific
                          << std::setprecision(6) << norm << std::endl;
        };

        auto evaluateLine = [&](const LidarLineObs& obs)
        {
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            std::unique_ptr<ceres::CostFunction> factor(
                _createLineFactor(obs, relative_source));
            std::vector<double*> parameters = {
                _fgo_info->_para_pose[obs.node]};
            if (relative_source)
                parameters.push_back(
                    _fgo_info->_para_pose[obs.reference_source_node]);
            parameters.push_back(_para_ex);
            std::vector<double> residual(6);
            factor->Evaluate(parameters.data(), residual.data(), nullptr);
            const double norm = Eigen::Map<Eigen::VectorXd>(
                residual.data(), 6).norm();
            if (_diag_factor_csv)
                _diag_factor_csv << _diag_solve_id << ',' << stage
                    << (relative_source ? ",line_relative," : ",line,")
                    << obs.factor_id << ',' << obs.node << ','
                    << std::setprecision(12) << obs.node_time << ','
                    << obs.map_version << ',' << obs.current_feature_id << ','
                    << obs.reference_feature_id << ',' << norm << ','
                    << obs.reference_source_node << ',';
            if (_diag_factor_csv)
            {
                for (size_t i = 0; i < obs.reference_source_nodes.size(); ++i)
                    _diag_factor_csv << (i ? ";" : "")
                                     << obs.reference_source_nodes[i];
                _diag_factor_csv << '\n';
            }
            if (_diag_level >= 2)
                std::cout << "[LIDAR][DIAG][factor] solve=" << _diag_solve_id
                          << " stage=" << stage << " kind=line"
                          << " factor=" << obs.factor_id << " node=" << obs.node
                          << " residual=" << std::scientific
                          << std::setprecision(6) << norm << std::endl;
        };

        for (const LidarPlaneObs& obs : _plane_obs)
            if (obs.node >= 0 && obs.node < _fgo_info->rover_count)
                evaluate(obs);
        for (const LidarLineObs& obs : _line_obs)
            if (obs.node >= 0 && obs.node < _fgo_info->rover_count)
                evaluateLine(obs);
        if (_diag_factor_csv)
            _diag_factor_csv.flush();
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
        std::vector<Triple> surf_l, edge_l;
        CloudPtr merged;
        CloudPtr merged_feats;      // <global_map_points>features only
        std::vector<pending_sweep> raws;
        raws.reserve(batch.size());
        int    added = 0;
        double max_move = 0.0;
        size_t raw_pts = 0, merged_pts = 0;
        size_t raw_edge_total = 0, raw_plane_total = 0;
        size_t current_patch_total = 0, current_line_total = 0;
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

            for (const lidar_feature_point& f : comp.plane)
            {
                surf_l.push_back(f.p);
                surf_b.push_back(_R_bl * f.p + _t_bl);
            }
            for (const lidar_feature_point& f : comp.edge)
            {
                edge_l.push_back(f.p);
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

        if (_use_lidar_factor && sweep_processed)
        {
            const SO3 R_s_b = _fgo_info->_local_window
                ? SO3(_fgo_info->_rotToLocal(_fgo_info->_Rs[node]))
                : _fgo_info->_Rs[node];
            const Triple t_s_b = _fgo_info->_local_window
                ? _fgo_info->_toLocal(_fgo_info->_Ps[node])
                : _fgo_info->_Ps[node];

            _buildLocalMap(t_s_b, t_ref);
            const auto t_as = std::chrono::steady_clock::now();
            std::vector<LidarPlaneFeature> current_planes;
            std::vector<LidarLineFeature> current_lines;
            if (use_pp)
                current_planes = _extractPlaneFeatures(
                    surf_l, std::vector<int>(surf_l.size(), node),
                    _map_version);
            if (use_scan)
                current_lines = _extractLineFeatures(
                    edge_l, std::vector<int>(edge_l.size(), node),
                    _map_version);
            current_patch_total = current_planes.size();
            current_line_total = current_lines.size();
            if (_diag_level >= 1)
                std::cout << "[LIDAR][DIAG][frame] node=" << node
                          << " node_time=" << std::fixed
                          << std::setprecision(6) << t_ref
                          << " map_version=" << _map_version
                          << " build=" << _submap_build_seq
                          << " raw_points=" << raw_pts
                          << " valid_points=" << merged_pts
                          << " raw_edge=" << raw_edge_total
                          << " raw_plane=" << raw_plane_total
                          << " plane_patch=" << current_patch_total
                          << " line_segment=" << current_line_total
                          << std::endl;
            if (_diag_level >= 3)
            {
                for (const LidarPlaneFeature& feature : current_planes)
                    _logFeatureGeometry("current_plane", feature, t_ref);
                for (const LidarLineFeature& feature : current_lines)
                    _logFeatureGeometry("current_line", feature, t_ref);
            }
            added += _associate(current_planes, current_lines, node,
                                R_s_b, t_s_b);
            _last_plane_candidates = static_cast<int>(current_planes.size());
            _last_line_candidates = static_cast<int>(current_lines.size());
            _last_plane_matched = _assoc_matched_surf;
            _last_line_matched = _assoc_matched_edge;
            _last_plane_factors_new = std::count_if(
                _plane_obs.begin(), _plane_obs.end(),
                [&](const LidarPlaneObs& obs) { return obs.node == node; });
            _last_line_factors_new = std::count_if(
                _line_obs.begin(), _line_obs.end(),
                [&](const LidarLineObs& obs) { return obs.node == node; });
            _last_ref_plane = static_cast<int>(_submap_planes.size());
            _last_ref_line = static_cast<int>(_submap_lines.size());
            _t_assoc += msSince(t_as);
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
            folded = (d_pos < _map_trans_thresh) &&
                     (std::acos(cth) < _map_rot_thresh_rad);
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
                  << " structures: ref_plane=" << _submap_planes.size()
                  << " ref_line=" << _submap_lines.size()
                  << " cur_plane=" << current_patch_total
                  << " cur_line=" << current_line_total
                  << " -> obs: line=" << _line_obs.size()
                  << " plane=" << _plane_obs.size()
                  << " (+" << added << ")"
                  << " | rej qp=" << _assoc_q_surf
                  << " n=" << _assoc_rej_surf_normal
                  << " off=" << _assoc_rej_surf_offset
                  << " foot=" << _assoc_rej_surf_footprint
                  << " fold=" << _assoc_folded_surf
                  << " cap=" << _assoc_cap_dropped
                  << " | ql=" << _assoc_q_edge
                  << " dir=" << _assoc_rej_edge_dir
                  << " dist=" << _assoc_rej_edge_dist
                  << " overlap=" << _assoc_rej_edge_overlap
                  << " fold=" << _assoc_folded_edge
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
        _assoc_q_surf = _assoc_rej_surf_normal = 0;
        _assoc_rej_surf_offset = _assoc_rej_surf_footprint = 0;
        _assoc_q_edge = _assoc_rej_edge_dir = 0;
        _assoc_rej_edge_dist = _assoc_rej_edge_overlap = 0;
        _assoc_folded_surf = _assoc_folded_edge = 0;
        _assoc_matched_surf = _assoc_matched_edge = 0;
        _assoc_cap_dropped = 0;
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

    ceres::CostFunction* lidarprocesser::_createPlaneFactor(
        const LidarPlaneObs& obs, bool relative_source) const
    {
        if (relative_source)
        {
            return new lidar_feature_factor::LidarPlanePatchRelativeFactor(
                obs.centroid_l, obs.normal_l,
                obs.reference_centroid_source,
                obs.reference_normal_source,
                obs.relative_sqrt_information);
        }
        return new lidar_feature_factor::LidarPlanePatchFactor(
            obs.centroid_l, obs.normal_l,
            obs.reference_centroid, obs.reference_normal,
            obs.sqrt_information);
    }

    ceres::CostFunction* lidarprocesser::_createLineFactor(
        const LidarLineObs& obs, bool relative_source) const
    {
        if (relative_source)
        {
            return new lidar_feature_factor::LidarLineSegmentRelativeFactor(
                obs.centroid_l, obs.direction_l,
                obs.reference_centroid_source,
                obs.reference_direction_source,
                obs.sqrt_information, true);
        }
        return new lidar_feature_factor::LidarLineSegmentFactor(
            obs.centroid_l, obs.direction_l,
            obs.reference_centroid, obs.reference_direction,
            obs.sqrt_information, true);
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
            InitialPoseFactor* prior =
                new InitialPoseFactor(_init_t_bl, _init_q_bl);
            prior->sqrt_info.setZero();
            prior->sqrt_info.diagonal().head<3>() =
                _extrinsic_translation_sigma.cwiseInverse();
            prior->sqrt_info.diagonal().tail<3>() =
                _extrinsic_rotation_sigma.cwiseInverse();
            problem.AddResidualBlock(prior, nullptr, _para_ex);
        }

        if (_plane_obs.empty() && _line_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(kHuberSigma);

        for (const LidarPlaneObs& obs : _plane_obs)
        {
            if (!use_pp)
                break;
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            ceres::CostFunction* factor =
                _createPlaneFactor(obs, relative_source);
            if (relative_source)
            {
                problem.AddResidualBlock(
                    factor, loss,
                    _fgo_info->_para_pose[obs.node],
                    _fgo_info->_para_pose[obs.reference_source_node],
                    _para_ex);
            }
            else
            {
                problem.AddResidualBlock(
                    factor, loss,
                    _fgo_info->_para_pose[obs.node], _para_ex);
            }
        }

        for (const LidarLineObs& obs : _line_obs)
        {
            if (!use_scan)
                break;
            if (obs.node < 0 || obs.node >= _fgo_info->rover_count)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            ceres::CostFunction* factor =
                _createLineFactor(obs, relative_source);
            if (relative_source)
            {
                problem.AddResidualBlock(
                    factor, loss,
                    _fgo_info->_para_pose[obs.node],
                    _fgo_info->_para_pose[obs.reference_source_node],
                    _para_ex);
            }
            else
            {
                problem.AddResidualBlock(
                    factor, loss,
                    _fgo_info->_para_pose[obs.node], _para_ex);
            }
        }
    }
    void lidarprocesser::_addMarginInfo()
    {
        _fgo_info->addr_shift[reinterpret_cast<std::uintptr_t>(_para_ex)] =
            _para_ex;

        if (!_fgo_info->time_to_margin())
            return;
        if (_plane_obs.empty() && _line_obs.empty())
            return;

        ceres::LossFunction* loss = new ceres::HuberLoss(kHuberSigma);
        bool second_new =
            _fgo_info->_margin_flag == fgo_info::MARGIN_SECOND_NEW;
        int drop = second_new ? _fgo_info->_margin_drop_index : 0;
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
        for (const LidarPlaneObs& obs : _plane_obs)
        {
            if (!use_pp)
                break;
            if (obs.node != drop)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            ceres::CostFunction* factor =
                _createPlaneFactor(obs, relative_source);
            ResidualBlockInfo* info = nullptr;
            if (relative_source)
            {
                info = new ResidualBlockInfo(
                    factor, loss,
                    std::vector<double*>{
                        _fgo_info->_para_pose[drop],
                        _fgo_info->_para_pose[obs.reference_source_node],
                        _para_ex},
                    std::vector<int>{0});
            }
            else
            {
                info = new ResidualBlockInfo(
                    factor, loss,
                    std::vector<double*>{
                        _fgo_info->_para_pose[drop], _para_ex},
                    std::vector<int>{0});
            }
            _fgo_info->marginalization_info->addResidualBlockInfo(info);
            ++surf_margin;
        }

        for (const LidarLineObs& obs : _line_obs)
        {
            if (!use_scan)
                break;
            if (obs.node != drop)
                continue;
            const bool relative_source =
                obs.reference_source_node >= 0 &&
                obs.reference_source_node < _fgo_info->rover_count &&
                obs.reference_source_node != obs.node;
            ceres::CostFunction* factor =
                _createLineFactor(obs, relative_source);
            ResidualBlockInfo* info = nullptr;
            if (relative_source)
            {
                info = new ResidualBlockInfo(
                    factor, loss,
                    std::vector<double*>{
                        _fgo_info->_para_pose[drop],
                        _fgo_info->_para_pose[obs.reference_source_node],
                        _para_ex},
                    std::vector<int>{0});
            }
            else
            {
                info = new ResidualBlockInfo(
                    factor, loss,
                    std::vector<double*>{
                        _fgo_info->_para_pose[drop], _para_ex},
                    std::vector<int>{0});
            }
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
        for (LidarPlaneObs& obs : _plane_obs)
        {
            remap_node(obs.node);
            remap_node(obs.reference_source_node);
            for (int& source : obs.reference_source_nodes)
                remap_node(source);
        }
        for (LidarLineObs& obs : _line_obs)
        {
            remap_node(obs.node);
            remap_node(obs.reference_source_node);
            for (int& source : obs.reference_source_nodes)
                remap_node(source);
        }

        _plane_obs.erase(std::remove_if(
            _plane_obs.begin(), _plane_obs.end(),
            [](const LidarPlaneObs& o) { return o.node < 0; }),
            _plane_obs.end());
        _line_obs.erase(std::remove_if(
            _line_obs.begin(), _line_obs.end(),
            [](const LidarLineObs& o) { return o.node < 0; }),
            _line_obs.end());
    }
}
