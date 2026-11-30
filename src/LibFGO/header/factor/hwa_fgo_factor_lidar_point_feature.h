#ifndef HWA_FGO_FACTOR_LIDAR_POINT_FEATURE_H
#define HWA_FGO_FACTOR_LIDAR_POINT_FEATURE_H

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace hwa_fgo
{
    namespace lidar_feature_factor
    {
        template <typename T>
        inline Eigen::Matrix<T, 3, 1> transformedPoint(
            const Eigen::Vector3d& point_l,
            const T* const pose,
            const T* const extrinsic,
            const Eigen::Matrix3d& map_R_from_solver =
                Eigen::Matrix3d::Identity(),
            const Eigen::Vector3d& map_t_from_solver =
                Eigen::Vector3d::Zero())
        {
            const Eigen::Quaternion<T> q(
                pose[6], pose[3], pose[4], pose[5]);
            const Eigen::Quaternion<T> qe(
                extrinsic[6], extrinsic[3], extrinsic[4], extrinsic[5]);
            const Eigen::Matrix<T, 3, 3> R =
                q.normalized().toRotationMatrix();
            const Eigen::Matrix<T, 3, 3> Re =
                qe.normalized().toRotationMatrix();
            const Eigen::Matrix<T, 3, 1> P(
                pose[0], pose[1], pose[2]);
            const Eigen::Matrix<T, 3, 1> te(
                extrinsic[0], extrinsic[1], extrinsic[2]);
            return map_R_from_solver.template cast<T>() *
                       (R * (Re * point_l.template cast<T>() + te) + P) +
                   map_t_from_solver.template cast<T>();
        }

        struct LidarPointPlaneFixedFunctor
        {
            LidarPointPlaneFixedFunctor(
                const Eigen::Vector3d& point_l,
                const Eigen::Vector3d& reference_centroid,
                const Eigen::Vector3d& reference_normal,
                double sqrt_information,
                const Eigen::Matrix3d& map_R_from_solver,
                const Eigen::Vector3d& map_t_from_solver)
                : point_l_(point_l),
                  reference_centroid_(reference_centroid),
                  reference_normal_(reference_normal.normalized()),
                  sqrt_information_(sqrt_information),
                  map_R_from_solver_(map_R_from_solver),
                  map_t_from_solver_(map_t_from_solver)
            {
            }

            template <typename T>
            bool operator()(const T* const pose,
                            const T* const extrinsic,
                            T* residual) const
            {
                const Eigen::Matrix<T, 3, 1> point_w =
                    transformedPoint(
                        point_l_, pose, extrinsic, map_R_from_solver_,
                        map_t_from_solver_);
                residual[0] = T(sqrt_information_) *
                    reference_normal_.template cast<T>().dot(
                        point_w - reference_centroid_.template cast<T>());
                return true;
            }

            Eigen::Vector3d point_l_;
            Eigen::Vector3d reference_centroid_;
            Eigen::Vector3d reference_normal_;
            double sqrt_information_;
            Eigen::Matrix3d map_R_from_solver_;
            Eigen::Vector3d map_t_from_solver_;
        };

        struct LidarPointPlaneRelativeFunctor
        {
            LidarPointPlaneRelativeFunctor(
                const Eigen::Vector3d& point_l,
                const Eigen::Vector3d& reference_centroid_source,
                const Eigen::Vector3d& reference_normal_source,
                double sqrt_information)
                : point_l_(point_l),
                  reference_centroid_source_(reference_centroid_source),
                  reference_normal_source_(reference_normal_source.normalized()),
                  sqrt_information_(sqrt_information)
            {
            }

            template <typename T>
            bool operator()(const T* const current_pose,
                            const T* const source_pose,
                            const T* const extrinsic,
                            T* residual) const
            {
                const Eigen::Matrix<T, 3, 1> point_w =
                    transformedPoint(point_l_, current_pose, extrinsic);
                const Eigen::Quaternion<T> qs(
                    source_pose[6], source_pose[3],
                    source_pose[4], source_pose[5]);
                const Eigen::Matrix<T, 3, 3> Rs =
                    qs.normalized().toRotationMatrix();
                const Eigen::Matrix<T, 3, 1> Ps(
                    source_pose[0], source_pose[1], source_pose[2]);
                const Eigen::Matrix<T, 3, 1> reference_w =
                    Rs * reference_centroid_source_.template cast<T>() + Ps;
                const Eigen::Matrix<T, 3, 1> normal_w =
                    Rs * reference_normal_source_.template cast<T>();
                residual[0] = T(sqrt_information_) *
                    normal_w.dot(point_w - reference_w);
                return true;
            }

            Eigen::Vector3d point_l_;
            Eigen::Vector3d reference_centroid_source_;
            Eigen::Vector3d reference_normal_source_;
            double sqrt_information_;
        };

        struct LidarPointLineFixedFunctor
        {
            LidarPointLineFixedFunctor(
                const Eigen::Vector3d& point_l,
                const Eigen::Vector3d& reference_centroid,
                const Eigen::Vector3d& reference_direction,
                double sqrt_information,
                const Eigen::Matrix3d& map_R_from_solver,
                const Eigen::Vector3d& map_t_from_solver)
                : point_l_(point_l),
                  reference_centroid_(reference_centroid),
                  reference_direction_(reference_direction.normalized()),
                  sqrt_information_(sqrt_information),
                  map_R_from_solver_(map_R_from_solver),
                  map_t_from_solver_(map_t_from_solver)
            {
            }

            template <typename T>
            bool operator()(const T* const pose,
                            const T* const extrinsic,
                            T* residual) const
            {
                const Eigen::Matrix<T, 3, 1> point_w =
                    transformedPoint(
                        point_l_, pose, extrinsic, map_R_from_solver_,
                        map_t_from_solver_);
                const Eigen::Matrix<T, 3, 1> direction =
                    reference_direction_.template cast<T>();
                const Eigen::Matrix<T, 3, 1> delta =
                    point_w - reference_centroid_.template cast<T>();
                Eigen::Map<Eigen::Matrix<T, 3, 1>> residual_map(residual);
                residual_map = T(sqrt_information_) *
                    (delta - direction.dot(delta) * direction);
                return true;
            }

            Eigen::Vector3d point_l_;
            Eigen::Vector3d reference_centroid_;
            Eigen::Vector3d reference_direction_;
            double sqrt_information_;
            Eigen::Matrix3d map_R_from_solver_;
            Eigen::Vector3d map_t_from_solver_;
        };

        struct LidarPointLineRelativeFunctor
        {
            LidarPointLineRelativeFunctor(
                const Eigen::Vector3d& point_l,
                const Eigen::Vector3d& reference_centroid_source,
                const Eigen::Vector3d& reference_direction_source,
                double sqrt_information)
                : point_l_(point_l),
                  reference_centroid_source_(reference_centroid_source),
                  reference_direction_source_(reference_direction_source.normalized()),
                  sqrt_information_(sqrt_information)
            {
            }

            template <typename T>
            bool operator()(const T* const current_pose,
                            const T* const source_pose,
                            const T* const extrinsic,
                            T* residual) const
            {
                const Eigen::Matrix<T, 3, 1> point_w =
                    transformedPoint(point_l_, current_pose, extrinsic);
                const Eigen::Quaternion<T> qs(
                    source_pose[6], source_pose[3],
                    source_pose[4], source_pose[5]);
                const Eigen::Matrix<T, 3, 3> Rs =
                    qs.normalized().toRotationMatrix();
                const Eigen::Matrix<T, 3, 1> Ps(
                    source_pose[0], source_pose[1], source_pose[2]);
                const Eigen::Matrix<T, 3, 1> reference_w =
                    Rs * reference_centroid_source_.template cast<T>() + Ps;
                const Eigen::Matrix<T, 3, 1> direction_w =
                    Rs * reference_direction_source_.template cast<T>();
                const Eigen::Matrix<T, 3, 1> delta =
                    point_w - reference_w;
                Eigen::Map<Eigen::Matrix<T, 3, 1>> residual_map(residual);
                residual_map = T(sqrt_information_) *
                    (delta - direction_w.dot(delta) * direction_w);
                return true;
            }

            Eigen::Vector3d point_l_;
            Eigen::Vector3d reference_centroid_source_;
            Eigen::Vector3d reference_direction_source_;
            double sqrt_information_;
        };

        inline ceres::CostFunction* CreateLidarPointPlaneFixedFactor(
            const Eigen::Vector3d& point_l,
            const Eigen::Vector3d& reference_centroid,
            const Eigen::Vector3d& reference_normal,
            double sqrt_information,
            const Eigen::Matrix3d& map_R_from_solver,
            const Eigen::Vector3d& map_t_from_solver)
        {
            return new ceres::AutoDiffCostFunction<
                LidarPointPlaneFixedFunctor, 1, 7, 7>(
                new LidarPointPlaneFixedFunctor(
                    point_l, reference_centroid, reference_normal,
                    sqrt_information, map_R_from_solver,
                    map_t_from_solver));
        }

        inline ceres::CostFunction* CreateLidarPointPlaneRelativeFactor(
            const Eigen::Vector3d& point_l,
            const Eigen::Vector3d& reference_centroid_source,
            const Eigen::Vector3d& reference_normal_source,
            double sqrt_information)
        {
            return new ceres::AutoDiffCostFunction<
                LidarPointPlaneRelativeFunctor, 1, 7, 7, 7>(
                new LidarPointPlaneRelativeFunctor(
                    point_l, reference_centroid_source,
                    reference_normal_source, sqrt_information));
        }

        inline ceres::CostFunction* CreateLidarPointLineFixedFactor(
            const Eigen::Vector3d& point_l,
            const Eigen::Vector3d& reference_centroid,
            const Eigen::Vector3d& reference_direction,
            double sqrt_information,
            const Eigen::Matrix3d& map_R_from_solver,
            const Eigen::Vector3d& map_t_from_solver)
        {
            return new ceres::AutoDiffCostFunction<
                LidarPointLineFixedFunctor, 3, 7, 7>(
                new LidarPointLineFixedFunctor(
                    point_l, reference_centroid, reference_direction,
                    sqrt_information, map_R_from_solver,
                    map_t_from_solver));
        }

        inline ceres::CostFunction* CreateLidarPointLineRelativeFactor(
            const Eigen::Vector3d& point_l,
            const Eigen::Vector3d& reference_centroid_source,
            const Eigen::Vector3d& reference_direction_source,
            double sqrt_information)
        {
            return new ceres::AutoDiffCostFunction<
                LidarPointLineRelativeFunctor, 3, 7, 7, 7>(
                new LidarPointLineRelativeFunctor(
                    point_l, reference_centroid_source,
                    reference_direction_source, sqrt_information));
        }
    }
}

#endif
