#ifndef HWA_FGO_FACTOR_LIDAR_FEATURE_H
#define HWA_FGO_FACTOR_LIDAR_FEATURE_H

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include "hwa_base_posetrans.h"

namespace hwa_fgo
{
    namespace lidar_feature_factor
    {
        inline bool makeBasis(const Eigen::Vector3d& direction,
                              Eigen::Vector3d& first,
                              Eigen::Vector3d& second)
        {
            if (!direction.allFinite() || direction.squaredNorm() < 1e-12)
                return false;

            const Eigen::Vector3d axis =
                std::fabs(direction.x()) < 0.7
                    ? Eigen::Vector3d::UnitX()
                    : Eigen::Vector3d::UnitY();
            first = direction.cross(axis).normalized();
            second = direction.cross(first).normalized();
            return first.allFinite() && second.allFinite();
        }

        /**
         * @brief Residual of two corresponding plane patches.
         *
         * residual[0]   = reference_normal . centroid_offset
         * residual[1..2] = current_normal_world in the reference tangent basis
         *
         * The patch measurement is fixed in the current node's lidar frame.
         * The reference patch is fixed in the Submap frame.  A 3x3 square-root
         * information matrix gives the signed plane offset and the two angular
         * components independent units.  Tangential centroid motion is left
         * unconstrained because a plane patch does not identify it.
         */
        class LidarPlanePatchFactor
            : public ceres::SizedCostFunction<3, 7, 7>
        {
        public:
            LidarPlanePatchFactor(
                const Eigen::Vector3d& centroid_l,
                const Eigen::Vector3d& normal_l,
                const Eigen::Vector3d& reference_centroid,
                const Eigen::Vector3d& reference_normal,
                const Eigen::Matrix3d& sqrt_information,
                const Eigen::Matrix3d& map_R_from_solver =
                    Eigen::Matrix3d::Identity(),
                const Eigen::Vector3d& map_t_from_solver =
                    Eigen::Vector3d::Zero(),
                bool orientation_residual = true)
                : centroid_l_(centroid_l),
                  normal_l_(normal_l.normalized()),
                  reference_centroid_(reference_centroid),
                  reference_normal_(reference_normal.normalized()),
                  sqrt_information_(sqrt_information),
                  map_R_from_solver_(map_R_from_solver),
                  map_t_from_solver_(map_t_from_solver),
                  orientation_residual_(orientation_residual)
            {
            }

            bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const override
            {
                Eigen::Vector3d P(parameters[0][0], parameters[0][1],
                                  parameters[0][2]);
                Eigen::Quaterniond Q(parameters[0][6], parameters[0][3],
                                     parameters[0][4], parameters[0][5]);
                Q.normalize();
                const Eigen::Matrix3d R = Q.toRotationMatrix();

                Eigen::Vector3d t_bl(parameters[1][0], parameters[1][1],
                                     parameters[1][2]);
                Eigen::Quaterniond Q_bl(parameters[1][6], parameters[1][3],
                                        parameters[1][4], parameters[1][5]);
                Q_bl.normalize();
                const Eigen::Matrix3d R_bl = Q_bl.toRotationMatrix();

                const Eigen::Vector3d centroid_b =
                    R_bl * centroid_l_ + t_bl;
                const Eigen::Vector3d centroid_s = R * centroid_b + P;
                const Eigen::Vector3d centroid_w =
                    map_R_from_solver_ * centroid_s + map_t_from_solver_;
                const Eigen::Vector3d normal_b = R_bl * normal_l_;
                const Eigen::Vector3d normal_w =
                    map_R_from_solver_ * R * normal_b;
                const Eigen::Matrix3d R_map = map_R_from_solver_ * R;

                Eigen::Vector3d tangent_a, tangent_b;
                Eigen::Map<Eigen::Matrix<double, 3, 1>> residual_map(
                    residuals);
                if (!makeBasis(reference_normal_, tangent_a, tangent_b))
                {
                    residual_map.setZero();
                    return false;
                }

                Eigen::Matrix<double, 3, 1> raw;
                raw(0) = reference_normal_.dot(
                    centroid_w - reference_centroid_);
                raw(1) = tangent_a.dot(normal_w);
                raw(2) = tangent_b.dot(normal_w);
                if (!orientation_residual_)
                {
                    raw(1) = 0.0;
                    raw(2) = 0.0;
                }
                residual_map = sqrt_information_ * raw;

                if (!jacobians)
                    return true;

                Eigen::Matrix<double, 3, 7> J_pose =
                    Eigen::Matrix<double, 3, 7>::Zero();
                Eigen::Matrix<double, 3, 7> J_extrinsic =
                    Eigen::Matrix<double, 3, 7>::Zero();

                J_pose.block<1, 3>(0, 0) =
                    reference_normal_.transpose() * map_R_from_solver_;
                J_pose.block<1, 3>(0, 3) =
                    reference_normal_.transpose() *
                    (-R_map * base_att_trans::skewSymmetric(centroid_b));

                Eigen::Matrix<double, 2, 3> normal_rows;
                normal_rows.row(0) = tangent_a.transpose();
                normal_rows.row(1) = tangent_b.transpose();
                J_pose.block<2, 3>(1, 3) =
                    normal_rows *
                    (-R_map * base_att_trans::skewSymmetric(normal_b));

                J_extrinsic.block<1, 3>(0, 0) =
                    reference_normal_.transpose() * R_map;
                J_extrinsic.block<1, 3>(0, 3) =
                    reference_normal_.transpose() * (-R_map * R_bl) *
                    base_att_trans::skewSymmetric(centroid_l_);
                J_extrinsic.block<2, 3>(1, 3) =
                    normal_rows *
                    (-R_map * R_bl *
                     base_att_trans::skewSymmetric(normal_l_));
                if (!orientation_residual_)
                {
                    J_pose.block<2, 7>(1, 0).setZero();
                    J_extrinsic.block<2, 7>(1, 0).setZero();
                }

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 7,
                        Eigen::RowMajor>> jacobian_pose(jacobians[0]);
                    jacobian_pose = sqrt_information_ * J_pose;
                }
                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 7,
                        Eigen::RowMajor>> jacobian_extrinsic(jacobians[1]);
                    jacobian_extrinsic =
                        sqrt_information_ * J_extrinsic;
                }
                return true;
            }

        private:
            Eigen::Vector3d centroid_l_;
            Eigen::Vector3d normal_l_;
            Eigen::Vector3d reference_centroid_;
            Eigen::Vector3d reference_normal_;
            Eigen::Matrix3d sqrt_information_;
            Eigen::Matrix3d map_R_from_solver_;
            Eigen::Vector3d map_t_from_solver_;
            bool orientation_residual_ = true;
        };

        /**
         * @brief Residual of two corresponding line segments.
         *
         * residual[0..2] = centroid offset perpendicular to the reference line
         *                  (or the full centroid offset when lateral_only=false)
         * residual[3..5] = reference_direction x current_direction
         *
         * Segment length and overlap are part of the association gate.
         */
        class LidarLineSegmentFactor
            : public ceres::SizedCostFunction<6, 7, 7>
        {
        public:
            LidarLineSegmentFactor(
                const Eigen::Vector3d& centroid_l,
                const Eigen::Vector3d& direction_l,
                const Eigen::Vector3d& reference_centroid,
                const Eigen::Vector3d& reference_direction,
                const Eigen::Matrix<double, 6, 6>& sqrt_information,
                bool lateral_only = true,
                const Eigen::Matrix3d& map_R_from_solver =
                    Eigen::Matrix3d::Identity(),
                const Eigen::Vector3d& map_t_from_solver =
                    Eigen::Vector3d::Zero())
                : centroid_l_(centroid_l),
                  direction_l_(direction_l.normalized()),
                  reference_centroid_(reference_centroid),
                  reference_direction_(reference_direction.normalized()),
                  sqrt_information_(sqrt_information),
                  lateral_only_(lateral_only),
                  map_R_from_solver_(map_R_from_solver),
                  map_t_from_solver_(map_t_from_solver)
            {
            }

            bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const override
            {
                Eigen::Vector3d P(parameters[0][0], parameters[0][1],
                                  parameters[0][2]);
                Eigen::Quaterniond Q(parameters[0][6], parameters[0][3],
                                     parameters[0][4], parameters[0][5]);
                Q.normalize();
                const Eigen::Matrix3d R = Q.toRotationMatrix();

                Eigen::Vector3d t_bl(parameters[1][0], parameters[1][1],
                                     parameters[1][2]);
                Eigen::Quaterniond Q_bl(parameters[1][6], parameters[1][3],
                                        parameters[1][4], parameters[1][5]);
                Q_bl.normalize();
                const Eigen::Matrix3d R_bl = Q_bl.toRotationMatrix();

                const Eigen::Vector3d centroid_b =
                    R_bl * centroid_l_ + t_bl;
                const Eigen::Vector3d centroid_s = R * centroid_b + P;
                const Eigen::Vector3d centroid_w =
                    map_R_from_solver_ * centroid_s + map_t_from_solver_;
                const Eigen::Vector3d direction_b = R_bl * direction_l_;
                const Eigen::Vector3d direction_w =
                    map_R_from_solver_ * R * direction_b;
                const Eigen::Matrix3d R_map = map_R_from_solver_ * R;

                Eigen::Map<Eigen::Matrix<double, 6, 1>> residual_map(
                    residuals);
                const Eigen::Vector3d center_delta =
                    centroid_w - reference_centroid_;
                const Eigen::Vector3d tangent_offset =
                    center_delta - reference_direction_.dot(center_delta) *
                    reference_direction_;
                Eigen::Matrix<double, 6, 1> raw;
                raw.template head<3>() =
                    lateral_only_ ? tangent_offset : center_delta;
                raw.template tail<3>() = reference_direction_.cross(direction_w);
                residual_map = sqrt_information_ * raw;

                if (!jacobians)
                    return true;

                Eigen::Matrix<double, 6, 7> J_pose =
                    Eigen::Matrix<double, 6, 7>::Zero();
                Eigen::Matrix<double, 6, 7> J_extrinsic =
                    Eigen::Matrix<double, 6, 7>::Zero();

                const Eigen::Matrix3d projector =
                    Eigen::Matrix3d::Identity() -
                    reference_direction_ * reference_direction_.transpose();
                const Eigen::Matrix3d center_jacobian =
                    lateral_only_ ? projector :
                    Eigen::Matrix3d::Identity();
                const Eigen::Matrix3d direction_cross =
                    base_att_trans::skewSymmetric(reference_direction_);
                J_pose.block<3, 3>(0, 0) =
                    center_jacobian * map_R_from_solver_;
                J_pose.block<3, 3>(0, 3) =
                    center_jacobian * (-R_map *
                        base_att_trans::skewSymmetric(centroid_b));
                J_pose.block<3, 3>(3, 3) =
                    direction_cross *
                    (-R_map * base_att_trans::skewSymmetric(direction_b));

                J_extrinsic.block<3, 3>(0, 0) =
                    center_jacobian * R_map;
                J_extrinsic.block<3, 3>(0, 3) =
                    center_jacobian * (-R_map * R_bl) *
                    base_att_trans::skewSymmetric(centroid_l_);
                J_extrinsic.block<3, 3>(3, 3) =
                    direction_cross * (-R_map * R_bl) *
                    base_att_trans::skewSymmetric(direction_l_);

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 6, 7,
                        Eigen::RowMajor>> jacobian_pose(jacobians[0]);
                    jacobian_pose = sqrt_information_ * J_pose;
                }
                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 6, 7,
                        Eigen::RowMajor>> jacobian_extrinsic(jacobians[1]);
                    jacobian_extrinsic =
                        sqrt_information_ * J_extrinsic;
                }
                return true;
            }

        private:
            Eigen::Vector3d centroid_l_;
            Eigen::Vector3d direction_l_;
            Eigen::Vector3d reference_centroid_;
            Eigen::Vector3d reference_direction_;
            Eigen::Matrix<double, 6, 6> sqrt_information_;
            bool lateral_only_ = true;
            Eigen::Matrix3d map_R_from_solver_;
            Eigen::Vector3d map_t_from_solver_;
        };

        /**
         * @brief Plane-patch factor connecting the current and source nodes.
         *
         * The reference patch is stored in the source node's body frame:
         *   c_w = R_s * c_s + t_s
         *   n_w = R_s * n_s
         *
         * residual[0]   = n_ref_w . (c_cur_w - c_ref_w)
         * residual[1..3] = n_ref_w x n_cur_w
         */
        class LidarPlanePatchRelativeFactor
            : public ceres::SizedCostFunction<4, 7, 7, 7>
        {
        public:
            LidarPlanePatchRelativeFactor(
                const Eigen::Vector3d& current_centroid_l,
                const Eigen::Vector3d& current_normal_l,
                const Eigen::Vector3d& reference_centroid_s,
                const Eigen::Vector3d& reference_normal_s,
                const Eigen::Matrix<double, 4, 4>& sqrt_information,
                bool orientation_residual = true)
                : current_centroid_l_(current_centroid_l),
                  current_normal_l_(current_normal_l.normalized()),
                  reference_centroid_s_(reference_centroid_s),
                  reference_normal_s_(reference_normal_s.normalized()),
                  sqrt_information_(sqrt_information),
                  orientation_residual_(orientation_residual)
            {
            }

            bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const override
            {
                Eigen::Quaterniond qc(parameters[0][6], parameters[0][3],
                                      parameters[0][4], parameters[0][5]);
                Eigen::Quaterniond qs(parameters[1][6], parameters[1][3],
                                      parameters[1][4], parameters[1][5]);
                Eigen::Quaterniond qe(parameters[2][6], parameters[2][3],
                                      parameters[2][4], parameters[2][5]);
                const Eigen::Matrix3d Rc = qc.normalized().toRotationMatrix();
                const Eigen::Matrix3d Rs = qs.normalized().toRotationMatrix();
                const Eigen::Matrix3d Re = qe.normalized().toRotationMatrix();
                const Eigen::Vector3d Pc(parameters[0][0], parameters[0][1],
                                         parameters[0][2]);
                const Eigen::Vector3d Ps(parameters[1][0], parameters[1][1],
                                         parameters[1][2]);
                const Eigen::Vector3d te(parameters[2][0], parameters[2][1],
                                         parameters[2][2]);

                const Eigen::Vector3d current_centroid_b =
                    Re * current_centroid_l_ + te;
                const Eigen::Vector3d current_centroid_w =
                    Rc * current_centroid_b + Pc;
                const Eigen::Vector3d current_normal_w =
                    Rc * Re * current_normal_l_;
                const Eigen::Vector3d reference_centroid_w =
                    Rs * reference_centroid_s_ + Ps;
                const Eigen::Vector3d reference_normal_w =
                    Rs * reference_normal_s_;

                Eigen::Matrix<double, 4, 1> raw;
                raw(0) = reference_normal_w.dot(
                    current_centroid_w - reference_centroid_w);
                raw.template tail<3>() =
                    reference_normal_w.cross(current_normal_w);
                if (!orientation_residual_)
                    raw.template tail<3>().setZero();
                Eigen::Map<Eigen::Matrix<double, 4, 1>> residual_map(
                    residuals);
                residual_map = sqrt_information_ * raw;

                if (!jacobians)
                    return true;

                Eigen::Matrix<double, 4, 7> J_cur =
                    Eigen::Matrix<double, 4, 7>::Zero();
                Eigen::Matrix<double, 4, 7> J_src =
                    Eigen::Matrix<double, 4, 7>::Zero();
                Eigen::Matrix<double, 4, 7> J_ext =
                    Eigen::Matrix<double, 4, 7>::Zero();

                J_cur.block<1, 3>(0, 0) =
                    reference_normal_w.transpose();
                J_cur.block<1, 3>(0, 3) =
                    reference_normal_w.transpose() *
                    (-Rc * base_att_trans::skewSymmetric(
                        current_centroid_b));
                J_cur.block<3, 3>(1, 3) =
                    base_att_trans::skewSymmetric(reference_normal_w) *
                    (-Rc * base_att_trans::skewSymmetric(
                        Re * current_normal_l_));

                const Eigen::Vector3d center_delta =
                    current_centroid_w - reference_centroid_w;
                J_src.block<1, 3>(0, 0) =
                    -reference_normal_w.transpose();
                J_src.block<1, 3>(0, 3) =
                    -center_delta.transpose() * Rs *
                        base_att_trans::skewSymmetric(reference_normal_s_) +
                    reference_normal_w.transpose() * Rs *
                        base_att_trans::skewSymmetric(
                            reference_centroid_s_);
                J_src.block<3, 3>(1, 3) =
                    -base_att_trans::skewSymmetric(current_normal_w) *
                    (-Rs * base_att_trans::skewSymmetric(
                        reference_normal_s_));

                J_ext.block<1, 3>(0, 0) =
                    reference_normal_w.transpose() * Rc;
                J_ext.block<1, 3>(0, 3) =
                    reference_normal_w.transpose() * (-Rc * Re) *
                    base_att_trans::skewSymmetric(current_centroid_l_);
                J_ext.block<3, 3>(1, 3) =
                    base_att_trans::skewSymmetric(reference_normal_w) *
                    (-Rc * Re) *
                    base_att_trans::skewSymmetric(current_normal_l_);
                if (!orientation_residual_)
                {
                    J_cur.block<3, 7>(1, 0).setZero();
                    J_src.block<3, 7>(1, 0).setZero();
                    J_ext.block<3, 7>(1, 0).setZero();
                }

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 4, 7,
                        Eigen::RowMajor>> j(jacobians[0]);
                    j = sqrt_information_ * J_cur;
                }
                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 4, 7,
                        Eigen::RowMajor>> j(jacobians[1]);
                    j = sqrt_information_ * J_src;
                }
                if (jacobians[2])
                {
                    Eigen::Map<Eigen::Matrix<double, 4, 7,
                        Eigen::RowMajor>> j(jacobians[2]);
                    j = sqrt_information_ * J_ext;
                }
                return true;
            }

        private:
            Eigen::Vector3d current_centroid_l_;
            Eigen::Vector3d current_normal_l_;
            Eigen::Vector3d reference_centroid_s_;
            Eigen::Vector3d reference_normal_s_;
            Eigen::Matrix<double, 4, 4> sqrt_information_;
            bool orientation_residual_ = true;
        };

        /**
         * @brief Line-segment factor connecting the current and source nodes.
         *
         * The lateral-only residual excludes the longitudinal midpoint
         * difference when enabled.  Segment overlap remains an association
         * gate; the full-center mode is kept only for controlled A/B tests.
         */
        class LidarLineSegmentRelativeFactor
            : public ceres::SizedCostFunction<6, 7, 7, 7>
        {
        public:
            LidarLineSegmentRelativeFactor(
                const Eigen::Vector3d& current_centroid_l,
                const Eigen::Vector3d& current_direction_l,
                const Eigen::Vector3d& reference_centroid_s,
                const Eigen::Vector3d& reference_direction_s,
                const Eigen::Matrix<double, 6, 6>& sqrt_information,
                bool lateral_only = true)
                : current_centroid_l_(current_centroid_l),
                  current_direction_l_(current_direction_l.normalized()),
                  reference_centroid_s_(reference_centroid_s),
                  reference_direction_s_(reference_direction_s.normalized()),
                  sqrt_information_(sqrt_information),
                  lateral_only_(lateral_only)
            {
            }

            bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const override
            {
                Eigen::Quaterniond qc(parameters[0][6], parameters[0][3],
                                      parameters[0][4], parameters[0][5]);
                Eigen::Quaterniond qs(parameters[1][6], parameters[1][3],
                                      parameters[1][4], parameters[1][5]);
                Eigen::Quaterniond qe(parameters[2][6], parameters[2][3],
                                      parameters[2][4], parameters[2][5]);
                const Eigen::Matrix3d Rc = qc.normalized().toRotationMatrix();
                const Eigen::Matrix3d Rs = qs.normalized().toRotationMatrix();
                const Eigen::Matrix3d Re = qe.normalized().toRotationMatrix();
                const Eigen::Vector3d Pc(parameters[0][0], parameters[0][1],
                                         parameters[0][2]);
                const Eigen::Vector3d Ps(parameters[1][0], parameters[1][1],
                                         parameters[1][2]);
                const Eigen::Vector3d te(parameters[2][0], parameters[2][1],
                                         parameters[2][2]);

                const Eigen::Vector3d current_centroid_b =
                    Re * current_centroid_l_ + te;
                const Eigen::Vector3d current_centroid_w =
                    Rc * current_centroid_b + Pc;
                const Eigen::Vector3d current_direction_b =
                    Re * current_direction_l_;
                const Eigen::Vector3d current_direction_w =
                    Rc * current_direction_b;
                const Eigen::Vector3d reference_centroid_w =
                    Rs * reference_centroid_s_ + Ps;
                const Eigen::Vector3d reference_direction_w =
                    Rs * reference_direction_s_;

                const Eigen::Vector3d center_delta =
                    current_centroid_w - reference_centroid_w;
                const Eigen::Vector3d tangent_offset =
                    center_delta -
                    reference_direction_w.dot(center_delta) *
                    reference_direction_w;
                Eigen::Matrix<double, 6, 1> raw;
                raw.template head<3>() =
                    lateral_only_ ? tangent_offset : center_delta;
                raw.template tail<3>() =
                    reference_direction_w.cross(current_direction_w);
                Eigen::Map<Eigen::Matrix<double, 6, 1>> residual_map(
                    residuals);
                residual_map = sqrt_information_ * raw;

                if (!jacobians)
                    return true;

                const Eigen::Matrix3d projector =
                    Eigen::Matrix3d::Identity() -
                    reference_direction_w *
                    reference_direction_w.transpose();
                const Eigen::Matrix3d center_jacobian =
                    lateral_only_ ? projector :
                    Eigen::Matrix3d::Identity();
                const Eigen::Matrix3d current_cross =
                    base_att_trans::skewSymmetric(current_direction_w);
                Eigen::Matrix<double, 6, 7> J_cur =
                    Eigen::Matrix<double, 6, 7>::Zero();
                Eigen::Matrix<double, 6, 7> J_src =
                    Eigen::Matrix<double, 6, 7>::Zero();
                Eigen::Matrix<double, 6, 7> J_ext =
                    Eigen::Matrix<double, 6, 7>::Zero();

                J_cur.block<3, 3>(0, 0) = center_jacobian;
                J_cur.block<3, 3>(0, 3) =
                    center_jacobian * (-Rc * base_att_trans::skewSymmetric(
                        current_centroid_b));
                J_cur.block<3, 3>(3, 3) =
                    base_att_trans::skewSymmetric(reference_direction_w) *
                    (-Rc * base_att_trans::skewSymmetric(
                        current_direction_b));

                J_src.block<3, 3>(0, 0) = -center_jacobian;
                if (lateral_only_)
                {
                    const double along =
                        reference_direction_w.dot(center_delta);
                    J_src.block<3, 3>(0, 3) =
                        projector * Rs *
                            base_att_trans::skewSymmetric(
                                reference_centroid_s_) +
                        Rs * base_att_trans::skewSymmetric(
                            reference_direction_s_) * along +
                        reference_direction_w *
                            (center_delta.transpose() * Rs *
                             base_att_trans::skewSymmetric(
                                 reference_direction_s_));
                }
                else
                {
                    J_src.block<3, 3>(0, 3) =
                        Rs * base_att_trans::skewSymmetric(
                            reference_centroid_s_);
                }
                J_src.block<3, 3>(3, 3) =
                    -current_cross *
                    (-Rs * base_att_trans::skewSymmetric(
                        reference_direction_s_));

                J_ext.block<3, 3>(0, 0) = center_jacobian * Rc;
                J_ext.block<3, 3>(0, 3) =
                    center_jacobian * (-Rc * Re) *
                    base_att_trans::skewSymmetric(current_centroid_l_);
                J_ext.block<3, 3>(3, 3) =
                    base_att_trans::skewSymmetric(reference_direction_w) *
                    (-Rc * Re) *
                    base_att_trans::skewSymmetric(current_direction_l_);

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 6, 7,
                        Eigen::RowMajor>> j(jacobians[0]);
                    j = sqrt_information_ * J_cur;
                }
                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 6, 7,
                        Eigen::RowMajor>> j(jacobians[1]);
                    j = sqrt_information_ * J_src;
                }
                if (jacobians[2])
                {
                    Eigen::Map<Eigen::Matrix<double, 6, 7,
                        Eigen::RowMajor>> j(jacobians[2]);
                    j = sqrt_information_ * J_ext;
                }
                return true;
            }

        private:
            Eigen::Vector3d current_centroid_l_;
            Eigen::Vector3d current_direction_l_;
            Eigen::Vector3d reference_centroid_s_;
            Eigen::Vector3d reference_direction_s_;
            Eigen::Matrix<double, 6, 6> sqrt_information_;
            bool lateral_only_ = true;
        };

    }
}

#endif
