#ifndef HWA_FGO_FACTOR_UWB_RANGE_H
#define HWA_FGO_FACTOR_UWB_RANGE_H

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include "hwa_base_posetrans.h"

using namespace hwa_base;

namespace hwa_fgo
{
    /**
     * @brief UWB absolute range factor attached to a camera-keyframe node.
     *
     * The sliding-window pose block stores [x,y,z,qx,qy,qz,qw] of the IMU
     * body frame expressed in ECEF; the speed block stores the ECEF velocity
     * in its first three components (same convention as _para_speed_bias).
     *
     * A UWB measurement taken at t_meas is referred back to the keyframe
     * state at t_kf:
     *     dt = t_meas - t_kf   (<= 0)
     *     p_uwb(t_meas) = P_kf + V_kf * dt + R_kf * lever
     *
     * When dt == 0 the range was interpolated to the keyframe time and the
     * velocity term is zero.  The residual is one-dimensional:
     *     r = w * (||p_uwb(t_meas) - anchor_ecef|| - range_meas)
     *
     * The rotation Jacobian follows the project's local-manifold convention:
     * it is written into columns 3..5 (the quaternion column 6 is left zero),
     * which matches PoseLocalParameterization and the marginalization code.
     */
    class UwbRangeFactor : public ceres::SizedCostFunction<1, 7>
    {
    public:
        UwbRangeFactor(const Eigen::Vector3d& anchor_ecef,
                       const Eigen::Vector3d& anchor_vel,
                       double range_meas,
                       const Eigen::Vector3d& lever,
                       double dt,
                       double sqrt_weight)
            : anchor_(anchor_ecef),
              _V(anchor_vel),
              range_(range_meas),
              lever_(lever),
              dt_(dt),
              w_(sqrt_weight) {}

        virtual bool Evaluate(double const* const* parameters,
            double* residuals,
            double** jacobians) const override
        {
            Eigen::Vector3d P(
                parameters[0][0],
                parameters[0][1],
                parameters[0][2]);

            Eigen::Quaterniond Q(
                parameters[0][6],
                parameters[0][3],
                parameters[0][4],
                parameters[0][5]);

            const double q_norm_before = Q.norm();

            Q.normalize();

            Eigen::Matrix3d R = Q.toRotationMatrix();

            Eigen::Vector3d p_vel = _V * dt_;
            Eigen::Vector3d p_lever = R * lever_;

            Eigen::Vector3d p_tag =
                P + p_vel + p_lever;

            Eigen::Vector3d e = p_tag - anchor_;

            double dist = e.norm();

            Eigen::Vector3d e_unit = Eigen::Vector3d::Zero();

            if (dist < 1e-12)
            {
                e.setZero();
            }
            else
            {
                e_unit = e / dist;
            }

            const double raw_residual = dist - range_;

            residuals[0] = w_ * raw_residual;

            Eigen::Vector3d jp = w_ * e_unit;

            Eigen::Matrix3d dRlever =
                R * base_att_trans::skewSymmetric(lever_);

            Eigen::Vector3d jr =
                -w_ * dRlever.transpose() * e_unit;

            if (jacobians)
            {
                if (jacobians[0])
                {
                    Eigen::Map<
                        Eigen::Matrix<double, 1, 7, Eigen::RowMajor>>
                        jpose(jacobians[0]);

                    jpose.setZero();

                    jpose(0, 0) = jp.x();
                    jpose(0, 1) = jp.y();
                    jpose(0, 2) = jp.z();

                    jpose(0, 3) = jr.x();
                    jpose(0, 4) = jr.y();
                    jpose(0, 5) = jr.z();
                }
            }

            // ============================================================
            // Debug information
            // ============================================================
            //std::cout << std::fixed << std::setprecision(6);

            //std::cout
            //    << "\n"
            //    << "==================== UWB FACTOR ====================\n";

            //std::cout
            //    << "[Pose]\n"
            //    << "  P              : " << P.transpose() << "\n"
            //    << "  Q(x,y,z,w)     : "
            //    << Q.x() << " "
            //    << Q.y() << " "
            //    << Q.z() << " "
            //    << Q.w() << "\n"
            //    << "  |Q| before     : " << q_norm_before << "\n";

            //std::cout
            //    << "\n[Velocity]\n"
            //    << "  dt             : " << dt_ << "\n"
            //    << "  V              : " << _V.transpose() << "\n"
            //    << "  V * dt         : " << p_vel.transpose() << "\n";

            //std::cout
            //    << "\n[Lever]\n"
            //    << "  lever          : " << lever_.transpose() << "\n"
            //    << "  R * lever      : " << p_lever.transpose() << "\n";

            //std::cout
            //    << "\n[Position]\n"
            //    << "  P_tag          : " << p_tag.transpose() << "\n"
            //    << "  Anchor         : " << anchor_.transpose() << "\n"
            //    << "  P_tag-anchor   : " << e.transpose() << "\n"
            //    << "  Unit direction : " << e_unit.transpose() << "\n";

            //std::cout
            //    << "\n[Range]\n"
            //    << "  predicted      : " << dist << " m\n"
            //    << "  measured       : " << range_ << " m\n"
            //    << "  raw residual   : " << raw_residual << " m\n"
            //    << "  weight         : " << w_ << "\n"
            //    << "  weighted res   : " << residuals[0] << "\n";

            //std::cout
            //    << "\n[Jacobian]\n"
            //    << "  J_position     : " << jp.transpose() << "\n"
            //    << "  J_rotation     : " << jr.transpose() << "\n";

            //if (jacobians && jacobians[0])
            //{
            //    Eigen::Map<
            //        const Eigen::Matrix<double, 1, 7, Eigen::RowMajor>>
            //        J(jacobians[0]);

            //    std::cout
            //        << "  J_pose         : " << J << "\n";
            //}

            // ============================================================
            // Numerical sanity check
            // ============================================================
            //if (!P.allFinite())
            //    std::cout << "!!! WARNING: P contains NaN/Inf !!!\n";

            //if (!Q.coeffs().allFinite())
            //    std::cout << "!!! WARNING: Q contains NaN/Inf !!!\n";

            //if (!_V.allFinite())
            //    std::cout << "!!! WARNING: V contains NaN/Inf !!!\n";

            //if (!p_tag.allFinite())
            //    std::cout << "!!! WARNING: P_tag contains NaN/Inf !!!\n";

            //if (!std::isfinite(dist))
            //    std::cout << "!!! WARNING: distance is NaN/Inf !!!\n";

            //if (!std::isfinite(residuals[0]))
            //    std::cout << "!!! WARNING: residual is NaN/Inf !!!\n";

            //if (!jp.allFinite() || !jr.allFinite())
            //    std::cout << "!!! WARNING: Jacobian contains NaN/Inf !!!\n";

            //std::cout
            //    << "=====================================================\n";

            return true;
        }

        Eigen::Vector3d anchor_;
        Eigen::Vector3d _V;
        double range_;
        Eigen::Vector3d lever_;
        double dt_;
        double w_;
    };

    inline ceres::CostFunction* CreateUwbRangeFactor(const Eigen::Vector3d& anchor_ecef,
                                                     const Eigen::Vector3d& anchor_vel,
                                                     double range_meas,
                                                     const Eigen::Vector3d& lever,
                                                     double dt,
                                                     double sqrt_weight)
    {
        return new UwbRangeFactor(anchor_ecef, anchor_vel, range_meas, lever, dt, sqrt_weight);
    }
}

#endif
