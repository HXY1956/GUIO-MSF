#ifndef HWA_FGO_FACTOR_LIDAR_EDGE_H
#define HWA_FGO_FACTOR_LIDAR_EDGE_H

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include "hwa_base_posetrans.h"

using namespace hwa_base;

namespace hwa_fgo
{
    /**
     * @brief Point-to-line (corner) lidar factor attached to a window node.
     *
     * Same state convention as LidarPlaneFactor:
     *   parameters[0] = _para_pose[node] = [P_ecef(3), q_ecef_body(4)]
     *   parameters[1] = lidar extrinsic  = [t_body_lidar(3), q_body_lidar(4)]
     *
     * The map line is given in ECEF by two points A_w and B_w taken from the
     * local feature map.  Following LOAM's edge residual:
     *
     *   p_body = R_bl * p_lidar + t_bl
     *   p_w    = R_eb * p_body + P
     *   v      = A_w - B_w                     (line direction in ECEF)
     *   r      = ( (p_w - A_w) x v ) / |v|      (3-D, magnitude = distance)
     *
     * Jacobians (analytic, no autodiff)
     * --------------------------------
     *   dr/dp_w = -skew(v) / |v|
     * and with the pose perturbation convention
     *   delta(R p) = -R * skew(p) * dtheta :
     *
     *   dp_w/dP        = I
     *   dp_w/dtheta    = -R_eb * skew(p_body)
     *   dp_w/dt_bl     = R_eb
     *   dp_w/dtheta_bl = -R_eb * R_bl * skew(p_lidar)
     *
     * The quaternion column (index 6) of every pose block is left zero.
     */
    class LidarEdgeFactor : public ceres::SizedCostFunction<3, 7, 7>
    {
    public:
        LidarEdgeFactor(const Eigen::Vector3d& p_lidar,
                        const Eigen::Vector3d& A_w,
                        const Eigen::Vector3d& B_w,
                        double sqrt_weight)
            : p_l_(p_lidar), A_w_(A_w), B_w_(B_w), w_(sqrt_weight) {}

        virtual bool Evaluate(double const* const* parameters,
            double* residuals, double** jacobians) const override
        {
            Eigen::Vector3d P(parameters[0][0], parameters[0][1], parameters[0][2]);
            Eigen::Quaterniond Q(parameters[0][6], parameters[0][3],
                parameters[0][4], parameters[0][5]);
            Q.normalize();
            Eigen::Matrix3d R_eb = Q.toRotationMatrix();

            Eigen::Vector3d t_bl(parameters[1][0], parameters[1][1], parameters[1][2]);
            Eigen::Quaterniond Q_bl(parameters[1][6], parameters[1][3],
                parameters[1][4], parameters[1][5]);
            Q_bl.normalize();
            Eigen::Matrix3d R_bl = Q_bl.toRotationMatrix();

            const Eigen::Vector3d p_b = R_bl * p_l_ + t_bl;
            const Eigen::Vector3d p_w = R_eb * p_b + P;

            const Eigen::Vector3d v = A_w_ - B_w_;
            const double v_norm = v.norm();
            const Eigen::Vector3d v_hat =
                (v_norm > 1e-9) ? Eigen::Vector3d(v / v_norm) : Eigen::Vector3d::UnitZ();

            Eigen::Map<Eigen::Vector3d> residual(residuals);
            residual = w_ * ((p_w - A_w_).cross(v_hat));

            if (jacobians)
            {
                // dr/dp_w
                const Eigen::Matrix3d dr_dp = -base_att_trans::skewSymmetric(v_hat);

                // dp_w / d(state)
                const Eigen::Matrix3d dp_dtheta = -R_eb * base_att_trans::skewSymmetric(p_b);
                const Eigen::Matrix3d dp_dtheta_ex =
                    -R_eb * R_bl * base_att_trans::skewSymmetric(p_l_);

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>>
                        j_pose(jacobians[0]);
                    j_pose.setZero();

                    j_pose.block<3, 3>(0, 0) = w_ * dr_dp * Eigen::Matrix3d::Identity();
                    j_pose.block<3, 3>(0, 3) = w_ * dr_dp * dp_dtheta;
                }

                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>>
                        j_ex(jacobians[1]);
                    j_ex.setZero();

                    j_ex.block<3, 3>(0, 0) = w_ * dr_dp * R_eb;
                    j_ex.block<3, 3>(0, 3) = w_ * dr_dp * dp_dtheta_ex;
                }
            }

            return true;
        }

        Eigen::Vector3d p_l_;   ///< corner point in the reference lidar frame
        Eigen::Vector3d A_w_;   ///< first map line point (ECEF)
        Eigen::Vector3d B_w_;   ///< second map line point (ECEF)
        double w_;              ///< sqrt information (1 / sigma)
    };

    inline ceres::CostFunction* CreateLidarEdgeFactor(
        const Eigen::Vector3d& p_lidar, const Eigen::Vector3d& A_w,
        const Eigen::Vector3d& B_w, double sqrt_weight)
    {
        return new LidarEdgeFactor(p_lidar, A_w, B_w, sqrt_weight);
    }
}

#endif
