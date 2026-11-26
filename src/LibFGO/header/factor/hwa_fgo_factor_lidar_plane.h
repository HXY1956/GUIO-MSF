#ifndef HWA_FGO_FACTOR_LIDAR_PLANE_H
#define HWA_FGO_FACTOR_LIDAR_PLANE_H

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include <iomanip>
#include <iostream>
#include "hwa_base_posetrans.h"

using namespace hwa_base;

namespace hwa_fgo
{
    /**
     * @brief Runtime switch for the verbose lidar diagnostics.
     *
     * It is driven by <lidar><lidar_debug>, which lidarprocesser reads
     * once at construction.  With it off the point-to-plane and
     * point-to-line factors stay silent, so neither a Ceres iteration
     * nor the marginalization pass (which re-evaluates every factor)
     * drowns the console.
     */
    inline bool& lidar_debug_enabled()
    {
        static bool enabled = false;
        return enabled;
    }

    /**
     * @brief Point-to-plane lidar factor attached to a sliding-window node.
     *
     * State convention (identical to the visual / UWB factors):
     *   parameters[0] = _para_pose[node] = [P_ecef(3), q_ecef_body(4)]
     *   parameters[1] = lidar extrinsic  = [t_body_lidar(3), q_body_lidar(4)]
     *
     * The extrinsic maps a point from the lidar frame into the body (IMU)
     * frame:
     *   p_body = R_bl * p_lidar + t_bl
     * which matches the project convention where <R_lidar_imu> is the rotation
     * from the lidar frame to the IMU body frame (R_bl = R_lidar_imu) and
     * <t_lidar_imu> is the lidar origin expressed in the body frame.
     *
     * Measurement:  the surf (planar) feature point, already motion
     * compensated to the node epoch, is expressed in the *lidar* frame.
     * The map plane is given in ECEF:
     *
     *   p_body = R_bl * p_lidar + t_bl
     *   p_w    = R_eb * p_body + P
     *   r      = n_w^T * p_w - d_w
     *
     * Jacobians (analytic, no autodiff)
     * --------------------------------
     * The local parameterization perturbs the pose as
     *   q <- q * deltaQ(dtheta)  =>  delta(R p) = -R * skew(p) * dtheta
     * so with a = n_w^T * R_eb  (1x3):
     *
     *   dr/dP     = n_w^T
     *   dr/dtheta = -a * R_eb * skew(p_body)
     *   dr/dt_bl  = a
     *   dr/dtheta_bl = -a * R_eb * R_bl * skew(p_lidar)
     *
     * The quaternion column (index 6) of every pose block is left zero, which
     * is what PoseLocalParameterization and the marginalization code expect.
     */
    class LidarPlaneFactor : public ceres::SizedCostFunction<1, 7, 7>
    {
    public:
        LidarPlaneFactor(const Eigen::Vector3d& p_lidar,
                         const Eigen::Vector3d& n_w,
                         double d_w,
                         double sqrt_weight)
            : p_l_(p_lidar), n_w_(n_w), d_w_(d_w), w_(sqrt_weight) {}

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

            residuals[0] = w_ * (n_w_.dot(p_w) - d_w_);

            //if (lidar_debug_enabled())
            //{
            //    const double dist = n_w_.dot(p_w) - d_w_;
            //    std::cout << "\n========== PlaneFactor::Evaluate ==========\n";
            //    std::cout << std::fixed << std::setprecision(6);
            //    std::cout << "[params[0] Pose]\n";
            //    std::cout << "  P    = " << P.transpose() << "\n";
            //    std::cout << "  Q    = " << Q.coeffs().transpose() << "  (x,y,z,w)\n";
            //    std::cout << "  R_eb =\n" << R_eb << "\n";
            //    std::cout << "[params[1] Extrinsic]\n";
            //    std::cout << "  t_bl = " << t_bl.transpose() << "\n";
            //    std::cout << "  Q_bl = " << Q_bl.coeffs().transpose() << "  (x,y,z,w)\n";
            //    std::cout << "  R_bl =\n" << R_bl << "\n";
            //    std::cout << "[Intermediate]\n";
            //    std::cout << "  p_l_ = " << p_l_.transpose() << "\n";
            //    std::cout << "  p_b  = " << p_b.transpose() << "\n";
            //    std::cout << "  p_w  = " << p_w.transpose() << "\n";
            //    std::cout << "[Plane]\n";
            //    std::cout << "  n_w_ = " << n_w_.transpose() << "\n";
            //    std::cout << "  d_w_ = " << d_w_ << "\n";
            //    std::cout << "  w_   = " << w_ << "\n";
            //    std::cout << "[Residual]\n";
            //    std::cout << "  n_w.p_w - d_w = " << dist << "\n";
            //    std::cout << "  residuals[0]  = " << residuals[0] << "\n";
            //}

            if (jacobians)
            {
                const Eigen::RowVector3d a = n_w_.transpose() * R_eb;
                //if (lidar_debug_enabled())
                //{
                //    std::cout << "[Jacobian Aux]\n";
                //    std::cout << "  a = n_w^T * R_eb = " << a << "\n";
                //}

                if (jacobians[0])
                {
                    Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>>
                        j_pose(jacobians[0]);
                    j_pose.setZero();
                    j_pose.block<1, 3>(0, 0) = w_ * n_w_.transpose();
                    j_pose.block<1, 3>(0, 3) =
                        -w_ * a * base_att_trans::skewSymmetric(p_b);

                    //if (lidar_debug_enabled())
                    //    std::cout << "  j_pose (1x7) = " << j_pose << "\n";
                }

                if (jacobians[1])
                {
                    Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>>
                        j_ex(jacobians[1]);
                    j_ex.setZero();
                    j_ex.block<1, 3>(0, 0) = w_ * a;
                    j_ex.block<1, 3>(0, 3) =
                        -w_ * a * R_bl * base_att_trans::skewSymmetric(p_l_);

                    //if (lidar_debug_enabled())
                    //    std::cout << "  j_ex   (1x7) = " << j_ex << "\n";
                }
            }
            //if (lidar_debug_enabled())
            //    std::cout << "===========================================\n";

            return true;
        }

        Eigen::Vector3d p_l_;   ///< surf point in the reference lidar frame
        Eigen::Vector3d n_w_;   ///< plane normal in ECEF (unit)
        double d_w_;            ///< plane offset: n_w^T x = d_w
        double w_;              ///< sqrt information (1 / sigma)
    };

    inline ceres::CostFunction* CreateLidarPlaneFactor(
        const Eigen::Vector3d& p_lidar, const Eigen::Vector3d& n_w, double d_w,
        double sqrt_weight)
    {
        return new LidarPlaneFactor(p_lidar, n_w, d_w, sqrt_weight);
    }
}

#endif
