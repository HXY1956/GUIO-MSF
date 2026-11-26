#ifndef hwa_fgo_factor_extrinsic_prior_h
#define hwa_fgo_factor_extrinsic_prior_h

// ============================================================================
// Camera-IMU extrinsic prior.
//
// With <estimate_extrinsic>true</estimate_extrinsic> the FGO sliding window
// optimised the parameter block _para_ex_pose[0] as a COMPLETELY free 6-DoF
// block: the two configuration keys that describe how well that extrinsic is
// known
//     <initial_extrinsic_rotation_cov>     [deg^2]
//     <initial_extrinsic_translation_cov>  [m^2]
// were only ever read by LibMSF (hwa_msf_insprocesser.cpp / hwa_msf_visprocesser.cpp)
// and the Qt worker, never by LibFGO.
//
// A ~10 key frame window carries almost no information about that block (it is
// strongly correlated with the poses and with the unbounded inverse depths), so
// the free extrinsic walked far away from the calibration it was initialised
// with and silently absorbed the visual residuals.  Measured on the NTU data
// set (relwithdebinfo, 2026-09-23): dR grew 0.29 deg -> 1.81 deg and |dt| grew
// 168 mm -> 662 mm, while the configured baseline is only |t_cam0_imu| = 126 mm.
//
// This factor is a plain Gaussian prior anchored at the configured extrinsic,
// so it only *bounds* the drift; the visual factors still refine the extrinsic
// inside that bound.  Give a covariance a very small value to pin that
// direction, or use <estimate_extrinsic>false</estimate_extrinsic> to fix the
// whole extrinsic (both are XML-only changes).
//
// Residual layout (6):
//     [ 2*(q0^-1 * q).vec() / sigma_rot  (3) ,  (t - t0) / sigma_t  (3) ]
// The rotation part uses the same right-perturbation convention as
// PoseLocalParameterization (q <- q * deltaQ), for which 2*vec is the tangent
// space error.  No robust loss is applied to a prior.
// ============================================================================

#include <ceres/ceres.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace hwa_fgo
{
    struct ExtrinsicPriorCost
    {
        ExtrinsicPriorCost(const Eigen::Quaterniond& q0, const Eigen::Vector3d& t0,
            const Eigen::Vector3d& sigma_rot, const Eigen::Vector3d& sigma_t)
            : q0_(q0.normalized()), t0_(t0), sigma_rot_(sigma_rot), sigma_t_(sigma_t)
        {
        }

        template <typename T>
        bool operator()(const T* const ex, T* residual) const
        {
            // The parameter block layout is [x y z qx qy qz qw]
            // (same order as ProjectionFactor::Evaluate).
            const Eigen::Quaternion<T> q(ex[6], ex[3], ex[4], ex[5]);
            const Eigen::Quaternion<T> q0(T(q0_.w()), T(q0_.x()), T(q0_.y()), T(q0_.z()));

            // Right-perturbation error q = q0 * delta, so dq = q0^-1 * q is
            // the tangent error; 2 * vec(dq) is the small-angle rotation
            // vector (same form as ReloPosePrior in
            // hwa_fgo_visprocesser.cpp, which uses the same
            // PoseLocalParameterization convention).
            const Eigen::Quaternion<T> dq = q0.conjugate() * q;

            residual[0] = T(2.0) * dq.x() / T(sigma_rot_(0));
            residual[1] = T(2.0) * dq.y() / T(sigma_rot_(1));
            residual[2] = T(2.0) * dq.z() / T(sigma_rot_(2));

            residual[3] = (ex[0] - T(t0_(0))) / T(sigma_t_(0));
            residual[4] = (ex[1] - T(t0_(1))) / T(sigma_t_(1));
            residual[5] = (ex[2] - T(t0_(2))) / T(sigma_t_(2));

            return true;
        }

        Eigen::Quaterniond q0_;
        Eigen::Vector3d t0_;
        Eigen::Vector3d sigma_rot_;   ///< 1-sigma, radians
        Eigen::Vector3d sigma_t_;     ///< 1-sigma, metres
    };
}

#endif
