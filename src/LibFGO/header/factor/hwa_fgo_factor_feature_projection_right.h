#ifndef HWA_FGO_FEATURE_PROJECTION_RIGHT_FACTOR
#define HWA_FGO_FEATURE_PROJECTION_RIGHT_FACTOR

#include <ceres/ceres.h>
#include <ceres/rotation.h>
#include "hwa_base_posetrans.h"

using namespace hwa_base;

/**
 *@brief  Right camera (cam1) reprojection of a stereo feature.
 *
 * Equivalent of VINS-Fusion's ProjectionTwoFrameTwoCamFactor (the
 * `stereo == true` branch of Estimator::optimization()):
 *
 *   pts_camera_i = pts_i / inv_dep_i          // cam0 of the anchor frame i
 *   pts_body_i   = ric0 * pts_camera_i + tic0 // body <- cam0
 *   pts_world    = Ri * pts_body_i + Pi
 *   pts_body_j   = Rj^T (pts_world - Pj)
 *   pts_camera_j = ric1^T (pts_body_j - tic1) // cam1 of frame j
 *   residual     = (pts_camera_j / z).head<2>() - pts_j_right.head<2>()
 *
 * It is added IN ADDITION to the left-camera factor of the same frame pair, so
 * a stereo observation contributes one residual in each camera but the left
 * camera constraint is never duplicated (the left residual stays
 * ProjectionFactor / ProjectionTdFactor).
 *
 * The time-offset variant (VINS-Fusion's td terms, used when
 * <estimate_t>true</estimate_t>) is intentionally NOT implemented here; the
 * caller only installs this factor when the td state is fixed.
 */
class ProjectionRightFactor : public ceres::SizedCostFunction<2, 7, 7, 7, 7, 1>
{
public:
    ProjectionRightFactor(const Eigen::Vector3d& _pts_i, const Eigen::Vector3d& _pts_j_right);
    virtual bool Evaluate(double const* const* parameters, double* residuals, double** jacobians) const;
    void check(double** parameters);

    Eigen::Vector3d pts_i;          ///< LEFT (cam0) normalized observation of the anchor frame i
    Eigen::Vector3d pts_j_right;    ///< RIGHT (cam1) normalized observation of frame j
    static Eigen::Matrix2d sqrt_info;
    static double sum_t;
};

#endif
