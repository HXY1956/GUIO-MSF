// Standalone numerical check of the analytic Jacobians of
// LidarPlaneFactor / LidarEdgeFactor.  Not part of the build.
#include <cmath>
#include <cstdio>

#include <Eigen/Eigen>

#include "hwa_fgo_factor_lidar_plane.h"
#include "hwa_fgo_factor_lidar_edge.h"

using namespace Eigen;
using namespace hwa_base;

// Same manifold as PoseLocalParameterization::Plus.
static void plusPose(const double* x, const Vector3d& dp, const Vector3d& dth,
                     double* out)
{
    out[0] = x[0] + dp.x();
    out[1] = x[1] + dp.y();
    out[2] = x[2] + dp.z();
    Quaterniond q(x[6], x[3], x[4], x[5]);
    Quaterniond dq = base_att_trans::deltaQ(dth);
    q = (q * dq).normalized();
    out[3] = q.x();
    out[4] = q.y();
    out[5] = q.z();
    out[6] = q.w();
}

template <typename Factor, int NR>
static double checkFactor(Factor& factor, const char* name)
{
    double pose[7];
    double ext[7];

    const Vector3d P = g_P;
    const Quaterniond Q = g_Q;
    const Vector3d t_bl = g_t_bl;
    const Quaterniond q_bl = g_q_bl;

    pose[0] = P.x(); pose[1] = P.y(); pose[2] = P.z();
    pose[3] = Q.x(); pose[4] = Q.y(); pose[5] = Q.z(); pose[6] = Q.w();
    ext[0] = t_bl.x(); ext[1] = t_bl.y(); ext[2] = t_bl.z();
    ext[3] = q_bl.x(); ext[4] = q_bl.y(); ext[5] = q_bl.z(); ext[6] = q_bl.w();

    double* params[2] = { pose, ext };

    Eigen::Matrix<double, NR, 7, Eigen::RowMajor> Ja_pose, Ja_ext;
    double* jac[2] = { Ja_pose.data(), Ja_ext.data() };
    double res[NR];
    factor.Evaluate(params, res, jac);

    Eigen::Matrix<double, NR, 7, Eigen::RowMajor> Jn_pose, Jn_ext;
    const double eps = 1e-6;

    for (int c = 0; c < 6; c++)
    {
        double p1[7], p2[7];
        Vector3d dp = Vector3d::Zero(), dth = Vector3d::Zero();
        if (c < 3) dp(c) = eps; else dth(c - 3) = eps;
        plusPose(pose, dp, dth, p1);
        plusPose(pose, -dp, -dth, p2);

        double* q1[2] = { p1, ext };
        double* q2[2] = { p2, ext };
        double r1[NR], r2[NR];
        factor.Evaluate(q1, r1, nullptr);
        factor.Evaluate(q2, r2, nullptr);
        for (int r = 0; r < NR; r++)
            Jn_pose(r, c) = (r1[r] - r2[r]) / (2.0 * eps);

        double e1[7], e2[7];
        Vector3d dte = Vector3d::Zero(), dthe = Vector3d::Zero();
        if (c < 3) dte(c) = eps; else dthe(c - 3) = eps;
        plusPose(ext, dte, dthe, e1);
        plusPose(ext, -dte, -dthe, e2);
        double* s1[2] = { pose, e1 };
        double* s2[2] = { pose, e2 };
        factor.Evaluate(s1, r1, nullptr);
        factor.Evaluate(s2, r2, nullptr);
        for (int r = 0; r < NR; r++)
            Jn_ext(r, c) = (r1[r] - r2[r]) / (2.0 * eps);
    }

    double max_err = 0.0, scale = 0.0;
    for (int r = 0; r < NR; r++)
        for (int c = 0; c < 6; c++)
        {
            max_err = std::max(max_err, std::fabs(Ja_pose(r, c) - Jn_pose(r, c)));
            max_err = std::max(max_err, std::fabs(Ja_ext(r, c) - Jn_ext(r, c)));
            scale = std::max(scale, std::fabs(Jn_pose(r, c)));
            scale = std::max(scale, std::fabs(Jn_ext(r, c)));
        }

    printf("%-18s residual =", name);
    for (int r = 0; r < NR; r++) printf(" % .6f", res[r]);
    printf("\n  max |J_analytic - J_numeric| = %.3e   (scale %.3e)\n",
           max_err, scale);

    // also report the jacobian of the quaternion column (must be zero)
    printf("\n");
    return max_err;
}

// Nominal pose / extrinsic shared with the factor check.
static Vector3d g_P(1200.5, -4300.25, 4100.75);
static Quaterniond g_Q(AngleAxisd(0.7, Vector3d(0.2, -0.5, 0.84).normalized()));
static Vector3d g_t_bl(0.12, -0.34, 0.56);
static Quaterniond g_q_bl(AngleAxisd(-0.9, Vector3d(0.6, 0.3, -0.74).normalized()));

int main()
{
    // Nominal world position of the measured point.
    const Vector3d p_l(4.12, -1.37, 0.62);
    const Vector3d p_w0 =
        g_Q * (g_q_bl * p_l + g_t_bl) + g_P;

    // Plane through (almost) the point: 5 cm off-plane.
    const Vector3d n_w = Vector3d(0.32, 0.81, -0.49).normalized();
    const double d_w = n_w.dot(p_w0) + 0.05;

    // Line through (almost) the point: 2 cm lateral offset.
    const Vector3d dir = Vector3d(0.5, -0.6, 0.62).normalized();
    const Vector3d perp = dir.cross(Vector3d(0.1, 0.9, 0.2)).normalized();
    const Vector3d A_w = p_w0 + 0.30 * dir + 0.02 * perp;
    const Vector3d B_w = p_w0 - 0.30 * dir + 0.02 * perp;

    const double w = 20.0;

    printf("plane: n.p_w - d = %.6f m (raw %.4f)\n",
           n_w.dot(p_w0) - d_w, n_w.dot(p_w0) - d_w);
    printf("line : distance    = %.6f m\n",
           ((p_w0 - A_w).cross((A_w - B_w).normalized())).norm());

    hwa_fgo::LidarPlaneFactor plane(p_l, n_w, d_w, w);
    hwa_fgo::LidarEdgeFactor edge(p_l, A_w, B_w, w);

    const double e1 = checkFactor<hwa_fgo::LidarPlaneFactor, 1>(plane, "LidarPlaneFactor");
    const double e2 = checkFactor<hwa_fgo::LidarEdgeFactor, 3>(edge, "LidarEdgeFactor");

    printf("SUMMARY plane=%.3e edge=%.3e -> %s\n", e1, e2,
           (e1 < 1e-4 && e2 < 1e-4) ? "PASS" : "FAIL");
    return (e1 < 1e-4 && e2 < 1e-4) ? 0 : 1;
}
