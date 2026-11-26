#include "hwa_fgo_factor_feature_projection_right.h"
#include <iostream>

Eigen::Matrix2d ProjectionRightFactor::sqrt_info;
double ProjectionRightFactor::sum_t;

ProjectionRightFactor::ProjectionRightFactor(const Eigen::Vector3d& _pts_i,
    const Eigen::Vector3d& _pts_j_right) : pts_i(_pts_i), pts_j_right(_pts_j_right)
{
}

bool ProjectionRightFactor::Evaluate(double const* const* parameters, double* residuals, double** jacobians) const
{
    // parameters[0] : pose of the anchor frame i   [p(3), q(x,y,z,w)(4)]  (body -> ECEF)
    // parameters[1] : pose of the target frame j   [p(3), q(x,y,z,w)(4)]
    // parameters[2] : extrinsic of cam0            [tic0(3), qic0(4)]   (cam0 -> body)
    // parameters[3] : extrinsic of cam1            [tic1(3), qic1(4)]   (cam1 -> body)
    // parameters[4] : inverse depth of the feature (along the cam0 ray of frame i)
    Eigen::Vector3d Pi(parameters[0][0], parameters[0][1], parameters[0][2]);
    Eigen::Quaterniond Qi(parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]);

    Eigen::Vector3d Pj(parameters[1][0], parameters[1][1], parameters[1][2]);
    Eigen::Quaterniond Qj(parameters[1][6], parameters[1][3], parameters[1][4], parameters[1][5]);

    Eigen::Vector3d tic(parameters[2][0], parameters[2][1], parameters[2][2]);
    Eigen::Quaterniond qic(parameters[2][6], parameters[2][3], parameters[2][4], parameters[2][5]);

    Eigen::Vector3d tic2(parameters[3][0], parameters[3][1], parameters[3][2]);
    Eigen::Quaterniond qic2(parameters[3][6], parameters[3][3], parameters[3][4], parameters[3][5]);

    const double inv_dep_i = parameters[4][0];

    // landmark built in the LEFT camera of the anchor frame, then moved to the
    // RIGHT camera of the target frame (identical to VINS-Fusion's
    // ProjectionTwoFrameTwoCamFactor without the td terms)
    Eigen::Vector3d pts_camera_i = pts_i / inv_dep_i;
    Eigen::Vector3d pts_imu_i = qic * pts_camera_i + tic;
    Eigen::Vector3d pts_w = Qi * pts_imu_i + Pi;
    Eigen::Vector3d pts_imu_j = Qj.inverse() * (pts_w - Pj);
    Eigen::Vector3d pts_camera_j = qic2.inverse() * (pts_imu_j - tic2);

    const double dep_j = pts_camera_j.z();
    Eigen::Map<Eigen::Vector2d> residual(residuals);
    residual = (pts_camera_j / dep_j).head<2>() - pts_j_right.head<2>();
    residual = sqrt_info * residual;

    if (jacobians)
    {
        Eigen::Matrix3d Ri = Qi.toRotationMatrix();
        Eigen::Matrix3d Rj = Qj.toRotationMatrix();
        Eigen::Matrix3d ric = qic.toRotationMatrix();
        Eigen::Matrix3d ric2 = qic2.toRotationMatrix();

        Eigen::Matrix<double, 2, 3> reduce(2, 3);
        reduce << 1. / dep_j, 0, -pts_camera_j(0) / (dep_j * dep_j),
            0, 1. / dep_j, -pts_camera_j(1) / (dep_j * dep_j);
        reduce = sqrt_info * reduce;

        if (jacobians[0])
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_pose_i(jacobians[0]);

            Eigen::Matrix<double, 3, 6> jaco_i;
            jaco_i.leftCols<3>() = ric2.transpose() * Rj.transpose();
            jaco_i.rightCols<3>() = ric2.transpose() * Rj.transpose() * Ri *
                -base_att_trans::skewSymmetric(pts_imu_i);

            jacobian_pose_i.leftCols<6>() = reduce * jaco_i;
            jacobian_pose_i.rightCols<1>().setZero();
        }

        if (jacobians[1])
        {
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_pose_j(jacobians[1]);

            Eigen::Matrix<double, 3, 6> jaco_j;
            jaco_j.leftCols<3>() = ric2.transpose() * -Rj.transpose();
            jaco_j.rightCols<3>() = ric2.transpose() * base_att_trans::skewSymmetric(pts_imu_j);

            jacobian_pose_j.leftCols<6>() = reduce * jaco_j;
            jacobian_pose_j.rightCols<1>().setZero();
        }

        if (jacobians[2])
        {
            // extrinsic of cam0: only the landmark construction depends on it
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_ex_pose(jacobians[2]);

            Eigen::Matrix<double, 3, 6> jaco_ex;
            jaco_ex.leftCols<3>() = ric2.transpose() * Rj.transpose() * Ri;
            jaco_ex.rightCols<3>() = ric2.transpose() * Rj.transpose() * Ri * ric *
                -base_att_trans::skewSymmetric(pts_camera_i);

            jacobian_ex_pose.leftCols<6>() = reduce * jaco_ex;
            jacobian_ex_pose.rightCols<1>().setZero();
        }

        if (jacobians[3])
        {
            // extrinsic of cam1: only the target projection depends on it
            Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jacobian_ex_pose1(jacobians[3]);

            Eigen::Matrix<double, 3, 6> jaco_ex;
            jaco_ex.leftCols<3>() = -ric2.transpose();
            jaco_ex.rightCols<3>() = base_att_trans::skewSymmetric(pts_camera_j);

            jacobian_ex_pose1.leftCols<6>() = reduce * jaco_ex;
            jacobian_ex_pose1.rightCols<1>().setZero();
        }

        if (jacobians[4])
        {
            Eigen::Map<Eigen::Vector2d> jacobian_feature(jacobians[4]);
            jacobian_feature = reduce * ric2.transpose() * Rj.transpose() * Ri * ric * pts_i *
                -1.0 / (inv_dep_i * inv_dep_i);
        }
    }

    return true;
}

void ProjectionRightFactor::check(double** parameters)
{
    // central-difference verification of the analytic Jacobians; mirrors the
    // numeric check of the other projection factors in this project.
    double residual[2];
    double* jac[5];
    for (int i = 0; i < 5; i++)
        jac[i] = new double[2 * (i == 4 ? 1 : 7)];
    Evaluate(parameters, residual, jac);

    const double eps = 1e-6;
    Eigen::Matrix<double, 2, 26> num_jacobian;
    const Eigen::Vector2d res0(residual[0], residual[1]);

    for (int k = 0; k < 26; k++)
    {
        double pi[7], pj[7], ex[7], ex2[7], fd[1];
        for (int i = 0; i < 7; i++) { pi[i] = parameters[0][i]; pj[i] = parameters[1][i]; }
        for (int i = 0; i < 7; i++) { ex[i] = parameters[2][i]; ex2[i] = parameters[3][i]; }
        fd[0] = parameters[4][0];

        const int a = k / 3, b = k % 3;
        const Eigen::Vector3d delta = Eigen::Vector3d(b == 0, b == 1, b == 2) * eps;

        if (a == 0)
            for (int i = 0; i < 3; i++) pi[i] += delta(i);
        else if (a == 1) {
            Eigen::Quaterniond q(pi[6], pi[3], pi[4], pi[5]);
            q = (q * base_att_trans::deltaQ(delta)).normalized();
            pi[3] = q.x(); pi[4] = q.y(); pi[5] = q.z(); pi[6] = q.w();
        }
        else if (a == 2)
            for (int i = 0; i < 3; i++) pj[i] += delta(i);
        else if (a == 3) {
            Eigen::Quaterniond q(pj[6], pj[3], pj[4], pj[5]);
            q = (q * base_att_trans::deltaQ(delta)).normalized();
            pj[3] = q.x(); pj[4] = q.y(); pj[5] = q.z(); pj[6] = q.w();
        }
        else if (a == 4)
            for (int i = 0; i < 3; i++) ex[i] += delta(i);
        else if (a == 5) {
            Eigen::Quaterniond q(ex[6], ex[3], ex[4], ex[5]);
            q = (q * base_att_trans::deltaQ(delta)).normalized();
            ex[3] = q.x(); ex[4] = q.y(); ex[5] = q.z(); ex[6] = q.w();
        }
        else if (a == 6)
            for (int i = 0; i < 3; i++) ex2[i] += delta(i);
        else if (a == 7) {
            Eigen::Quaterniond q(ex2[6], ex2[3], ex2[4], ex2[5]);
            q = (q * base_att_trans::deltaQ(delta)).normalized();
            ex2[3] = q.x(); ex2[4] = q.y(); ex2[5] = q.z(); ex2[6] = q.w();
        }
        else if (b == 0)
            fd[0] += delta.x();

        double* p[5] = { pi, pj, ex, ex2, fd };
        double rr[2];
        Evaluate(p, rr, nullptr);
        num_jacobian.col(k) = (Eigen::Vector2d(rr[0], rr[1]) - res0) / eps;
    }

    std::cout << "[ProjectionRight] analytic vs numeric Jacobian max error:" << std::endl;
    for (int blk = 0; blk < 5; blk++)
    {
        if (blk == 4)
        {
            Eigen::Map<Eigen::Vector2d> jan(jac[blk]);
            std::cout << "  block[4] (inverse depth) error="
                      << (jan - num_jacobian.col(24)).norm() << std::endl;
            continue;
        }
        const int col0 = blk * 6;
        Eigen::Map<Eigen::Matrix<double, 2, 7, Eigen::RowMajor>> jan(jac[blk]);
        const double e_tr = (jan.leftCols<3>() - num_jacobian.block<2, 3>(0, col0)).norm();
        const double e_rt = (jan.block<2, 3>(0, 3) - num_jacobian.block<2, 3>(0, col0 + 3)).norm();
        std::cout << "  block[" << blk << "] translation=" << e_tr
                  << " rotation=" << e_rt << std::endl;
    }

    for (int i = 0; i < 5; i++)
        delete[] jac[i];
}
