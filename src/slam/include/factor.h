#ifndef FACTOR_H
#define FACTOR_H
#include "utility.h"
#include "integration_base.h"
#include "ceres/ceres.h"
#include <ceres/rotation.h>

namespace slam_czc
{

    // 在单位四元数附近也保持正确的一阶导数，供所有旋转残差共用。
    template <typename T>
    Eigen::Matrix<T, 3, 1> rotationVector(const Eigen::Quaternion<T> &q)
    {
        const T wxyz[] = {q.w(), q.x(), q.y(), q.z()};
        Eigen::Matrix<T, 3, 1> result;
        ceres::QuaternionToAngleAxis(wxyz, result.data());
        return result;
    }

    struct IMUFactor
    {
        // 对协方差作 Cholesky 分解，用三角求解白化预积分残差。
        IMUFactor(std::shared_ptr<IntegrationBase> imu_pre,
                  const Eigen::Vector3d g)
            : imu_pre_(imu_pre), g_(g), dt_(imu_pre->sum_dt)
        {
            using Matrix15 = Eigen::Matrix<double, 15, 15>;
            Matrix15 cov = 0.5 * (imu_pre_->covariance + imu_pre_->covariance.transpose());
            // 极短的采样区间可能使位置和速度完全相关，保留一个数值噪声下限。
            cov.diagonal().array() += 1e-16;
            sqrt_info_ = cov.llt().matrixL().solve(Matrix15::Identity());
        }

        template <typename T>
        // last_q_, last_p_, last_v_,  last_bg_, last_ba_,current_q_, current_p_, current_v_,current_bg_, current_ba_
        bool operator()(const T *last_q_, const T *last_p_, const T *last_v_, const T *last_bg_, const T *last_ba_, const T *current_q_, const T *current_p_, const T *current_v_, const T *current_bg_, const T *current_ba_, T *residuals) const
        {
            Eigen::Map<const Eigen::Quaternion<T>> q_last(last_q_); // 虚数在前，实部在后
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> p_last(last_p_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> v_last(last_v_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> bg_last(last_bg_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> ba_last(last_ba_);
            Eigen::Map<const Eigen::Quaternion<T>> q_current(current_q_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> p_current(current_p_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> v_current(current_v_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> bg_current(current_bg_);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> ba_current(current_ba_);
            Eigen::Map<Eigen::Matrix<T, 15, 1>> residual(residuals);

            // 预积分的线性化点是上一帧的零偏。
            const Eigen::Matrix<T, 3, 1> delta_p = imu_pre_->getDeltaPosition(bg_last, ba_last);
            const Eigen::Matrix<T, 3, 1> delta_v = imu_pre_->getDeltaVelocity(bg_last, ba_last);
            const Eigen::Quaternion<T> delta_q = imu_pre_->getDeltaRotation(bg_last);
            Eigen::Matrix<T, 3, 3> R_last = q_last.toRotationMatrix().transpose();
            // 计算位置误差
            const Eigen::Matrix<T, 3, 1> ep = R_last * (p_current - p_last - v_last * dt_ - (g_ * dt_ * dt_ / 2).cast<T>()) - delta_p;
            residual.template block<3, 1>(0, 0) = ep;

            // 与预测 R_j = R_i ΔR 使用同一旋转方向。
            residual.template block<3, 1>(3, 0) = rotationVector(delta_q.conjugate() * q_last.conjugate() * q_current);

            // 计算速度误差
            const Eigen::Matrix<T, 3, 1> ev = R_last * (v_current - v_last - g_.cast<T>() * dt_) - delta_v;
            residual.template block<3, 1>(6, 0) = ev;

            // 计算加速度计偏差误差
            residual.template block<3, 1>(9, 0) = ba_current - ba_last;

            // 计算陀螺仪偏差误差
            residual.template block<3, 1>(12, 0) = bg_current - bg_last;

            // 应用信息矩阵
            residual = sqrt_info_.cast<T>() * residual;

            return true;
        }

        static ceres::CostFunction *Create(const std::shared_ptr<IntegrationBase> imu_pre,
                                           const Eigen::Vector3d g)
        {
            return (new ceres::AutoDiffCostFunction<
                    IMUFactor, 15, 4, 3, 3, 3, 3, 4, 3, 3, 3, 3>( // 第一个参数是CostFunction，第二个参数是残差的维数，第三个参数是参数块的维数，上一次旋转矩阵4维，平移3维，速度3维，零偏两个3维，这次的旋转4维、平移、速度3维、零偏两个3维
                new IMUFactor(imu_pre, g)));
        }

        std::shared_ptr<IntegrationBase> imu_pre_ = nullptr;
        Eigen::Vector3d g_;
        double dt_ = 0;
        Eigen::Matrix<double, 15, 15> sqrt_info_;
    };

    // 将上一轮保留下来的线性化残差施加到当前窗口的首帧。
    struct MargFactor
    {
        State reference;
        Eigen::Matrix<double, 15, 15> jacobian;
        Eigen::Matrix<double, 15, 1> error;

        // Ceres 的 Eigen 四元数使用左乘扰动，局部坐标等于旋转向量的一半。
        template <typename T>
        bool operator()(const T *p, const T *q, const T *v, const T *bg, const T *ba, T *residuals) const
        {
            using Vec3 = Eigen::Matrix<T, 3, 1>;
            Eigen::Matrix<T, 15, 1> dx;
            dx.template segment<3>(0) = Eigen::Map<const Vec3>(p) - reference.p_.cast<T>();
            Eigen::Quaternion<T> dq = Eigen::Map<const Eigen::Quaternion<T>>(q) * reference.q_.conjugate().cast<T>();
            dx.template segment<3>(3) = T(0.5) * rotationVector(dq);
            dx.template segment<3>(6) = Eigen::Map<const Vec3>(v) - reference.v_.cast<T>();
            dx.template segment<3>(9) = Eigen::Map<const Vec3>(bg) - reference.bg_.cast<T>();
            dx.template segment<3>(12) = Eigen::Map<const Vec3>(ba) - reference.ba_.cast<T>();
            Eigen::Map<Eigen::Matrix<T, 15, 1>> residual(residuals);
            residual = jacobian.cast<T>() * dx + error.cast<T>();
            return true;
        }

        // 自动求导同时处理四元数四个分量及其局部参数化。
        static ceres::CostFunction *Create(const State &state, const Eigen::MatrixXd &J, const Eigen::VectorXd &e)
        {
            return new ceres::AutoDiffCostFunction<MargFactor, 15, 3, 4, 3, 3, 3>(new MargFactor{state, J, e});
        }
    };

    // 比较实测地面法向和离地距离，直接观测俯仰、横滚和高度。
    struct GroundFactor
    {
        GroundPlane map_plane, measured;
        double normal_std, height_std;

        template <typename T>
        bool operator()(const T *q, const T *p, T *residuals) const
        {
            const Eigen::Map<const Eigen::Quaternion<T>> rotation(q);
            const Eigen::Map<const Eigen::Matrix<T, 3, 1>> position(p);
            Eigen::Map<Eigen::Matrix<T, 4, 1>> error(residuals);
            const auto normal = map_plane.normal().cast<T>();
            error.template head<3>() = (rotation * measured.normal().cast<T>() - normal) / T(normal_std);
            error[3] = (normal.dot(position) + T(map_plane.offset() - measured.offset())) / T(height_std);
            return true;
        }
    };

    struct PointCloudFactor
    {
        PointCloudFactor(const Eigen::Matrix4d &pc_pose, const Eigen::Matrix<double, 6, 6> &ndt_info)
        {
            ndt_info_ = Eigen::LLT<Eigen::Matrix<double, 6, 6>>(ndt_info).matrixL().transpose();
            // 提取平移部分
            ndt_p_ = pc_pose.block<3, 1>(0, 3);

            // 提取旋转部分为旋转矩阵
            Eigen::Matrix3d rotation_matrix = pc_pose.block<3, 3>(0, 0);

            // 将旋转矩阵转换为四元数
            ndt_q_ = Eigen::Quaterniond(rotation_matrix).normalized();
        }

        template <typename T>
        bool operator()(const T *q, const T *p, T *residuals) const
        {
            Eigen::Map<const Eigen::Quaternion<T>> q_current(q);
            Eigen::Map<const Eigen::Matrix<T, 3, 1>> p_current(p);
            Eigen::Map<Eigen::Matrix<T, 6, 1>> residual(residuals);

            // 计算旋转误差
            residual.template head<3>() = rotationVector(ndt_q_.conjugate().cast<T>() * q_current);

            // 计算位置误差
            residual.template block<3, 1>(3, 0) = p_current - ndt_p_.cast<T>();

            // 应用信息矩阵
            residual = ndt_info_.cast<T>() * residual;

            return true;
        }

        static ceres::CostFunction *Create(const Eigen::Matrix4d &pc_pose, Eigen::Matrix<double, 6, 6> ndt_info)
        {
            return (new ceres::AutoDiffCostFunction<
                    PointCloudFactor, 6, 4, 3>(new PointCloudFactor(pc_pose, ndt_info)));
        }

        // Eigen::Matrix4f pc_pose_;
        Eigen::Matrix<double, 6, 6> ndt_info_;
        Eigen::Quaterniond ndt_q_;
        Eigen::Vector3d ndt_p_;
    };
};

#endif