#include "imu_init.h"

namespace slam_czc
{
    // 在最近十秒内寻找静止区间，让启动时短暂的碰撞能及时移出窗口。
    bool StaticIMUInit::addIMU(const IMU &imu)
    {
        if (init_success_)
            return true;
        init_imu_deque_.push_back(imu);
        while (init_imu_deque_.size() > 1 &&
               imu.timestamp_ - init_imu_deque_[1].timestamp_ >= options_.init_need_time_)
            init_imu_deque_.pop_front();
        if (imu.timestamp_ - init_imu_deque_.front().timestamp_ >= options_.init_need_time_ &&
            imu.timestamp_ - last_attempt_ >= 0.2)
        {
            last_attempt_ = imu.timestamp_;
            tryInit();
        }
        return init_success_;
    }

    // 根据静止比力和角速度估计重力方向、零偏及各轴的测量方差。
    bool StaticIMUInit::tryInit()
    {
        if (init_imu_deque_.size() < static_cast<std::size_t>(options_.init_imu_min_size_))
            return false;
        Eigen::Vector3d mean_gyro, mean_acce;
        computeMeanAndCov(init_imu_deque_, mean_gyro, cov_gyro_n_, [](const IMU &imu) { return imu.gyro_; });
        computeMeanAndCov(init_imu_deque_, mean_acce, cov_acce_n_, [](const IMU &imu) { return imu.acce_; });
        if (std::abs(mean_acce.norm() - options_.gravity_norm_) > 0.3 || mean_gyro.norm() > 0.05 ||
            cov_gyro_n_.norm() > options_.max_gyro_var_ || cov_acce_n_.norm() > options_.max_acce_var_)
        {
            ROS_WARN_THROTTLE(2.0, "等待 IMU 静止，当前加速度方差模为 %.4f", cov_acce_n_.norm());
            return false;
        }
        gravity_ = -mean_acce.normalized() * options_.gravity_norm_;
        init_bg_ = mean_gyro;
        init_ba_ = mean_acce + gravity_;
        sample_period_ = (init_imu_deque_.back().timestamp_ - init_imu_deque_.front().timestamp_) / (init_imu_deque_.size() - 1);
        init_success_ = true;
        return true;
    }
}
