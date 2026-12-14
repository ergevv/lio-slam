#ifndef UTILITY_H
#define UTILITY_H

#include <ros/ros.h>
#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <ceres/ceres.h>
#include <deque>
#include <memory>
#include <numeric>
#include <optional>
#include <string>
#include <vector>

namespace slam_czc
{

    /// IMU 读数
    struct IMU
    {
        IMU() = default;
        IMU(double t, const Eigen::Vector3d &gyro, const Eigen::Vector3d &acce) : timestamp_(t), gyro_(gyro), acce_(acce) {}

        double timestamp_ = 0.0;
        Eigen::Vector3d gyro_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d acce_ = Eigen::Vector3d::Zero();
    };

    using ImuPtr = std::shared_ptr<slam_czc::IMU>;

    ImuPtr convertToIMU(const sensor_msgs::Imu::ConstPtr &imu_msg);

    // 仿真每帧同时采样，定位仅使用 XYZ，复用 PCL 预编译的标准点型。
    using Point = pcl::PointXYZ;
    using PointType = pcl::PointCloud<Point>;
    // ::Ptr , pcl自带的h智能指针简易写法
    PointType::Ptr convertToPCL(const sensor_msgs::PointCloud2::ConstPtr &cloud_msg);

    // 平面采用 n·x + d = 0，向上的单位法向使 d 等于传感器离地距离。
    using GroundPlane = Eigen::Hyperplane<double, 3>;
    std::optional<GroundPlane> fitGroundPlane(const PointType &cloud, const Eigen::Vector3d &up);

    struct SortedData
    {
        double pc_begin_time_ = 0; // 仿真不考虑运动畸变，故没用
        double pc_end_time_ = 0;
        std::deque<ImuPtr> imu_;
        PointType::Ptr pc_ = nullptr;
    };

    template <typename A, typename B, typename GetData>
    void computeMeanAndCov(const A &data, B &mean, B &cov, GetData &&getter)
    {
        size_t len = data.size();
        assert(len > 1);
        mean = std::accumulate(data.begin(), data.end(), B::Zero().eval(), [&getter](const B &sum, const auto &data) -> B
                               { return sum + getter(data); }) /
               len;

        cov = std::accumulate(data.begin(), data.end(), B::Zero().eval(),
                              [&mean, &getter](const B &sum, const auto &data) -> B
                              {
                                  return sum + (getter(data) - mean).cwiseAbs2().eval();
                              }) /
              (len - 1);
    }

    class State
    {
    public:
        explicit State() {}
        explicit State(double time) : timestamp_(time) {}
        explicit State(double time, Eigen::Quaterniond q, Eigen::Vector3d p, Eigen::Vector3d v, Eigen::Vector3d bg, Eigen::Vector3d ba) : timestamp_(time), q_(q), p_(p), v_(v), bg_(bg), ba_(ba) {}

        Eigen::Matrix4f getTransform();
        double timestamp_ = 0;
        Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
        Eigen::Vector3d p_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d v_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d bg_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d ba_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d g_{0, 0, 9.81};
    };

    class Pose
    {
    public:
        Eigen::Vector3d p_;
        Eigen::Quaterniond q_;
        Eigen::Matrix4f transform;
        Pose() = default;
        Pose(Eigen::Vector3d p, Eigen::Quaterniond q) : p_(p), q_(q) {}
    };

    template <typename S>
    inline Eigen::Matrix<S, 3, 1> vecFromArray(const std::vector<S> &v)
    {
        return Eigen::Matrix<S, 3, 1>(v[0], v[1], v[2]);
    }

    template <typename S>
    inline Eigen::Matrix<S, 3, 3> matFromArray(const std::vector<S> &v)
    {
        Eigen::Matrix<S, 3, 3> m;
        m << v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8];
        return m;
    }
    const double eps = 1e-8;
    template <typename Derived>
    Eigen::Quaternion<typename Derived::Scalar> theta2Q(const Eigen::MatrixBase<Derived> &theta);

    Eigen::Vector3d Q2theta(const Eigen::Quaterniond &q);

    Eigen::SparseMatrix<double> CRSMatrix2EigenMatrix(const ceres::CRSMatrix *crs);

    bool marginalize(const Eigen::MatrixXd &J, const Eigen::VectorXd &residual, Eigen::MatrixXd &Jr, Eigen::VectorXd &Er, int old_size);
}

#endif