#include "utility.h"
#include <algorithm>

namespace slam_czc
{

    ImuPtr convertToIMU(const sensor_msgs::Imu::ConstPtr &imu_msg)
    {
        double timestamp = imu_msg->header.stamp.toSec();
        Eigen::Vector3d gyro(imu_msg->angular_velocity.x, imu_msg->angular_velocity.y, imu_msg->angular_velocity.z);
        Eigen::Vector3d acce(imu_msg->linear_acceleration.x, imu_msg->linear_acceleration.y, imu_msg->linear_acceleration.z);

        return std::make_shared<IMU>(timestamp, gyro, acce);
    }

    PointType::Ptr convertToPCL(const sensor_msgs::PointCloud2::ConstPtr &cloud_msg)
    {
        PointType::Ptr cloud(new PointType);
        pcl::fromROSMsg(*cloud_msg, *cloud);
        return cloud;
    }

    // 用近场低处回波拟合地面。逐次缩窄距离带，并检查支持面积、法向与厚度。
    std::optional<GroundPlane> fitGroundPlane(const PointType &cloud, const Eigen::Vector3d &up)
    {
        std::vector<Eigen::Vector3d> candidates;
        std::vector<double> heights;
        for (const auto &point : cloud)
        {
            const Eigen::Vector3d p = point.getVector3fMap().cast<double>();
            const double h = up.dot(p);
            const double radius2 = p.squaredNorm() - h * h;
            if (h < -0.1 && radius2 > 0.5 && radius2 < 36.0 && p.allFinite())
            {
                candidates.push_back(p);
                heights.push_back(h);
            }
        }
        if (candidates.size() < 40)
            return std::nullopt;
        auto low = heights.begin() + heights.size() / 10;
        std::nth_element(heights.begin(), low, heights.end());
        GroundPlane plane(up, -*low);
        for (double band : {0.08, 0.02})
        {
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
            std::size_t count = 0;
            for (const auto &p : candidates)
            {
                if (std::abs(plane.signedDistance(p)) > band)
                    continue;
                sum += p;
                second.noalias() += p * p.transpose();
                ++count;
            }
            if (count < 40 || count < candidates.size() / 10)
                return std::nullopt;
            const Eigen::Vector3d center = sum / count;
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(second / count - center * center.transpose());
            if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 0.10 ||
                (band == 0.02 && eig.eigenvalues()[0] > 0.015 * 0.015))
                return std::nullopt;
            Eigen::Vector3d normal = eig.eigenvectors().col(0);
            if (normal.dot(up) < 0)
                normal = -normal;
            if (normal.dot(up) < std::cos(15.0 * M_PI / 180.0))
                return std::nullopt;
            plane = GroundPlane(normal, center);
        }
        return plane;
    }

    Eigen::Matrix4f State::getTransform()
    {
        // 创建一个4x4的单位矩阵
        Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();

        // 将旋转矩阵放入4x4变换矩阵的左上角
        transform.block<3, 3>(0, 0) = q_.toRotationMatrix();

        // 设置平移部分
        transform(0, 3) = p_.x();
        transform(1, 3) = p_.y();
        transform(2, 3) = p_.z();
        return transform.cast<float>();
    }

    template <typename Derived>
    Eigen::Quaternion<typename Derived::Scalar> theta2Q(const Eigen::MatrixBase<Derived> &theta)
    {
        typedef typename Derived::Scalar Scalar_t;

        Eigen::Quaternion<Scalar_t> dq;
        Eigen::Matrix<Scalar_t, 3, 1> half_theta = theta;
        half_theta /= static_cast<Scalar_t>(2.0);
        dq.w() = static_cast<Scalar_t>(1.0);
        dq.x() = half_theta.x();
        dq.y() = half_theta.y();
        dq.z() = half_theta.z();
        return dq;
    }

    Eigen::Vector3d Q2theta(const Eigen::Quaterniond &q)
    {
        double w = q.w();
        double x = q.x();
        double y = q.y();
        double z = q.z();

        // 计算旋转角
        double theta = 2 * std::acos(w);

        // 防止除以零的情况
        if (theta < 1e-6)
        {
            return Eigen::Vector3d::Zero(); // 当接近零旋转时，返回零向量
        }

        // 计算旋转轴
        double s = std::sqrt(1 - w * w); // |q| 应该等于 1，即 w^2 + x^2 + y^2 + z^2 = 1
        double u_x = x / s;
        double u_y = y / s;
        double u_z = z / s;

        // 计算李代数 so(3) 向量
        return theta * Eigen::Vector3d(u_x, u_y, u_z);
    }

    // 辅助函数：将CRSMatrix转换为Eigen SparseMatrix
    Eigen::SparseMatrix<double> CRSMatrix2EigenMatrix(const ceres::CRSMatrix *crs)
    {
        Eigen::SparseMatrix<double> sparseMat(crs->num_rows, crs->num_cols);
        for (int i = 0; i < crs->num_rows; ++i)
        {
            for (int j = crs->rows[i]; j < crs->rows[i + 1]; ++j)
            {
                sparseMat.insert(i, crs->cols[j]) = crs->values[j];
            }
        }
        return sparseMat;
    }

    // 在平方根形式上消去旧状态，等价于 Schur 补，并避免将 IMU 信息矩阵的条件数平方。
    bool marginalize(const Eigen::MatrixXd &J, const Eigen::VectorXd &residual,
                     Eigen::MatrixXd &Jr, Eigen::VectorXd &Er, int old_size)
    {
        const int retained = J.cols() - old_size;
        if (retained != 15 || J.rows() < J.cols() || residual.size() != J.rows() ||
            !J.allFinite() || !residual.allFinite())
            return false;

        Eigen::MatrixXd projected(J.rows(), retained + 1);
        projected.leftCols(retained) = J.rightCols(retained);
        projected.col(retained) = residual;
        if (old_size > 0)
        {
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> old_qr(J.leftCols(old_size));
            Eigen::MatrixXd rotated = old_qr.householderQ().adjoint() * projected;
            projected = rotated.bottomRows(rotated.rows() - old_qr.rank());
        }

        // 压缩成固定的 15 维先验，和保留状态无关的常数残差可舍去。
        Eigen::HouseholderQR<Eigen::MatrixXd> qr(projected.leftCols(retained));
        Jr = qr.matrixQR().topRows(retained).triangularView<Eigen::Upper>();
        Er = (qr.householderQ().adjoint() * projected.col(retained)).head(retained);
        return Jr.allFinite() && Er.allFinite();
    }
}
