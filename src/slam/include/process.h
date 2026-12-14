#ifndef IMU_PROCESS_H
#define IMU_PROCESS_H

#include "factor.h"
#include "imu_init.h"
#include "parameters.h"
#include <nav_msgs/Path.h>
#include <pcl/registration/ndt.h>
#include <pcl/registration/icp.h>
#include <tf/transform_broadcaster.h>

namespace slam_czc
{
    // 复用 PCL 已构建的目标网格，避免为检查有效单元数再做一次滤波。
    class ScanMatcher : public pcl::NormalDistributionsTransform<Point, Point>
    {
    public:
        std::size_t targetCellCount() { return target_cells_.getCentroids()->size(); }
    };

    // 使用实际参与精配准的对应点判断重叠度，视野中新出现的物体不计入残差。
    class ScanRefiner : public pcl::IterativeClosestPoint<Point, Point>
    {
    public:
        bool reliable(double min_overlap, double max_fitness) const
        {
            if (!hasConverged() || correspondences_->empty() || correspondences_->size() < input_->size() * min_overlap)
                return false;
            double sum = 0;
            for (const auto &pair : *correspondences_)
                sum += pair.distance;
            return sum / correspondences_->size() <= max_fitness;
        }
    };

    class Process
    {
    public:
        Process(std::string imu_topic, std::string pc_topic);

    private:
        void processIMU(const sensor_msgs::Imu::ConstPtr &msg);
        void processPointCloud(const sensor_msgs::PointCloud2::ConstPtr &msg);
        void processReadyScans();
        void processScan(const sensor_msgs::PointCloud2::ConstPtr &scan, const std::vector<ImuPtr> &samples);
        void resetTracking();
        void resetIntegration();
        bool updateKeyMap(const PointType::Ptr &scan, const State &state);
        void anchorGround(const GroundPlane &plane, const State &state);
        bool optimize(State &prediction, const Eigen::Matrix4f *observation, const std::optional<GroundPlane> &ground);
        void publishPose(const State &state, const ros::Time &stamp);

        ros::NodeHandle nh_{"~"};
        Parameters config_;
        ros::Subscriber sub_imu_, sub_pc_;
        ros::Publisher pub_path_;
        tf::TransformBroadcaster broadcaster_;
        nav_msgs::Path path_;

        std::deque<ImuPtr> imu_queue_;
        std::deque<sensor_msgs::PointCloud2::ConstPtr> pc_queue_;
        ImuPtr last_raw_imu_, last_imu_;
        double last_imu_time_ = -1, last_pc_time_ = -1;
        StaticIMUInit imu_init_;
        std::shared_ptr<IntegrationBase> imu_pre_;
        State last_state_, last_key_state_;

        ScanMatcher ndt_;
        ScanRefiner icp_;
        PointType::Ptr map_;
        std::optional<GroundPlane> ground_ref_;
        Eigen::MatrixXd prior_jacobian_;
        Eigen::VectorXd prior_error_;
    };
}
#endif
