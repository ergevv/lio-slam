#include "process.h"
#include <clocale>

// 启动激光惯性定位节点，初始化失败时在 ROS 日志中给出具体原因。
int main(int argc, char **argv)
{
    std::setlocale(LC_ALL, "");
    ros::init(argc, argv, "slam");
    try
    {
        slam_czc::Process process("/imu/data", "/velodyne_points");
        ROS_INFO("SLAM 已启动，请保持车辆静止以初始化 IMU");
        ros::spin();
    }
    catch (const std::exception &error)
    {
        ROS_FATAL_STREAM(error.what());
        return 1;
    }
    return 0;
}
