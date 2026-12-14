#ifndef PARAMETERS_H
#define PARAMETERS_H

#include "utility.h"

namespace slam_czc
{
    // 仿真传感器外参、点云配准尺度及优化参数均从同一份配置读取。
    struct Parameters
    {
        Eigen::Vector3d lidar_in_imu;
        Eigen::Matrix3d lidar_rotation;
        Eigen::Vector3d imu_in_base;
        double acc_n, gyr_n, acc_w, gyr_w, gravity;
        double scan_leaf, map_leaf, ndt_resolution, max_fitness, min_overlap;
        int min_target_cells, solver_iterations;
        bool use_ground_plane;
        double ground_height_std, ground_normal_std;
        double lidar_position_std, lidar_angle_std;
        double key_distance, key_angle_deg, solver_time;
        std::string map_frame;
    };

    Parameters readParameters(const ros::NodeHandle &nh);
}
#endif
