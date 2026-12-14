#include "parameters.h"
#include <yaml-cpp/yaml.h>
#include <stdexcept>

namespace slam_czc
{
    // 读取并检查配置，保留旧配置中未提供的新选项的默认值。
    Parameters readParameters(const ros::NodeHandle &nh)
    {
        std::string file;
        if (!nh.getParam("config_file", file))
            throw std::runtime_error("缺少私有参数 config_file");
        const YAML::Node yaml = YAML::LoadFile(file);
        const auto mapping = yaml["mapping"];
        const auto t = mapping["extrinsic_T"].as<std::vector<double>>();
        const auto r = mapping["extrinsic_R"].as<std::vector<double>>();
        const auto base = mapping["imu_in_base"].as<std::vector<double>>(std::vector<double>{0, 0, 0});
        if (t.size() != 3 || r.size() != 9 || base.size() != 3)
            throw std::runtime_error("传感器平移应有 3 项，旋转矩阵应有 9 项");

        Parameters p;
        p.lidar_in_imu = vecFromArray(t);
        p.lidar_rotation = matFromArray(r);
        p.imu_in_base = vecFromArray(base);
        p.acc_n = yaml["acc_n"].as<double>();
        p.gyr_n = yaml["gyr_n"].as<double>();
        p.acc_w = yaml["acc_w"].as<double>();
        p.gyr_w = yaml["gyr_w"].as<double>();
        p.gravity = yaml["g_norm"].as<double>();
        p.scan_leaf = mapping["scan_leaf"].as<double>(0.2);
        p.map_leaf = mapping["map_leaf"].as<double>(0.1);
        p.ndt_resolution = mapping["ndt_resolution"].as<double>(1.0);
        p.min_target_cells = mapping["min_target_cells"].as<int>(10);
        p.max_fitness = mapping["max_fitness"].as<double>(0.025);
        p.min_overlap = mapping["min_overlap"].as<double>(0.5);
        p.lidar_position_std = mapping["position_std"].as<double>(0.025);
        p.lidar_angle_std = mapping["angle_std"].as<double>(0.01);
        p.use_ground_plane = mapping["use_ground_plane"].as<bool>(false);
        p.ground_height_std = mapping["ground_height_std"].as<double>(0.01);
        p.ground_normal_std = mapping["ground_normal_std"].as<double>(0.01);
        const auto keys = yaml["key_pose_thresh"];
        p.key_distance = keys.IsMap() ? keys["p_thresh"].as<double>(0.3) : 0.3;
        p.key_angle_deg = keys.IsMap() ? keys["q_thresh"].as<double>(5.0) : 5.0;
        p.solver_iterations = yaml["max_num_iterations"].as<int>(10);
        p.solver_time = yaml["max_solver_time"].as<double>(0.04);
        const auto rviz = yaml["rviz"];
        p.map_frame = rviz.IsMap() ? rviz["map_frame_id"].as<std::string>("map") : "map";
        for (double value : {p.acc_n, p.gyr_n, p.acc_w, p.gyr_w, p.gravity, p.scan_leaf, p.map_leaf,
                             p.ndt_resolution, p.max_fitness, p.min_overlap, p.lidar_position_std, p.lidar_angle_std,
                             p.ground_height_std, p.ground_normal_std, p.key_distance, p.key_angle_deg, p.solver_time})
            if (!(std::isfinite(value) && value > 0))
                throw std::runtime_error("噪声、体素边长、阈值和求解时间必须是有限正数");
        if (p.min_overlap > 1 || p.map_leaf >= p.ndt_resolution || p.min_target_cells < 1 || p.solver_iterations < 1 ||
            p.map_frame.empty() || !p.lidar_in_imu.allFinite() || !p.imu_in_base.allFinite() ||
            !p.lidar_rotation.isUnitary(1e-5) || p.lidar_rotation.determinant() < 0)
            throw std::runtime_error("请检查雷达外参、地图体素、NDT 网格和优化配置");
        return p;
    }
}
