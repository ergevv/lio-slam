#include "process.h"
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>

namespace slam_czc
{
    namespace
    {
        // 生成源扫描或地图的独立体素采样，避免原地过滤正在用于配准的地图。
        PointType::Ptr downsample(const PointType::Ptr &cloud, double leaf)
        {
            PointType::Ptr result(new PointType);
            pcl::VoxelGrid<Point> filter;
            filter.setLeafSize(leaf, leaf, leaf);
            filter.setInputCloud(cloud);
            filter.filter(*result);
            return result;
        }

        // 地面距离已单独约束高度。用墙面、家具等回波细化位姿，避免地面上规则的激光环拖慢水平运动估计。
        PointType::Ptr refinementCloud(const PointType::Ptr &scan, const std::optional<GroundPlane> &floor)
        {
            if (!floor)
                return scan;
            PointType::Ptr structure(new PointType);
            structure->points.reserve(scan->size());
            for (const auto &point : *scan)
                if (std::abs(floor->signedDistance(point.getVector3fMap().cast<double>())) > 0.05)
                    structure->push_back(point);
            // 空旷区域可能只有地面可见，此时保留完整扫描参加配准。
            return structure->size() >= 40 ? structure : scan;
        }
    }

    // 订阅两种传感器，统一在回调线程按消息时间处理已到齐的帧。
    Process::Process(std::string imu_topic, std::string pc_topic) : config_(readParameters(nh_))
    {
        resetTracking();
        ndt_.setResolution(config_.ndt_resolution);
        ndt_.setMaximumIterations(35);
        ndt_.setTransformationEpsilon(0.005);
        ndt_.setStepSize(0.1);
        // 用 NDT 提供粗位姿，再在同一地图上按真实点间距离细化。
        icp_.setMaxCorrespondenceDistance(config_.ndt_resolution * 0.5);
        icp_.setMaximumIterations(25);
        icp_.setTransformationEpsilon(1e-8);
        icp_.setEuclideanFitnessEpsilon(1e-7);
        pub_path_ = nh_.advertise<nav_msgs::Path>("/path", 1, true);
        sub_imu_ = nh_.subscribe(imu_topic, 2000, &Process::processIMU, this, ros::TransportHints().tcpNoDelay());
        sub_pc_ = nh_.subscribe(pc_topic, 10, &Process::processPointCloud, this, ros::TransportHints().tcpNoDelay());
    }

    // 回放或仿真时间回退时，同时清除两种传感器、地图和优化先验。
    void Process::resetTracking()
    {
        imu_queue_.clear();
        pc_queue_.clear();
        last_raw_imu_.reset();
        last_imu_.reset();
        imu_pre_.reset();
        map_.reset();
        ground_ref_.reset();
        last_imu_time_ = last_pc_time_ = -1;
        imu_init_ = StaticIMUInit();
        imu_init_.options_.gravity_norm_ = config_.gravity;
        imu_init_.cov_acce_w_ = Eigen::Matrix3d::Identity() * config_.acc_w * config_.acc_w;
        imu_init_.cov_gyro_w_ = Eigen::Matrix3d::Identity() * config_.gyr_w * config_.gyr_w;
        last_state_ = State();
        last_key_state_ = State();
        prior_error_.resize(0);
        path_.poses.clear();
    }

    // 新 IMU 到达时也尝试处理正在等待右侧插值样本的激光帧。
    void Process::processIMU(const sensor_msgs::Imu::ConstPtr &msg)
    {
        auto sample = convertToIMU(msg);
        if (!sample->acce_.allFinite() || !sample->gyro_.allFinite() || sample->timestamp_ == last_imu_time_)
            return;
        if (sample->timestamp_ < last_imu_time_)
            resetTracking();
        last_imu_time_ = sample->timestamp_;
        imu_queue_.push_back(sample);
        processReadyScans();
    }

    // 激光消息保留原始 ROS 时间戳，直到同一时刻的 IMU 测量可用。
    void Process::processPointCloud(const sensor_msgs::PointCloud2::ConstPtr &msg)
    {
        const double stamp = msg->header.stamp.toSec();
        if (stamp == last_pc_time_)
            return;
        if (stamp < last_pc_time_)
            resetTracking();
        last_pc_time_ = stamp;
        pc_queue_.push_back(msg);
        processReadyScans();
    }

    // 只消费激光时刻及以前的原始 IMU，后一条原始样本留给下一段积分。
    void Process::processReadyScans()
    {
        while (!pc_queue_.empty() && !imu_queue_.empty())
        {
            const auto scan = pc_queue_.front();
            const double stamp = scan->header.stamp.toSec();
            if (imu_queue_.back()->timestamp_ < stamp)
                return;
            pc_queue_.pop_front();
            std::vector<ImuPtr> samples;
            while (!imu_queue_.empty() && imu_queue_.front()->timestamp_ <= stamp)
            {
                last_raw_imu_ = imu_queue_.front();
                imu_queue_.pop_front();
                samples.push_back(last_raw_imu_);
                if (!imu_init_.init_success_)
                    imu_init_.addIMU(*last_raw_imu_);
            }
            if (!last_raw_imu_)
                continue;
            if (last_raw_imu_->timestamp_ < stamp)
            {
                const auto &right = *imu_queue_.front();
                const auto &left = *last_raw_imu_;
                const double w = (stamp - left.timestamp_) / (right.timestamp_ - left.timestamp_);
                samples.push_back(std::make_shared<IMU>(stamp, left.gyro_ + w * (right.gyro_ - left.gyro_),
                                                        left.acce_ + w * (right.acce_ - left.acce_)));
            }
            processScan(scan, samples);
        }
    }

    // 从当前激光边界的 IMU 样本和已优化的零偏开始下一段预积分。
    void Process::resetIntegration()
    {
        imu_pre_ = std::make_shared<IntegrationBase>(last_imu_->acce_, last_imu_->gyro_, last_state_.ba_, last_state_.bg_,
            imu_init_.cov_acce_n_, imu_init_.cov_gyro_n_, imu_init_.cov_acce_w_, imu_init_.cov_gyro_w_);
    }

    // 用静止重力建立水平地图，随后对每一帧执行惯性预测、激光校正和关键帧更新。
    void Process::processScan(const sensor_msgs::PointCloud2::ConstPtr &scan, const std::vector<ImuPtr> &samples)
    {
        if (!imu_init_.init_success_)
            return;
        if (!last_imu_)
        {
            last_state_.ba_ = imu_init_.init_ba_;
            last_state_.bg_ = imu_init_.init_bg_;
            last_state_.g_ = Eigen::Vector3d(0, 0, -config_.gravity);
            last_state_.q_ = Eigen::Quaterniond::FromTwoVectors(-imu_init_.gravity_, Eigen::Vector3d::UnitZ());
            last_state_.p_ = last_state_.q_ * config_.imu_in_base;
            imu_init_.cov_acce_n_ = (imu_init_.cov_acce_n_ * imu_init_.sample_period_).cwiseMax(config_.acc_n * config_.acc_n);
            imu_init_.cov_gyro_n_ = (imu_init_.cov_gyro_n_ * imu_init_.sample_period_).cwiseMax(config_.gyr_n * config_.gyr_n);
            ROS_INFO("IMU 静止初始化成功");
        }

        PointType::Ptr cloud = convertToPCL(scan);
        Eigen::Affine3d lidar_to_imu = Eigen::Affine3d::Identity();
        lidar_to_imu.linear() = config_.lidar_rotation;
        lidar_to_imu.translation() = config_.lidar_in_imu;
        pcl::transformPointCloud(*cloud, *cloud, lidar_to_imu);
        const double stamp = scan->header.stamp.toSec();
        if (!map_)
        {
            last_imu_ = samples.back();
            last_state_.timestamp_ = stamp;
            if (!updateKeyMap(cloud, last_state_))
                return;
            if (config_.use_ground_plane)
            {
                auto floor = fitGroundPlane(*cloud, last_state_.q_.conjugate() * Eigen::Vector3d::UnitZ());
                if (floor)
                    anchorGround(*floor, last_state_);
            }
            resetIntegration();
            publishPose(last_state_, scan->header.stamp);
            ROS_INFO("定位已就绪，可以控制机器人运动");
            return;
        }

        for (const auto &sample : samples)
        {
            imu_pre_->propagate(sample->timestamp_ - last_imu_->timestamp_, sample->acce_, sample->gyro_);
            last_imu_ = sample;
        }
        State state = imu_pre_->predict(last_state_, last_state_.g_);
        state.timestamp_ = stamp;
        std::optional<GroundPlane> floor;
        if (config_.use_ground_plane)
            floor = fitGroundPlane(*cloud, state.q_.conjugate() * Eigen::Vector3d::UnitZ());
        const auto source = downsample(cloud, config_.scan_leaf);
        Eigen::Matrix4f observation;
        bool matched = false;
        if (!source->empty())
        {
            ndt_.setInputSource(source);
            PointType aligned;
            Eigen::Matrix4f guess = state.getTransform();
            ndt_.align(aligned, guess);
            if (ndt_.hasConverged() && ndt_.getFinalTransformation().allFinite())
                guess = ndt_.getFinalTransformation();
            icp_.setInputSource(ground_ref_ ? refinementCloud(source, floor) : source);
            icp_.align(aligned, guess);
            observation = icp_.getFinalTransformation();
            matched = observation.allFinite() && icp_.reliable(config_.min_overlap, config_.max_fitness);
        }
        if (!matched)
            ROS_WARN_THROTTLE(2.0, "激光配准未通过重叠度或残差检查，跳过本帧位姿观测");
        const bool optimized = optimize(state, matched ? &observation : nullptr, floor);
        if (!ground_ref_ && floor && matched && optimized)
            anchorGround(*floor, state);
        if (matched && optimized &&
            ((state.p_ - last_key_state_.p_).norm() > config_.key_distance ||
             state.q_.angularDistance(last_key_state_.q_) > config_.key_angle_deg * M_PI / 180.0))
            updateKeyMap(cloud, state);
        last_state_ = state;
        resetIntegration();
        publishPose(state, scan->header.stamp);
    }

    // 使用较密的原始扫描构建候选地图，只有 NDT 能建立足够的协方差单元才替换目标。
    bool Process::updateKeyMap(const PointType::Ptr &scan, const State &state)
    {
        if (scan->empty())
            return false;
        PointType::Ptr combined(new PointType);
        const Eigen::Isometry3d pose = Eigen::Translation3d(state.p_) * state.q_;
        pcl::transformPointCloud(*scan, *combined, pose.matrix());
        if (map_)
            *combined += *map_;
        auto candidate = downsample(combined, config_.map_leaf);
        if (candidate->empty())
            return false;
        ndt_.setInputTarget(candidate);
        if (ndt_.targetCellCount() < static_cast<std::size_t>(config_.min_target_cells))
        {
            ROS_WARN_THROTTLE(2.0, "点云可用的 NDT 网格过少，等待有效关键帧");
            if (map_)
                ndt_.setInputTarget(map_);
            return false;
        }
        icp_.setInputTarget(candidate);
        map_ = candidate;
        last_key_state_ = state;
        return true;
    }

    // 将 IMU 状态换算到 Scout 底盘中心，并用同一个激光时间戳发布轨迹和 TF。
    void Process::publishPose(const State &state, const ros::Time &stamp)
    {
        const Eigen::Vector3d p = state.p_ - state.q_ * config_.imu_in_base;
        const auto &q = state.q_;
        const tf::Transform pose(tf::Quaternion(q.x(), q.y(), q.z(), q.w()), tf::Vector3(p.x(), p.y(), p.z()));
        geometry_msgs::PoseStamped msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = config_.map_frame;
        tf::poseTFToMsg(pose, msg.pose);
        path_.header = msg.header;
        path_.poses.push_back(msg);
        pub_path_.publish(path_);
        broadcaster_.sendTransform(tf::StampedTransform(pose, stamp, config_.map_frame, "base_link"));
    }

    // 用首次可靠观测确定地图坐标系下的地面方程，之后保留同一高度参照。
    void Process::anchorGround(const GroundPlane &plane, const State &state)
    {
        const Eigen::Vector3d normal = state.q_ * plane.normal();
        ground_ref_.emplace(normal, plane.offset() - normal.dot(state.p_));
    }

    // 优化连续两帧，并按 Ceres 局部坐标的顺序保留当前帧的平方根先验。
    bool Process::optimize(State &prediction, const Eigen::Matrix4f *observation, const std::optional<GroundPlane> &ground)
    {
        State previous = last_state_, current = prediction;
        ceres::Problem problem;
        auto *rotation = new ceres::EigenQuaternionParameterization;
        ceres::Problem::EvaluateOptions eval;
        const bool has_prior = prior_error_.size() != 0;
        for (State *s : {&previous, &current})
        {
            double *q = s->q_.coeffs().data();
            for (double *block : {s->p_.data(), q, s->v_.data(), s->bg_.data(), s->ba_.data()})
            {
                if (block == q)
                    problem.AddParameterBlock(block, 4, rotation);
                else
                    problem.AddParameterBlock(block, 3);
                if (s == &previous && !has_prior)
                    problem.SetParameterBlockConstant(block);
                else
                    eval.parameter_blocks.push_back(block);
            }
        }
        if (has_prior)
            problem.AddResidualBlock(MargFactor::Create(last_state_, prior_jacobian_, prior_error_), nullptr,
                previous.p_.data(), previous.q_.coeffs().data(), previous.v_.data(), previous.bg_.data(), previous.ba_.data());
        problem.AddResidualBlock(IMUFactor::Create(imu_pre_, last_state_.g_), nullptr,
            previous.q_.coeffs().data(), previous.p_.data(), previous.v_.data(), previous.bg_.data(), previous.ba_.data(),
            current.q_.coeffs().data(), current.p_.data(), current.v_.data(), current.bg_.data(), current.ba_.data());
        if (observation)
        {
            // 通过重叠度检查后，按激光观测精度加权并抑制异常值。
            Eigen::Matrix<double, 6, 6> info = Eigen::Matrix<double, 6, 6>::Zero();
            info.diagonal().head<3>().setConstant(1.0 / std::pow(config_.lidar_angle_std, 2));
            info.diagonal().tail<3>().setConstant(1.0 / std::pow(config_.lidar_position_std, 2));
            problem.AddResidualBlock(PointCloudFactor::Create(observation->cast<double>(), info), new ceres::HuberLoss(3.0),
                                     current.q_.coeffs().data(), current.p_.data());
        }
        if (ground_ref_ && ground)
        {
            auto *factor = new ceres::AutoDiffCostFunction<GroundFactor, 4, 4, 3>(
                new GroundFactor{*ground_ref_, *ground, config_.ground_normal_std, config_.ground_height_std});
            problem.AddResidualBlock(factor, new ceres::HuberLoss(3.0), current.q_.coeffs().data(), current.p_.data());
        }
        ceres::Solver::Options options;
        options.linear_solver_type = ceres::DENSE_QR;
        options.max_num_iterations = config_.solver_iterations;
        options.max_solver_time_in_seconds = config_.solver_time;
        ceres::Solver::Summary summary;
        ceres::Solve(options, &problem, &summary);
        if (!summary.IsSolutionUsable())
        {
            ROS_WARN_STREAM_THROTTLE(2.0, "优化失败，沿用惯性预测 " << summary.BriefReport());
            prior_error_.resize(0);
            return false;
        }
        prediction = current;
        std::vector<double> residuals;
        ceres::CRSMatrix jacobian;
        if (!problem.Evaluate(eval, nullptr, &residuals, nullptr, &jacobian) ||
            !marginalize(CRSMatrix2EigenMatrix(&jacobian).toDense(), Eigen::Map<Eigen::VectorXd>(residuals.data(), residuals.size()),
                         prior_jacobian_, prior_error_, has_prior ? 15 : 0))
        {
            prior_error_.resize(0);
            ROS_WARN_THROTTLE(2.0, "边缘化失败，下一帧将以当前位姿作为固定起点");
        }
        return true;
    }
}
