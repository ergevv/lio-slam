# [lio-slam](https://github.com/ergevv/lio-slam.git)

#### 警告:本项目仍在开发中，故存在些许Bug，请勿用于实际使用，但是用于教程讲解原理足矣

视频代码讲解：[https://www.bilibili.com/video/BV1DhUkYaEnY/?vd_source=0163f7e67ca59d0c9187be5e667dda82](https://www.bilibili.com/video/BV1DhUkYaEnY/?vd_source=0163f7e67ca59d0c9187be5e667dda82)

本项目主要基于LIO(激光、IMU)讲解slam的相关技术，包括：

1、gazebo仿真激光和IMU：[https://github.com/linzs-online/robot_gazebo.git](https://github.com/linzs-online/robot_gazebo.git)

2、预积分的推导（与VINS-MONO的基于中值积分的预积分算法一致）：[https://blog.csdn.net/ergevv/article/details/143165323](https://blog.csdn.net/ergevv/article/details/143165323)

3、零偏更新：[https://blog.csdn.net/ergevv/article/details/143274896](https://blog.csdn.net/ergevv/article/details/143274896)

4、使用ceres进行图优化及添加信息矩阵：[https://blog.csdn.net/ergevv/article/details/143333425](https://blog.csdn.net/ergevv/article/details/143333425)

5、ndt匹配：《自动驾驶与机器人中的slam技术》

6、边缘化求取先验约束：[https://blog.csdn.net/ergevv/article/details/143365353](https://blog.csdn.net/ergevv/article/details/143365353)


#### 代码总体逻辑：
1、使用gazebo仿真获取IMU和LIDAR数据，并使用bag文件保存数据。
<br>
2、使用control_bag.py播放bag，支持用户通过键盘控制来播放、暂停、恢复、单步执行、指定发布固定数量的话题或重置ROS消息包中的数据，方便调试
<br>
3、静止初始化。在最近十秒的 IMU 数据中检查角速度、比力和各轴方差，估计重力方向、零偏及测量噪声。地图以初始底盘为原点，z 轴向上。
<br>
4、按激光帧的原始时间戳插值 IMU，使用相邻激光帧之间的测量做中值预积分。
<br>
5、由预积分预测位姿，以预测位姿启动 NDT 扫描到地图的匹配，再用 ICP 细化。按对应点比例和平均平方残差检查匹配质量。
<br>
6、联合优化前后两帧的位姿、速度和零偏。第一帧固定起始状态，后续帧使用 QR 消去旧状态得到的先验。实验室平地配置还使用激光测得的地面法向和距离约束横滚、俯仰及高度。
<br>
7、通过配准检查的观测在达到平移或转角阈值时加入关键帧地图。节点将 IMU 位姿换算为底盘位姿，以同一激光时间戳发布轨迹和 TF。


### 编译环境：

- PCL 1.10 / 1.14
- Ceres 1.14
- Eigen
- YAML
- Ubuntu 20.04 + ROS noetic


### 运行

在项目根目录加载 ROS 并编译工作空间。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
source devel/setup.bash
```

- 在 Gazebo 中行驶并查看定位轨迹：`roslaunch slam simulation.launch`。保持静止约 10 秒仿真时间，等定位就绪再发速度指令。
- 回放自带录包：`roslaunch slam test.launch play_bag:=true`。
- 无窗口运行、CPU 激光、键盘控制和真值对照见[运行说明](run_ros.md)。

#### WARNING: This project is still under development, so there are some bugs. Please do not use it for actual use, but it is sufficient for tutorial explanation of principles
This project is mainly based on LIO (laser, IMU) to explain the relevant technologies of SLAM, including:
1. Gazebo simulation laser and IMU:[https://github.com/linzs-online/robot_gazebo.git]
2. The derivation of pre integration (consistent with VINS-MONO's median integration based pre integration algorithm):[https://blog.csdn.net/ergevv/article/details/143165323]
3. Zero bias update:[https://blog.csdn.net/ergevv/article/details/143274896]
4. Using Ceres for graph optimization and adding information matrix:[https://blog.csdn.net/ergevv/article/details/143333425]
5. NDT Matching: SLAM Technology in Autonomous Driving and Robotics
6. To obtain prior constraints for marginalization:[https://blog.csdn.net/ergevv/article/details/143365353]


#### General Logic of the Code:
1. Use Gazebo simulation to obtain IMU and LIDAR data, and save the data using bag files.
2. Play back the bag using `control_bag.py`, supporting users to control playback, pause, resume, single-step execution, publish a fixed number of topics, or reset the data in the ROS message bag via keyboard for easier debugging.
3. Check ten seconds of stationary IMU measurements to estimate gravity, biases and noise. Center the map on the initial base position and point its positive vertical axis opposite gravity.
4. Interpolate the IMU at each scan timestamp and use midpoint pre-integration between adjacent scans.
5. Use the inertial prediction to initialize NDT scan-to-map matching, then refine with ICP. Check correspondence coverage and mean squared distance before accepting a match.
6. Optimize pose, velocity and biases for consecutive frames. Fix the starting state on the first step, then marginalize the older state with QR to obtain the next prior. The lab configuration also uses the measured ground normal and distance to constrain roll, pitch and height.
7. Insert accepted keyframes into the map when the motion exceeds a distance or angle threshold. Publish the path and TF for the robot base at the original scan time.

### Compilation Environment:

PCL 1.10 / 1.14
Ceres 1.14
Eigen
YAML
Ubuntu 20.04 + ROS Noetic

### Running the project

Build the workspace from the repository root with the commands above and source `devel/setup.bash` in each terminal. Start Gazebo and localization with `roslaunch slam simulation.launch`. Keep the robot stationary for the first ten seconds of simulation time. To replay the included sensor recording, use `roslaunch slam test.launch play_bag:=true`. The [run guide](run_ros.md) includes headless operation and ground-truth comparison.


