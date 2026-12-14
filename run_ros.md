# Scout 激光惯性定位运行说明

## 编译工作空间

在仓库根目录执行。项目使用 Ubuntu 20.04、ROS Noetic、Gazebo Classic 11、PCL、Ceres 1.14 和 yaml-cpp。系统自带的 PCL 1.10 可以运行。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5
source devel/setup.bash
```

最后一个 CMake 参数允许新版 CMake 读取 Noetic 的旧版 catkin 工程。IDE 需要编译数据库时，在编译命令末尾加 `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`，文件会生成在 `build/compile_commands.json`。每个新终端都需要加载 `devel/setup.bash`。

首次在新机器上补齐依赖时，如果系统尚未配置 rosdep，先执行一次 `sudo rosdep init`。接着运行 `rosdep update --rosdistro noetic --include-eol-distros` 和 `rosdep install --from-paths src --ignore-src --rosdistro noetic -y`，再编译工作空间。

## 在 Gazebo 中行驶

```bash
roslaunch slam simulation.launch
```

这个入口启动 Scout、实验室场景、激光、IMU 和定位节点。在桌面上默认打开 Gazebo 与轨迹 RViz。启动后保持车辆静止约 **10 秒仿真时间**，等终端出现“定位已就绪，可以控制机器人运动”。在桌面上只运行后台仿真可用 `gui:=false rviz:=false`。没有 `DISPLAY` 时自动选择无窗口运行、CPU 激光和关闭相机渲染。也可通过 `gpu` 和 `camera` 单独设置传感器。

在第二个已加载工作空间的终端里依次执行下面的命令，让小车前进并停车。

```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}'
sleep 1
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```

键盘控制可使用 `rosrun teleop_twist_keyboard teleop_twist_keyboard.py`，对应的可选软件包为 `ros-noetic-teleop-twist-keyboard`。单独查看仿真传感器可运行 `roslaunch scout_gazebo scout_gazebo.launch`。

保留运行 `roslaunch` 的终端，等它显示 **“定位已就绪，可以控制机器人运动”**。然后打开**第二个终端**，加载工作空间：

```bash
source /home/erge/work/slam/lio-slam/devel/setup.bash
```

**直接试跑**可以逐条执行下面三行，小车会前进、原地左转、停车：

```bash
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}'
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{angular: {z: 0.5}}'
rostopic pub -1 /cmd_vel geometry_msgs/Twist '{}'
```

底盘会保持最近一次收到的速度，**停车要发最后一条零速度指令**。

**用键盘驾驶**可以在第二个终端运行：

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

让键盘焦点保持在这个终端。`i` 前进，`,` 后退，`j` 左转，`l` 右转，`k` 停车。如果提示找不到键盘控制包，执行 `sudo apt install ros-noetic-teleop-twist-keyboard` 后再运行。



## 回放自带录包

在独立的 ROS 会话中执行，使用录包中的传感器和时钟。

```bash
roslaunch slam test.launch play_bag:=true
```

默认文件为 `src/slam/bag/pc_imu.bag`，可用 `bag_path:=/绝对路径/数据.bag` 更换。自带录包的场景接近静止，适合检查静止漂移。比较行驶距离和航向时使用上面的 Gazebo 入口。单独运行 `roslaunch slam test.launch` 可以接收已有的 `/imu/data` 和 `/velodyne_points`。

## 核对定位

- RViz 的固定坐标系选 `map`，轨迹话题选 `/path`。轨迹和 `map → base_link` 的 TF 都表示底盘中心，使用同一帧激光的时间戳。地图原点在初始化时的底盘中心，z 轴沿重力反方向。
- 可用 `rosrun tf tf_echo map base_link` 查看最新位置和姿态。Gazebo 中可用 `rosservice call /gazebo/get_link_state scout::base_link world` 查询底盘世界位姿。对齐起始位姿后再比较两条轨迹。
- 配准参数在 `src/slam/config/slam.yaml`。目标地图的体素小于 NDT 网格，使每个网格保留足够的点来估计协方差。NDT 给出初值后，ICP 用实际点间距离细化位姿。识别出地面且有足够的墙面、家具等回波时，ICP 使用这些地面以外的点，减少地面激光扫描线对水平位移的影响。
- 当前实验室使用同一片地面，`mapping.use_ground_plane` 默认开启。每帧以激光实测的地面距离和法向约束高度、俯仰与横滚，只有检测到足够的地面点才使用该观测。若场景包含多个坡面或台阶，将该参数改为 `false`，定位仍使用三维点云和 IMU。

在项目根目录可运行静止录包回归测试，检查高度、水平漂移和每个轨迹点的时间戳。

```bash
catkin_make -j2 run_tests_slam
catkin_test_results build/test_results/slam
```
