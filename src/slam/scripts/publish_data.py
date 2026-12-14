#!/usr/bin/env python3
from pathlib import Path
import rospkg
import rospy
import time
import rosbag
from std_msgs.msg import String
from sensor_msgs.msg import Imu
import numpy as np
from scipy.integrate import cumtrapz
import matplotlib.pyplot as plt



def bag_path():
    """以 ROS 包定位录包，让逐条发布和离线绘图使用同一文件。"""
    default = Path(rospkg.RosPack().get_path("slam")) / "bag" / "pc_imu.bag"
    return rospy.get_param("~bag_path", str(default)) if rospy.core.is_initialized() else str(default)


def main2():
    """按录制时间发布前 3000 条消息，此后按回车逐条发布。"""
    rospy.init_node('bag_player', anonymous=True)
    publishers = {}
    with rosbag.Bag(bag_path()) as bag:
        start_stamp = bag.get_start_time()
        start_wall = time.monotonic()
        for i, (topic, msg, stamp) in enumerate(bag.read_messages()):
            if rospy.is_shutdown():
                break
            if topic not in publishers:
                publishers[topic] = rospy.Publisher(topic, type(msg), queue_size=50)
            if i >= 3000:
                input("按回车发布下一条消息...")
            else:
                delay = start_wall + stamp.to_sec() - start_stamp - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            publishers[topic].publish(msg)


def read_imu_data(bag_file):
    # 初始化位置和时间列表
    times = []
    accelerations_x = []
    accelerations_y = []

    # 读取 bag 文件中的 IMU 数据
    with rosbag.Bag(bag_file, 'r') as bag:
        for topic, msg, t in bag.read_messages(topics=['/imu/data']):
            times.append(t.to_sec())
            accelerations_x.append(msg.linear_acceleration.x)
            accelerations_y.append(msg.linear_acceleration.y)

    return np.array(times), np.array(accelerations_x), np.array(accelerations_y)

def predict_position(times, accelerations_x, accelerations_y):
    # 计算速度变化
    velocities_x = cumtrapz(accelerations_x, x=times, initial=0)
    velocities_y = cumtrapz(accelerations_y, x=times, initial=0)

    # 计算位置变化
    positions_x = cumtrapz(velocities_x, x=times, initial=0)
    positions_y = cumtrapz(velocities_y, x=times, initial=0)

    return positions_x, positions_y

def plot_positions(times, positions_x, positions_y):
    plt.figure()

    # 绘制位置变化曲线
    plt.plot(positions_y, positions_x)
    plt.xlabel('Position Y (m)')
    plt.ylabel('Position X (m)')
    plt.show()

def main():
    bag_file = bag_path()
    times, accelerations_x, accelerations_y = read_imu_data(bag_file)
    positions_x, positions_y = predict_position(times, accelerations_x, accelerations_y)

    # 绘制位置变化曲线
    plot_positions(times, positions_x, positions_y)

if __name__ == '__main__':
    main2()

