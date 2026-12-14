#!/usr/bin/env python3
from pathlib import Path
import rospkg
import rosbag
import rospy
import threading
import time
from pynput import keyboard
import genpy.message

class BagPlayer:
    def __init__(self, bag_file):
        """打开调试录包并为包内各个话题建立发布者。"""
        self.bag_file = bag_file
        self.bag = rosbag.Bag(self.bag_file)
        self.topics = self.bag.get_type_and_topic_info()[1].keys()
        self.publishers = {topic: rospy.Publisher(topic, self.get_message_class(topic), queue_size=10) for topic in self.topics}
        self.messages = list(self.bag.read_messages())
        self.current_index = 0
        self.running = False
        self.thread = None
        self.lock = threading.Lock()

    def get_message_class(self, topic):
        """根据录包元数据选择话题实际使用的消息类型。"""
        _, topic_names = self.bag.get_type_and_topic_info()
        topic_type = topic_names[topic].msg_type
        return genpy.message.get_message_class(topic_type)

    def start(self):
        """从当前位置启动唯一的回放线程。"""
        if self.thread is not None and self.thread.is_alive():
            return
        self.running = True
        self.thread = threading.Thread(target=self.run)
        self.thread.start()

    def stop(self):
        """等待回放线程结束，允许在开始之前停止或重置。"""
        self.running = False
        if self.thread is not None:
            self.thread.join()

    def run(self):
        """依次发布录包消息，并允许键盘线程在消息之间暂停。"""
        while self.running and self.current_index < len(self.messages):
            with self.lock:
                if not self.running:
                    break
                topic, msg, _ = self.messages[self.current_index]
                self.publishers[topic].publish(msg)
                self.current_index += 1
            time.sleep(0.01)  # 模拟发布间隔

    def pause(self):
        """暂停线程，保留下一条消息的位置。"""
        self.stop()

    def resume(self):
        """继续播放尚未处理的消息。"""
        self.start()

    def step(self):
        """在当前位置发布一条消息。"""
        with self.lock:
            if self.current_index < len(self.messages):
                topic, msg, t = self.messages[self.current_index]
                self.publishers[topic].publish(msg)
                self.current_index += 1

    def reset(self):
        """先停止线程再回到开头，避免持锁等待线程退出。"""
        self.stop()
        with self.lock:
            self.current_index = 0

def get_number_input(prompt="请输入一个数字: "):
    while True:
        try:
            # 使用 input 函数获取用户输入
            user_input = input(prompt)
            # 尝试将输入转换为浮点数
            number = int(user_input)
            # 如果转换成功，则返回数字
            return number
        except ValueError:
            # 如果转换失败，说明输入不是有效的数字
            print("无效输入！请确保您输入的是一个数字。")


def main():
    """启动可用键盘控制的逐条回放。"""
    rospy.init_node('bag_player', anonymous=True)
    # 默认使用包内录制文件，也支持通过 _bag_path:=... 指定其他录包。
    default_bag = Path(rospkg.RosPack().get_path("slam")) / "bag" / "pc_imu.bag"
    bag_file = rospy.get_param("~bag_path", str(default_bag))
    player = BagPlayer(bag_file)

    def on_press(key):
        """把按键映射到暂停、连续播放或单步操作。"""
        try:
            key_char = key.char
            if key_char == 'p':  # 暂停
                player.pause()
            elif key_char == 'r':  # 恢复
                player.resume()
            elif key_char == 's':  # 单步播放
                player.step()
            elif key_char == 'q':  # 重头播放
                player.reset()
            elif key_char == 'b':  # 开始播放
                player.start()
            elif key_char == 'e':  # 停止播放
                player.stop()
            elif key_char == 'n':  # 播放次数
                num = get_number_input()
                for i in range(num):
                    player.step()
        except AttributeError:
            pass  # 特殊键（如 Ctrl、Shift 等）不会触发

    # 监听键盘事件
    listener = keyboard.Listener(on_press=on_press)
    listener.start()

    try:
        rospy.spin()
    finally:
        listener.stop()
        player.stop()
        player.bag.close()

if __name__ == '__main__':
    main()
