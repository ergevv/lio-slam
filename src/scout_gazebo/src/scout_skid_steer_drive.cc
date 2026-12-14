#include <gazebo_plugins/gazebo_ros_skid_steer_drive.h>

namespace gazebo
{
    // 复用 Noetic 四轮滑移控制器的运动和里程计实现。
    class ScoutSkidSteerDrive final : public GazeboRosSkidSteerDrive
    {
    public:
        // 记下控制器成功启动的状态，只有启动过的回调线程才需要停止。
        void Load(physics::ModelPtr model, sdf::ElementPtr config) override
        {
            GazeboRosSkidSteerDrive::Load(model, config);
            loaded_ = ros::isInitialized();
        }

        // 在基类释放 ROS 节点和回调队列前，注销订阅并等待速度回调线程退出。
        ~ScoutSkidSteerDrive() override
        {
            if (loaded_)
                FiniChild();
        }

    private:
        bool loaded_ = false;
    };

    GZ_REGISTER_MODEL_PLUGIN(ScoutSkidSteerDrive)
}
