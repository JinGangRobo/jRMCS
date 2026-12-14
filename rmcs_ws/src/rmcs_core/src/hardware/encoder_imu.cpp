// 编码器 IMU（台架测试用）
//
// 用电机编码器速度构造一个“虚拟 IMU 速度”，做低通滤波后输出。
// 不输出 /tf，不依赖 rmcs_description。
//
// 输入：/gimbal/yaw/velocity、/gimbal/pitch/velocity
// 输出：/gimbal/yaw/velocity_imu、/gimbal/pitch/velocity_imu
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "filter/low_pass_filter.hpp"

namespace rmcs_core::hardware {

class EncoderImu
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    EncoderImu()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)} {

        register_input("/gimbal/yaw/velocity", yaw_velocity_);
        register_input("/gimbal/pitch/velocity", pitch_velocity_);

        register_output("/gimbal/yaw/velocity_imu", yaw_velocity_imu_, 0.0);
        register_output("/gimbal/pitch/velocity_imu", pitch_velocity_imu_, 0.0);
    }

    void update() override {
        if (!yaw_velocity_.ready() || !pitch_velocity_.ready())
            return;

        *yaw_velocity_imu_ = yaw_filter_.update(*yaw_velocity_);
        *pitch_velocity_imu_ = pitch_filter_.update(*pitch_velocity_);
    }

private:
    InputInterface<double> yaw_velocity_;
    InputInterface<double> pitch_velocity_;

    OutputInterface<double> yaw_velocity_imu_;
    OutputInterface<double> pitch_velocity_imu_;

    filter::LowPassFilter<> yaw_filter_{8.0f, 1000.0f};
    filter::LowPassFilter<> pitch_filter_{4.0f, 1000.0f};
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::EncoderImu, rmcs_executor::Component)
