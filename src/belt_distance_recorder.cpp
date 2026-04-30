#include <cstdint>
#include <limits>

#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "sampling_divider.hpp"

namespace rmcs_aftereffect_visualization {

class BeltDistanceRecorder
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    BeltDistanceRecorder()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger()) {
        belt_pulley_radius_m_ = 0.0195;
        sampling_divider_ = SamplingDivider{
            get_parameter_or("sampling_divider", int64_t{1})
        };

        register_input("/dart/drive_belt/left/angle", left_belt_angle_);
        register_input("/dart/drive_belt/right/angle", right_belt_angle_);
        register_input("/dart/manager/belt/zero_calibration", belt_zero_calibration_, false);
        register_output(
            "/dart/aftereffect/belt_distance/left", left_belt_distance_m_,
            std::numeric_limits<double>::quiet_NaN());
        register_output(
            "/dart/aftereffect/belt_distance/right", right_belt_distance_m_,
            std::numeric_limits<double>::quiet_NaN());
        register_output(
            "/dart/aftereffect/belt_distance", belt_distance_m_,
            std::numeric_limits<double>::quiet_NaN());

        RCLCPP_INFO(
            logger_, "[BeltDistanceRecorder] radius=%.4f m/rad, sampling_divider=%ld",
            belt_pulley_radius_m_, sampling_divider_.value());
    }

    void update() override {
        if (!left_belt_angle_.ready() || !right_belt_angle_.ready()) {
            return;
        }

        if (belt_zero_calibration_.ready() && *belt_zero_calibration_) {
            calibrate_zero_position();
        }

        if (!zero_initialized_) {
            return;
        }

        const double left_relative_angle = *left_belt_angle_ - left_zero_offset_;
        const double right_relative_angle = *right_belt_angle_ - right_zero_offset_;

        // 保持与 launch_setting / belt_constant_velocity_move_action 同一映射：
        // 角度增大方向对应同步带下行，因此距离也保持“下正上负”。
        const double left_belt_distance = left_relative_angle * belt_pulley_radius_m_;
        const double right_belt_distance = right_relative_angle * belt_pulley_radius_m_;
        const double belt_distance = (left_belt_distance + right_belt_distance) / 2.0;
        if (!sampling_divider_.should_sample_now()) {
            return;
        }

        *left_belt_distance_m_ = left_belt_distance;
        *right_belt_distance_m_ = right_belt_distance;
        *belt_distance_m_ = belt_distance;
    }

private:
    template <typename T>
    T get_parameter_or(const char* name, T default_value) const {
        if (has_parameter(name)) {
            return get_parameter(name).get_value<T>();
        }
        return default_value;
    }

    void calibrate_zero_position() {
        left_zero_offset_ = *left_belt_angle_;
        right_zero_offset_ = *right_belt_angle_;
        zero_initialized_ = true;
        *left_belt_distance_m_ = 0.0;
        *right_belt_distance_m_ = 0.0;
        *belt_distance_m_ = 0.0;
    }

    rclcpp::Logger logger_;

    InputInterface<double> left_belt_angle_;
    InputInterface<double> right_belt_angle_;
    InputInterface<bool> belt_zero_calibration_;

    OutputInterface<double> left_belt_distance_m_;
    OutputInterface<double> right_belt_distance_m_;
    OutputInterface<double> belt_distance_m_;

    double belt_pulley_radius_m_{0.0195};
    double left_zero_offset_{0.0};
    double right_zero_offset_{0.0};
    bool zero_initialized_{false};
    SamplingDivider sampling_divider_{1};
};

} // namespace rmcs_aftereffect_visualization

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_aftereffect_visualization::BeltDistanceRecorder, rmcs_executor::Component)
