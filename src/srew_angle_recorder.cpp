#include <cmath>
#include <cstdint>
#include <limits>

#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "sampling_divider.hpp"

namespace rmcs_aftereffect_visualization {

class SrewAngleRecorder
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    SrewAngleRecorder()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger()) {
        screw_top_angle_rad_ = get_parameter("screw_top_angle_rad").as_double();
        screw_travel_per_motor_revolution_m_ =
            get_parameter("screw_travel_per_motor_revolution_m").as_double();
        screw_to_spring_ratio_ = get_parameter("screw_to_spring_ratio").as_double();
        sampling_divider_ = SamplingDivider{
            get_parameter_or("sampling_divider", int64_t{1})
        };

        register_input("/dart/force_screw_motor/angle", screw_angle_);
        register_output(
            "/dart/aftereffect/screw_displacement", screw_displacement_m_,
            std::numeric_limits<double>::quiet_NaN());
        register_output(
            "/dart/aftereffect/spring_elongation", spring_elongation_m_,
            std::numeric_limits<double>::quiet_NaN());

        RCLCPP_INFO(
            logger_, "[SrewAngleRecorder] sampling_divider=%ld", sampling_divider_.value());
    }

    void update() override {
        if (!screw_angle_.ready()) {
            return;
        }

        // 与 spring_dynamics_model 保持同一坐标约定：
        // top angle 为零点，角度增大方向对应丝杆位移/弹簧形变量增大。
        const double relative_angle = *screw_angle_ - screw_top_angle_rad_;
        const double screw_displacement =
            relative_angle * screw_travel_per_motor_revolution_m_ / (2.0 * M_PI);
        if (!sampling_divider_.should_sample_now()) {
            return;
        }

        *screw_displacement_m_ = screw_displacement;
        *spring_elongation_m_ = screw_displacement / screw_to_spring_ratio_;
    }

private:
    template <typename T>
    T get_parameter_or(const char* name, T default_value) const {
        if (has_parameter(name)) {
            return get_parameter(name).get_value<T>();
        }
        return default_value;
    }

    rclcpp::Logger logger_;

    InputInterface<double> screw_angle_;

    OutputInterface<double> screw_displacement_m_;
    OutputInterface<double> spring_elongation_m_;

    double screw_top_angle_rad_{0.0};
    double screw_travel_per_motor_revolution_m_{0.002 / 19.0};
    double screw_to_spring_ratio_{4.0};
    SamplingDivider sampling_divider_{1};
};

} // namespace rmcs_aftereffect_visualization

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_aftereffect_visualization::SrewAngleRecorder, rmcs_executor::Component)
