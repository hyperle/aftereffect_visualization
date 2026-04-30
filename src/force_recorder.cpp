#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "persistent_markdown_table_writer.hpp"

namespace rmcs_aftereffect_visualization {

class ForceRecorder
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    ForceRecorder()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger()) {
        output_directory_ = get_parameter_or(
            "output_directory", std::string{"rmcs_aftereffect_force_recording_output"});
        output_file_path_ =
            make_timestamped_path(get_parameter("output_file_path").as_string(), output_directory_);
        dart_forebody_ = get_parameter("dart_forebody").as_string();
        record_every_n_updates_ = get_parameter_or("record_every_n_updates", int64_t{1});

        register_input("/force_sensor/channel_1/weight", force_ch1_);
        register_input("/force_sensor/channel_2/weight", force_ch2_);
        register_input("/dart/manager/fire_trigger", fire_trigger_, false);
        register_input("/dart/aftereffect/belt_distance", belt_distance_, false);
        register_input("/dart/aftereffect/belt_distance/left", left_belt_distance_, false);
        register_input("/dart/aftereffect/belt_distance/right", right_belt_distance_, false);
        register_input("/dart/aftereffect/screw_displacement", screw_displacement_, false);
        register_input("/dart/aftereffect/spring_elongation", spring_elongation_, false);

        writer_.configure(
            output_file_path_, build_title(),
            {
                "seq",
                "timestamp",
                "传送带位移(m)",
                "fire_trigger",
                "总力值(g)",
                "通道1力值(g)",
                "通道2力值(g)",
                "左传送带位移(m)",
                "右传送带位移(m)",
                "丝杆位移(m)",
                "弹簧形变量(m)",
            });

        if (!writer_.prepare()) {
            RCLCPP_ERROR(
                logger_, "[ForceRecorder] Failed to prepare markdown output: %s",
                writer_.last_error().c_str());
        }

        RCLCPP_INFO(
            logger_, "[ForceRecorder] output=%s, forebody=%s, record_every_n_updates=%ld",
            output_file_path_.c_str(), dart_forebody_.c_str(), record_every_n_updates_);
    }

    void update() override {
        ++update_counter_;
        if (update_counter_ % std::max<int64_t>(int64_t{1}, record_every_n_updates_) != 0) {
            return;
        }
        record_aftereffect_data();
    }

private:
    template <typename T>
    T get_parameter_or(const char* name, T default_value) const {
        if (has_parameter(name)) {
            return get_parameter(name).get_value<T>();
        }
        return default_value;
    }

    static std::string make_timestamp_string() {
        const auto now = std::chrono::system_clock::now();
        const auto time = std::chrono::system_clock::to_time_t(now);
        const auto local_time = *std::localtime(&time);

        std::ostringstream stream;
        stream << std::put_time(&local_time, "%Y%m%d_%H%M%S");
        return stream.str();
    }

    static std::string make_timestamped_path(
        const std::string& configured_path, const std::string& output_directory) {
        std::filesystem::path output_path =
            configured_path.empty() ? std::filesystem::path{"rmcs_aftereffect_force_recording.md"}
                                    : std::filesystem::path{configured_path};

        if (!output_path.is_absolute() && !output_directory.empty()) {
            output_path = std::filesystem::path{output_directory} / output_path;
        }

        const auto timestamp = make_timestamp_string();
        const auto stem = output_path.stem().empty()
                            ? std::string{"rmcs_aftereffect_force_recording"}
                            : output_path.stem().string();
        const auto extension =
            output_path.extension().empty() ? std::string{".md"} : output_path.extension().string();

        output_path.replace_filename(stem + "_" + timestamp + extension);

        std::error_code error;
        const auto absolute_path = std::filesystem::absolute(output_path, error);
        return error ? output_path.string() : absolute_path.string();
    }

    static std::string make_sample_timestamp_string() {
        const auto now = std::chrono::system_clock::now();
        const auto time = std::chrono::system_clock::to_time_t(now);
        const auto local_time = *std::localtime(&time);
        const auto milliseconds =
            std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count()
            % 1000;

        std::ostringstream stream;
        stream << std::put_time(&local_time, "%Y-%m-%dT%H:%M:%S") << '.' << std::setw(3)
               << std::setfill('0') << milliseconds;
        return stream.str();
    }

    std::string build_title() const {
        if (dart_forebody_.empty()) {
            return "镖发射后效连续记录";
        }
        return "镖发射后效连续记录 - " + dart_forebody_;
    }

    static std::string format_double(double value, int precision = 6) {
        if (!std::isfinite(value)) {
            return "";
        }

        std::ostringstream stream;
        stream << std::fixed << std::setprecision(precision) << value;
        return stream.str();
    }

    static std::string
        format_optional_double(const InputInterface<double>& input, int precision = 6) {
        if (!input.ready()) {
            return "";
        }
        return format_double(*input, precision);
    }

    void record_aftereffect_data() {
        const int ch1_value = force_ch1_.ready() ? *force_ch1_ : 0;
        const int ch2_value = force_ch2_.ready() ? *force_ch2_ : 0;
        const int total_force_value = ch1_value + ch2_value;
        auto belt_distance = format_optional_double(belt_distance_);
        const auto left_belt_distance = format_optional_double(left_belt_distance_);
        const auto right_belt_distance = format_optional_double(right_belt_distance_);
        const auto screw_displacement = format_optional_double(screw_displacement_);
        const auto spring_elongation = format_optional_double(spring_elongation_);
        const auto fire_trigger = fire_trigger_.ready() && *fire_trigger_ ? "true" : "false";
        const auto timestamp = make_sample_timestamp_string();

        if (belt_distance.empty() && left_belt_distance_.ready() && right_belt_distance_.ready()) {
            belt_distance = format_double((*left_belt_distance_ + *right_belt_distance_) / 2.0);
        }

        ++sample_count_;

        if (!writer_.append_row(
                std::vector<std::string>{
                    std::to_string(sample_count_),
                    timestamp,
                    belt_distance,
                    fire_trigger,
                    std::to_string(total_force_value),
                    std::to_string(ch1_value),
                    std::to_string(ch2_value),
                    left_belt_distance,
                    right_belt_distance,
                    screw_displacement,
                    spring_elongation,
                })) {
            RCLCPP_WARN(
                logger_, "[ForceRecorder] Failed to append markdown row: %s",
                writer_.last_error().c_str());
            return;
        }

        // RCLCPP_INFO(
        //     logger_,
        //     "[ForceRecorder] Recorded sample #%lu: total_force=%dg, belt=%s m, screw=%s m,
        //     trigger=%s", static_cast<unsigned long>(sample_count_), total_force_value,
        //     belt_distance.empty() ? "N/A" : belt_distance.c_str(),
        //     screw_displacement.empty() ? "N/A" : screw_displacement.c_str(), fire_trigger);
    }

    rclcpp::Logger logger_;

    InputInterface<int> force_ch1_;
    InputInterface<int> force_ch2_;
    InputInterface<bool> fire_trigger_;
    InputInterface<double> belt_distance_;
    InputInterface<double> left_belt_distance_;
    InputInterface<double> right_belt_distance_;
    InputInterface<double> screw_displacement_;
    InputInterface<double> spring_elongation_;

    PersistentMarkdownTableWriter writer_;

    std::string output_file_path_;
    std::string output_directory_;
    std::string dart_forebody_;

    uint64_t sample_count_{0};
    int64_t record_every_n_updates_{1};
    int64_t update_counter_{0};
};

} // namespace rmcs_aftereffect_visualization

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_aftereffect_visualization::ForceRecorder, rmcs_executor::Component)
