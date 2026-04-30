#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "acceleration_segment_selector.hpp"
#include "table_change_segment_selector.hpp"

namespace rmcs_aftereffect_visualization {

class VisualizationCore
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    VisualizationCore()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , logger_(get_logger()) {
        input_path_ = "data";
        output_directory_ = "rmcs_aftereffect_visualization_output";
        output_basename_ = "rmcs_aftereffect_visualization";
        batch_tag_ = make_timestamp_string();

        image_width_ = get_parameter_or<int64_t>("image_width", 2400);
        image_height_ = get_parameter_or<int64_t>("image_height", 1200);
        run_once_ = true;

        register_output("/dart/aftereffect/visualization/generated", generated_, false);
        register_output("/dart/aftereffect/visualization/segment_count", segment_count_, 0);
    }

    void update() override {
        if (run_once_ && attempted_) {
            return;
        }

        attempted_ = true;
        *generated_ = generate_visualizations();
    }

private:
    struct OutputTarget {
        std::filesystem::path directory;
        std::string basename;
    };

    struct InputJob {
        std::filesystem::path input_file;
        OutputTarget output_target;
    };

    struct SeriesDefinition {
        std::string_view column_name;
        std::string_view label;
        cv::Scalar color;
    };

    struct PanelTemplate {
        std::string_view title;
        std::string_view unit;
        std::vector<SeriesDefinition> series;
    };

    struct DatasetLayout {
        std::string_view overview_title;
        const std::vector<PanelTemplate>* panel_templates = nullptr;
        TableChangeSelectorOptions change_selector_options{};
        bool split_on_static_ranges = false;
    };

    struct PlotSeries {
        std::string label;
        std::string column_name;
        cv::Scalar color;
        std::vector<double> values;
        bool has_variation = false;
    };

    struct PlotPanel {
        std::string title;
        std::string unit;
        std::vector<PlotSeries> series;
        bool has_variation = false;
    };

    struct OverviewPlotData {
        size_t row_count = 0;
        size_t first_seq = 0;
        size_t last_seq = 0;
        std::string first_timestamp;
        std::string last_timestamp;
        std::vector<PlotPanel> panels;
        size_t total_series_count = 0;
        size_t varying_series_count = 0;
        bool has_valid_variation = false;
    };

    struct TableSegment {
        MarkdownTable table;
        std::string title;
        std::string output_suffix;
    };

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

    std::string make_output_basename(const std::string& base_name) const {
        if (base_name.empty()) {
            return batch_tag_;
        }
        return base_name + "_" + batch_tag_;
    }

    static const std::vector<PanelTemplate>& imu_panel_templates() {
        static const std::vector<PanelTemplate> templates{
            PanelTemplate{
                          .title = "Orientation",
                          .unit = "deg",
                          .series =
                          {
                          SeriesDefinition{"roll_deg", "roll", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"pitch_deg", "pitch", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"yaw_deg", "yaw", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "Angular Velocity",
                          .unit = "dps",
                          .series =
                          {
                          SeriesDefinition{"gx_dps", "gx", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"gy_dps", "gy", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"gz_dps", "gz", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "Angular Acceleration",
                          .unit = "dps^2",
                          .series =
                          {
                          SeriesDefinition{"alpha_x_dps2", "ax", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"alpha_y_dps2", "ay", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"alpha_z_dps2", "az", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "Body Velocity",
                          .unit = "m/s",
                          .series =
                          {
                          SeriesDefinition{"v_body_x_mps", "vx", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"v_body_y_mps", "vy", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"v_body_z_mps", "vz", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "Body Acceleration",
                          .unit = "m/s^2",
                          .series =
                          {
                          SeriesDefinition{"a_body_x_mps2", "ax", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"a_body_y_mps2", "ay", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"a_body_z_mps2", "az", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "World Velocity",
                          .unit = "m/s",
                          .series =
                          {
                          SeriesDefinition{"v_world_x_mps", "vx", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"v_world_y_mps", "vy", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"v_world_z_mps", "vz", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "World Acceleration",
                          .unit = "m/s^2",
                          .series =
                          {
                          SeriesDefinition{"a_world_x_mps2", "ax", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"a_world_y_mps2", "ay", cv::Scalar{58, 148, 73}},
                          SeriesDefinition{"a_world_z_mps2", "az", cv::Scalar{193, 74, 52}},
                          }, },
            PanelTemplate{
                          .title = "Speed Magnitude",
                          .unit = "m/s",
                          .series =
                          {
                          SeriesDefinition{"speed_mps", "speed", cv::Scalar{160, 98, 214}},
                          }, },
            PanelTemplate{
                          .title = "Acceleration Magnitude",
                          .unit = "m/s^2",
                          .series =
                          {
                          SeriesDefinition{"accel_mag_mps2", "amag", cv::Scalar{160, 98, 214}},
                          }, },
        };
        return templates;
    }

    static const std::vector<PanelTemplate>& force_panel_templates() {
        static const std::vector<PanelTemplate> templates{
            PanelTemplate{
                          .title = "Force Sensor",
                          .unit = "g",
                          .series =
                          {
                          SeriesDefinition{"通道1力值(g)", "ch1", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"通道2力值(g)", "ch2", cv::Scalar{58, 148, 73}},
                          }, },
            PanelTemplate{
                          .title = "Belt Displacement",
                          .unit = "m",
                          .series =
                          {
                          SeriesDefinition{"左传送带位移(m)", "left belt", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"右传送带位移(m)", "right belt", cv::Scalar{58, 148, 73}},
                          }, },
            PanelTemplate{
                          .title = "Screw Displacement",
                          .unit = "m",
                          .series =
                          {
                          SeriesDefinition{"丝杆位移(m)", "screw", cv::Scalar{193, 74, 52}},
                          }, },
        };
        return templates;
    }

    static const std::vector<PanelTemplate>& legacy_force_panel_templates() {
        static const std::vector<PanelTemplate> templates{
            PanelTemplate{
                          .title = "Force Sensor",
                          .unit = "g",
                          .series =
                          {
                          SeriesDefinition{"通道1力值(g)", "ch1", cv::Scalar{224, 119, 42}},
                          SeriesDefinition{"通道2力值(g)", "ch2", cv::Scalar{58, 148, 73}},
                          }, },
            PanelTemplate{
                          .title = "Belt Displacement",
                          .unit = "m",
                          .series =
                          {
                          SeriesDefinition{"传送带位移(m)", "belt", cv::Scalar{224, 119, 42}},
                          }, },
            PanelTemplate{
                          .title = "Screw Displacement",
                          .unit = "m",
                          .series =
                          {
                          SeriesDefinition{"丝杆位移(m)", "screw", cv::Scalar{193, 74, 52}},
                          }, },
        };
        return templates;
    }

    static bool values_differ(double lhs, double rhs) { return std::abs(lhs - rhs) > 1e-9; }

    static bool
        column_has_numeric_samples(const MarkdownTable& table, std::string_view column_name) {
        for (size_t row_index = 0; row_index < table.rows.size(); ++row_index) {
            const auto value = table.numeric_value(row_index, column_name);
            if (value && std::isfinite(*value)) {
                return true;
            }
        }
        return false;
    }

    static std::optional<DatasetLayout> resolve_dataset_layout(const MarkdownTable& table) {
        const bool has_imu_columns = table.has_column("roll_deg") || table.has_column("gx_dps")
                                  || table.has_column("alpha_x_dps2")
                                  || table.has_column("a_body_x_mps2");
        if (has_imu_columns) {
            return DatasetLayout{
                .overview_title = "Aftereffect Motion Overview",
                .panel_templates = &imu_panel_templates(),
            };
        }

        const bool has_force_core = table.has_column("通道1力值(g)")
                                 && table.has_column("通道2力值(g)")
                                 && table.has_column("丝杆位移(m)");
        if (!has_force_core) {
            return std::nullopt;
        }

        const bool has_average_belt_column = table.has_column("传送带位移(m)");
        const bool has_left_belt_column = table.has_column("左传送带位移(m)");
        const bool has_right_belt_column = table.has_column("右传送带位移(m)");
        const bool has_left_belt_samples =
            has_left_belt_column && column_has_numeric_samples(table, "左传送带位移(m)");
        const bool has_right_belt_samples =
            has_right_belt_column && column_has_numeric_samples(table, "右传送带位移(m)");

        if (has_left_belt_column && has_right_belt_column
            && (has_left_belt_samples || has_right_belt_samples || !has_average_belt_column)) {
            return DatasetLayout{
                .overview_title = "Aftereffect Force Recording Overview",
                .panel_templates = &force_panel_templates(),
                .split_on_static_ranges = true,
            };
        }

        if (has_average_belt_column) {
            return DatasetLayout{
                .overview_title = "Aftereffect Force Recording Overview",
                .panel_templates = &legacy_force_panel_templates(),
                .split_on_static_ranges = true,
            };
        }

        return std::nullopt;
    }

    static OverviewPlotData
        build_overview_plot_data(const MarkdownTable& table, const DatasetLayout& layout) {
        OverviewPlotData plot;
        plot.row_count = table.rows.size();
        if (table.rows.empty()) {
            return plot;
        }

        plot.first_seq = table.seq(0).value_or(1);
        plot.last_seq = table.seq(table.rows.size() - 1).value_or(table.rows.size());
        plot.first_timestamp = std::string{table.timestamp(0).value_or("")};
        plot.last_timestamp = std::string{table.timestamp(table.rows.size() - 1).value_or("")};

        if (layout.panel_templates == nullptr) {
            return plot;
        }

        for (const auto& panel_template : *layout.panel_templates) {
            PlotPanel panel{
                .title = std::string{panel_template.title},
                .unit = std::string{panel_template.unit},
                .series = {},
            };

            for (const auto& series_definition : panel_template.series) {
                if (!table.has_column(series_definition.column_name)) {
                    continue;
                }

                PlotSeries series{
                    .label = std::string{series_definition.label},
                    .column_name = std::string{series_definition.column_name},
                    .color = series_definition.color,
                    .values = {},
                };
                series.values.reserve(table.rows.size());

                bool has_numeric_sample = false;
                double previous_value = 0.0;
                bool previous_value_valid = false;

                for (size_t row_index = 0; row_index < table.rows.size(); ++row_index) {
                    const auto value =
                        table.numeric_value(row_index, series_definition.column_name);
                    if (!value || !std::isfinite(*value)) {
                        series.values.emplace_back(std::numeric_limits<double>::quiet_NaN());
                        continue;
                    }

                    series.values.emplace_back(*value);
                    has_numeric_sample = true;

                    if (previous_value_valid && values_differ(previous_value, *value)) {
                        series.has_variation = true;
                    }
                    previous_value = *value;
                    previous_value_valid = true;
                }

                if (!has_numeric_sample) {
                    continue;
                }

                panel.has_variation = panel.has_variation || series.has_variation;
                plot.varying_series_count += series.has_variation ? 1 : 0;
                panel.series.emplace_back(std::move(series));
            }

            if (panel.series.empty()) {
                continue;
            }

            plot.total_series_count += panel.series.size();
            plot.panels.emplace_back(std::move(panel));
        }

        plot.has_valid_variation = plot.varying_series_count > 0;
        return plot;
    }

    static MarkdownTable
        slice_table(const MarkdownTable& table, size_t begin_index, size_t end_index) {
        MarkdownTable sliced{
            .header = table.header,
            .column_index = table.column_index,
            .divider_line = table.divider_line,
            .rows = {},
        };

        if (table.rows.empty() || begin_index > end_index || begin_index >= table.rows.size()) {
            return sliced;
        }

        end_index = std::min(end_index, table.rows.size() - 1);
        sliced.rows.reserve(end_index - begin_index + 1);
        for (size_t row_index = begin_index; row_index <= end_index; ++row_index) {
            sliced.rows.emplace_back(table.rows[row_index]);
        }
        return sliced;
    }

    static std::string make_segment_suffix(size_t segment_index) {
        std::ostringstream stream;
        stream << "segment_" << std::setw(3) << std::setfill('0') << segment_index;
        return stream.str();
    }

    static std::string build_plot_title(
        std::string_view source_name, std::string_view overview_title,
        std::optional<size_t> segment_index = std::nullopt) {
        std::ostringstream stream;
        if (!source_name.empty()) {
            stream << source_name << ' ';
        }
        stream << overview_title;
        if (segment_index) {
            stream << " Segment " << std::setw(3) << std::setfill('0') << *segment_index;
        }
        return stream.str();
    }

    static std::vector<TableSegment> build_segments(
        const MarkdownTable& table, const DatasetLayout& layout, std::string_view source_name) {
        if (!layout.split_on_static_ranges) {
            return std::vector<TableSegment>{
                TableSegment{
                             .table = table,
                             .title = build_plot_title(source_name, layout.overview_title),
                             .output_suffix = "overview",
                             },
            };
        }

        std::vector<TableSegment> segments;
        const auto selection = select_table_change_segments(table, layout.change_selector_options);
        segments.reserve(selection.segments.size());

        for (size_t segment_index = 0; segment_index < selection.segments.size(); ++segment_index) {
            const auto& range = selection.segments[segment_index];
            segments.emplace_back(
                TableSegment{
                    .table = slice_table(table, range.begin_index, range.end_index),
                    .title =
                        build_plot_title(source_name, layout.overview_title, segment_index + 1),
                    .output_suffix = make_segment_suffix(segment_index + 1),
                });
        }

        return segments;
    }

    static std::string format_value(double value) {
        std::ostringstream stream;
        stream << std::fixed << std::setprecision(3) << value;
        return stream.str();
    }

    static void draw_panel(
        cv::Mat& canvas, const PlotPanel& panel, int panel_left, int panel_right, int panel_top,
        int panel_bottom) {
        cv::rectangle(
            canvas, cv::Point{panel_left, panel_top}, cv::Point{panel_right, panel_bottom},
            cv::Scalar{255, 255, 255}, cv::FILLED);
        cv::rectangle(
            canvas, cv::Point{panel_left, panel_top}, cv::Point{panel_right, panel_bottom},
            cv::Scalar{88, 88, 88}, 1, cv::LINE_AA);

        const int header_height = 32;
        const int plot_left = panel_left + 80;
        const int plot_right = panel_right - 18;
        const int plot_top = panel_top + header_height;
        const int plot_bottom = panel_bottom - 18;

        double min_value = std::numeric_limits<double>::infinity();
        double max_value = -std::numeric_limits<double>::infinity();
        for (const auto& series : panel.series) {
            for (const double value : series.values) {
                if (!std::isfinite(value)) {
                    continue;
                }
                min_value = std::min(min_value, value);
                max_value = std::max(max_value, value);
            }
        }

        if (!std::isfinite(min_value) || !std::isfinite(max_value)) {
            min_value = -1.0;
            max_value = 1.0;
        }

        if (std::abs(max_value - min_value) < 1e-9) {
            const double padding = std::max(1.0, std::abs(min_value) * 0.1 + 1.0);
            min_value -= padding;
            max_value += padding;
        } else {
            const double padding = (max_value - min_value) * 0.12;
            min_value -= padding;
            max_value += padding;
        }

        const auto y_from_value = [&](double value) -> int {
            const double ratio = (value - min_value) / (max_value - min_value);
            return plot_bottom - static_cast<int>(std::lround(ratio * (plot_bottom - plot_top)));
        };

        for (int grid_index = 0; grid_index <= 4; ++grid_index) {
            const double ratio = static_cast<double>(grid_index) / 4.0;
            const int y =
                plot_top + static_cast<int>(std::lround(ratio * (plot_bottom - plot_top)));
            cv::line(
                canvas, cv::Point{plot_left, y}, cv::Point{plot_right, y},
                cv::Scalar{232, 232, 232}, 1, cv::LINE_AA);
        }

        if (min_value < 0.0 && max_value > 0.0) {
            const int zero_y = y_from_value(0.0);
            cv::line(
                canvas, cv::Point{plot_left, zero_y}, cv::Point{plot_right, zero_y},
                cv::Scalar{210, 210, 210}, 1, cv::LINE_AA);
        }

        cv::putText(
            canvas, panel.title + " [" + panel.unit + "]",
            cv::Point{panel_left + 12, panel_top + 22}, cv::FONT_HERSHEY_SIMPLEX, 0.58,
            cv::Scalar{34, 34, 34}, 1, cv::LINE_AA);

        const int legend_entry_width = 82;
        int legend_x = plot_right - static_cast<int>(panel.series.size()) * legend_entry_width;
        legend_x = std::max(legend_x, panel_left + 220);
        for (const auto& series : panel.series) {
            cv::line(
                canvas, cv::Point{legend_x, panel_top + 18},
                cv::Point{legend_x + 22, panel_top + 18}, series.color, 2, cv::LINE_AA);
            cv::putText(
                canvas, series.label, cv::Point{legend_x + 28, panel_top + 23},
                cv::FONT_HERSHEY_SIMPLEX, 0.48, series.color, 1, cv::LINE_AA);
            legend_x += legend_entry_width;
        }

        cv::putText(
            canvas, format_value(max_value), cv::Point{12, plot_top + 4}, cv::FONT_HERSHEY_SIMPLEX,
            0.48, cv::Scalar{102, 102, 102}, 1, cv::LINE_AA);
        cv::putText(
            canvas, format_value(min_value), cv::Point{12, plot_bottom}, cv::FONT_HERSHEY_SIMPLEX,
            0.48, cv::Scalar{102, 102, 102}, 1, cv::LINE_AA);

        for (const auto& series : panel.series) {
            if (series.values.empty()) {
                continue;
            }

            std::vector<double> normalized_values;
            normalized_values.reserve(series.values.size());
            for (const double value : series.values) {
                normalized_values.emplace_back(value);
            }

            std::vector<cv::Point> contiguous_points;
            contiguous_points.reserve(normalized_values.size());

            const auto x_from_index = [&](size_t index) -> int {
                if (normalized_values.size() <= 1) {
                    return plot_left;
                }
                const double ratio =
                    static_cast<double>(index) / static_cast<double>(normalized_values.size() - 1);
                return plot_left + static_cast<int>(std::lround(ratio * (plot_right - plot_left)));
            };

            const auto flush_points = [&] {
                if (contiguous_points.size() >= 2) {
                    cv::polylines(canvas, contiguous_points, false, series.color, 2, cv::LINE_AA);
                } else if (contiguous_points.size() == 1) {
                    cv::circle(canvas, contiguous_points.front(), 3, series.color, cv::FILLED);
                }
                contiguous_points.clear();
            };

            for (size_t index = 0; index < normalized_values.size(); ++index) {
                const double value = normalized_values[index];
                if (!std::isfinite(value)) {
                    flush_points();
                    continue;
                }
                contiguous_points.emplace_back(x_from_index(index), y_from_value(value));
            }

            flush_points();
        }
    }

    cv::Mat render_overview_plot(const OverviewPlotData& plot, std::string_view title) const {
        const int width = std::max<int>(900, static_cast<int>(image_width_));
        const int requested_height = std::max<int>(520, static_cast<int>(image_height_));

        constexpr int header_height = 88;
        constexpr int footer_height = 58;
        constexpr int panel_gap = 22;
        constexpr int min_panel_height = 165;
        const int panel_count = std::max<int>(1, static_cast<int>(plot.panels.size()));
        const int computed_height = header_height + footer_height + panel_count * min_panel_height
                                  + (panel_count - 1) * panel_gap;
        const int height = std::max(requested_height, computed_height);

        cv::Mat canvas{
            height, width, CV_8UC3, cv::Scalar{246, 244, 240}
        };

        const std::string resolved_title =
            title.empty() ? std::string{"Aftereffect Overview"} : std::string{title};

        cv::putText(
            canvas, resolved_title, cv::Point{36, 38}, cv::FONT_HERSHEY_SIMPLEX, 0.92,
            cv::Scalar{30, 30, 30}, 2, cv::LINE_AA);

        std::ostringstream info_stream;
        info_stream << "rows=" << plot.row_count << "  seq=[" << plot.first_seq << ","
                    << plot.last_seq << "]  panels=" << plot.panels.size()
                    << "  varying_series=" << plot.varying_series_count << "/"
                    << plot.total_series_count;
        cv::putText(
            canvas, info_stream.str(), cv::Point{36, 68}, cv::FONT_HERSHEY_SIMPLEX, 0.54,
            cv::Scalar{86, 86, 86}, 1, cv::LINE_AA);

        constexpr int panel_left = 36;
        constexpr int panel_right_margin = 36;
        const int usable_height =
            height - header_height - footer_height - (panel_count - 1) * panel_gap;
        const int panel_height = usable_height / panel_count;

        for (size_t panel_index = 0; panel_index < plot.panels.size(); ++panel_index) {
            const int top =
                header_height + static_cast<int>(panel_index) * (panel_height + panel_gap);
            const int bottom = top + panel_height - 1;
            draw_panel(
                canvas, plot.panels[panel_index], panel_left, width - panel_right_margin, top,
                bottom);
        }

        cv::putText(
            canvas, plot.first_timestamp, cv::Point{36, height - 22}, cv::FONT_HERSHEY_SIMPLEX,
            0.45, cv::Scalar{96, 96, 96}, 1, cv::LINE_AA);

        std::ostringstream tail_stream;
        tail_stream << plot.last_timestamp << "  last_seq=" << plot.last_seq;
        cv::putText(
            canvas, tail_stream.str(), cv::Point{width - 420, height - 22},
            cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar{96, 96, 96}, 1, cv::LINE_AA);

        return canvas;
    }

    static std::filesystem::path
        build_output_path(const OutputTarget& output_target, std::string_view suffix) {
        std::ostringstream filename;
        filename << output_target.basename;
        if (!suffix.empty()) {
            filename << '_' << suffix;
        }
        filename << ".png";
        return output_target.directory / filename.str();
    }

    bool ensure_output_directory(const OutputTarget& output_target) const {
        std::error_code error;
        std::filesystem::create_directories(output_target.directory, error);
        if (!error) {
            return true;
        }

        RCLCPP_ERROR(
            logger_, "[VisualizationCore] Failed to create output directory '%s': %s",
            output_target.directory.string().c_str(), error.message().c_str());
        return false;
    }

    int64_t save_overview_png(
        const OverviewPlotData& plot, const OutputTarget& output_target,
        std::string_view output_suffix, std::string_view title) const {
        if (plot.panels.empty()) {
            RCLCPP_WARN(
                logger_,
                "[VisualizationCore] '%s' does not contain supported motion columns. Skip.",
                std::string{title}.c_str());
            return 0;
        }

        if (!ensure_output_directory(output_target)) {
            return 0;
        }

        const auto output_path = build_output_path(output_target, output_suffix);
        const auto image = render_overview_plot(plot, title);
        if (!cv::imwrite(output_path.string(), image)) {
            RCLCPP_ERROR(
                logger_, "[VisualizationCore] Failed to write png '%s'.",
                output_path.string().c_str());
            return 0;
        }

        RCLCPP_INFO(
            logger_, "[VisualizationCore] Saved overview png to %s", output_path.string().c_str());
        return 1;
    }

    std::filesystem::path resolve_input_path() const {
        std::filesystem::path candidate{input_path_};
        if (candidate.empty()) {
            return candidate;
        }

        std::error_code error;
        if (candidate.is_absolute() || std::filesystem::exists(candidate, error)) {
            return candidate;
        }

        try {
            const auto share_directory =
                ament_index_cpp::get_package_share_directory("rmcs_aftereffect_visualization");
            const auto package_candidate = std::filesystem::path{share_directory} / candidate;
            error.clear();
            if (std::filesystem::exists(package_candidate, error)) {
                return package_candidate;
            }
        } catch (const std::exception&) {}

        return candidate;
    }

    std::vector<InputJob> build_input_jobs() const {
        std::vector<InputJob> jobs;
        const auto resolved_input_path = resolve_input_path();

        std::error_code error;
        if (!std::filesystem::exists(resolved_input_path, error)) {
            RCLCPP_ERROR(
                logger_, "[VisualizationCore] Input path '%s' does not exist.",
                resolved_input_path.string().c_str());
            return jobs;
        }

        if (std::filesystem::is_regular_file(resolved_input_path, error)) {
            jobs.emplace_back(
                InputJob{
                    .input_file = resolved_input_path,
                    .output_target =
                        OutputTarget{
                                     .directory = std::filesystem::path{output_directory_} / batch_tag_,
                                     .basename = make_output_basename(
                                output_basename_.empty() ? resolved_input_path.stem().string()
                                                         : output_basename_),
                                     },
            });
            return jobs;
        }

        if (!std::filesystem::is_directory(resolved_input_path, error)) {
            RCLCPP_ERROR(
                logger_,
                "[VisualizationCore] Input path '%s' is neither a markdown file nor a directory.",
                resolved_input_path.string().c_str());
            return jobs;
        }

        std::vector<std::filesystem::path> markdown_files;
        for (const auto& entry : std::filesystem::directory_iterator{resolved_input_path}) {
            if (!entry.is_regular_file()) {
                continue;
            }
            if (entry.path().extension() != ".md") {
                continue;
            }
            markdown_files.emplace_back(entry.path());
        }

        std::sort(markdown_files.begin(), markdown_files.end());
        if (markdown_files.empty()) {
            RCLCPP_ERROR(
                logger_, "[VisualizationCore] No markdown files were found under '%s'.",
                resolved_input_path.string().c_str());
            return jobs;
        }

        for (const auto& markdown_file : markdown_files) {
            jobs.emplace_back(
                InputJob{
                    .input_file = markdown_file,
                    .output_target =
                        OutputTarget{
                                     .directory = std::filesystem::path{output_directory_} / batch_tag_
                                       / markdown_file.stem(),
                                     .basename = make_output_basename(
                                output_basename_.empty() ? markdown_file.stem().string()
                                                         : output_basename_),
                                     },
            });
        }

        return jobs;
    }

    int64_t generate_visualizations_for_file(const InputJob& job) {
        const auto parse_result = load_markdown_table(job.input_file);
        if (!parse_result) {
            RCLCPP_WARN(
                logger_, "[VisualizationCore] Failed to load input table '%s': %s",
                job.input_file.string().c_str(), parse_result.error_message.c_str());
            return 0;
        }

        const auto layout = resolve_dataset_layout(parse_result.table);
        if (!layout) {
            RCLCPP_WARN(
                logger_,
                "[VisualizationCore] '%s' does not contain supported IMU or force-recording "
                "columns. Skip.",
                job.input_file.string().c_str());
            return 0;
        }

        const auto segments =
            build_segments(parse_result.table, *layout, job.input_file.stem().string());
        if (segments.empty()) {
            RCLCPP_WARN(
                logger_,
                "[VisualizationCore] All monitored series are unchanged in '%s'. Skip invalid "
                "file.",
                job.input_file.string().c_str());
            return 0;
        }

        int64_t saved_count = 0;
        for (const auto& segment : segments) {
            const auto plot = build_overview_plot_data(segment.table, *layout);
            if (plot.total_series_count == 0) {
                continue;
            }
            if (!plot.has_valid_variation) {
                continue;
            }

            saved_count +=
                save_overview_png(plot, job.output_target, segment.output_suffix, segment.title);
        }

        RCLCPP_INFO(
            logger_, "[VisualizationCore] Generated %ld overview png(s) from '%s'.", saved_count,
            job.input_file.string().c_str());
        return saved_count;
    }

    bool generate_visualizations() {
        const auto jobs = build_input_jobs();
        if (jobs.empty()) {
            *segment_count_ = 0;
            return false;
        }

        int64_t total_saved_count = 0;
        for (const auto& job : jobs) {
            total_saved_count += generate_visualizations_for_file(job);
        }

        *segment_count_ = total_saved_count;
        RCLCPP_INFO(
            logger_, "[VisualizationCore] Generated %ld png files from %zu markdown input(s).",
            total_saved_count, jobs.size());
        return total_saved_count > 0;
    }

    rclcpp::Logger logger_;

    OutputInterface<bool> generated_;
    OutputInterface<int64_t> segment_count_;

    std::string input_path_;
    std::string output_directory_;
    std::string output_basename_;
    std::string batch_tag_;
    int64_t image_width_;
    int64_t image_height_;
    bool run_once_{true};
    bool attempted_{false};
};

} // namespace rmcs_aftereffect_visualization

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_aftereffect_visualization::VisualizationCore, rmcs_executor::Component)
