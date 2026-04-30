#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace rmcs_aftereffect_visualization {

namespace detail {

inline std::string_view trim_view(std::string_view text) {
    constexpr std::string_view whitespace = " \t\r\n";

    const auto begin = text.find_first_not_of(whitespace);
    if (begin == std::string_view::npos)
        return {};

    const auto end = text.find_last_not_of(whitespace);
    return text.substr(begin, end - begin + 1);
}

inline std::string trim_copy(std::string_view text) { return std::string{trim_view(text)}; }

inline bool is_markdown_table_row(std::string_view line) {
    line = trim_view(line);
    return line.size() >= 2 && line.front() == '|' && line.back() == '|';
}

inline std::vector<std::string> split_markdown_row(std::string_view line) {
    line = trim_view(line);
    if (!line.empty() && line.front() == '|')
        line.remove_prefix(1);
    if (!line.empty() && line.back() == '|')
        line.remove_suffix(1);

    std::vector<std::string> cells;
    size_t start = 0;
    while (start <= line.size()) {
        const auto separator = line.find('|', start);
        const auto cell = separator == std::string_view::npos
                            ? line.substr(start)
                            : line.substr(start, separator - start);
        cells.emplace_back(trim_copy(cell));
        if (separator == std::string_view::npos)
            break;
        start = separator + 1;
    }
    return cells;
}

inline bool is_divider_cell(std::string_view cell) {
    cell = trim_view(cell);
    if (cell.empty())
        return false;

    std::ranges::all_of(cell, [](const char ch) { return ch == '-' || ch == ':' || ch == ' '; });
    return true;
}

inline bool is_divider_row(const std::vector<std::string>& cells) {
    if (cells.empty())
        return false;

    std::ranges::all_of(cells, [](const std::string& cell) { return is_divider_cell(cell); });
    return true;
}

inline std::string make_divider_line(size_t cell_count) {
    std::ostringstream stream;
    for (size_t index = 0; index < cell_count; ++index)
        stream << "| --- ";
    stream << '|';
    return stream.str();
}

inline bool try_parse_double(std::string_view text, double& value) {
    const std::string storage = trim_copy(text);
    if (storage.empty())
        return false;

    char* end = nullptr;
    value = std::strtod(storage.c_str(), &end);
    return end != nullptr && *end == '\0';
}

inline bool try_parse_size_t(std::string_view text, size_t& value) {
    double parsed = 0.0;
    if (!try_parse_double(text, parsed))
        return false;
    if (parsed < 0.0 || std::floor(parsed) != parsed)
        return false;

    value = static_cast<size_t>(parsed);
    return true;
}

inline std::optional<double> vector_magnitude(
    const std::optional<double>& x, const std::optional<double>& y,
    const std::optional<double>& z) {
    if (!x || !y || !z)
        return std::nullopt;
    return std::sqrt(*x * *x + *y * *y + *z * *z);
}

} // namespace detail

struct MarkdownTableRow {
    size_t line_number = 0;
    std::string raw_line;
    std::vector<std::string> cells;
};

struct MarkdownTable {
    std::vector<std::string> header;
    std::unordered_map<std::string, size_t> column_index;
    std::string divider_line;
    std::vector<MarkdownTableRow> rows;

    bool empty() const { return rows.empty(); }

    bool has_column(std::string_view column_name) const {
        return column_index.contains(std::string{column_name});
    }

    std::optional<size_t> find_column(std::string_view column_name) const {
        const auto it = column_index.find(std::string{column_name});
        if (it == column_index.end())
            return std::nullopt;
        return it->second;
    }

    std::optional<std::string_view> cell(size_t row_index, std::string_view column_name) const {
        if (row_index >= rows.size())
            return std::nullopt;

        const auto column = find_column(column_name);
        if (!column || *column >= rows[row_index].cells.size())
            return std::nullopt;

        return rows[row_index].cells[*column];
    }

    std::optional<double> numeric_value(size_t row_index, std::string_view column_name) const {
        const auto value = cell(row_index, column_name);
        if (!value)
            return std::nullopt;

        double parsed = 0.0;
        if (!detail::try_parse_double(*value, parsed))
            return std::nullopt;
        return parsed;
    }

    std::optional<size_t> seq(size_t row_index) const {
        const auto value = cell(row_index, "seq");
        if (!value)
            return std::nullopt;

        size_t parsed = 0;
        if (!detail::try_parse_size_t(*value, parsed))
            return std::nullopt;
        return parsed;
    }

    std::optional<std::string_view> timestamp(size_t row_index) const {
        return cell(row_index, "timestamp");
    }
};

struct MarkdownTableParseResult {
    MarkdownTable table;
    std::string error_message;

    explicit operator bool() const { return error_message.empty(); }
};

enum class AccelerationSignalKind : uint8_t {
    kAngularAccelerationX,
    kAngularAccelerationY,
    kAngularAccelerationZ,
    kAngularAccelerationMagnitude,
    kBodyAccelerationX,
    kBodyAccelerationY,
    kBodyAccelerationZ,
    kBodyAccelerationMagnitude,
    kWorldAccelerationX,
    kWorldAccelerationY,
    kWorldAccelerationZ,
    kWorldAccelerationMagnitude,
    kRecordedAccelerationMagnitude,
    kCustomColumn,
};

struct AccelerationSignalDescriptor {
    AccelerationSignalKind kind = AccelerationSignalKind::kAngularAccelerationMagnitude;
    std::string custom_column;
};

struct AccelerationJumpSelectorOptions {
    AccelerationSignalDescriptor signal;
    double delta_threshold = 10.0;
    size_t context_before_rows = 5;
    size_t context_after_rows = 5;
    size_t merge_gap_rows = 2;
    size_t min_jump_count = 1;
    bool use_absolute_delta = true;
};

struct AccelerationJumpEvent {
    size_t previous_row_index = 0;
    size_t current_row_index = 0;
    double previous_value = 0.0;
    double current_value = 0.0;
    double delta = 0.0;
};

struct AccelerationJumpSegment {
    size_t trigger_begin_index = 0;
    size_t trigger_end_index = 0;
    size_t selected_begin_index = 0;
    size_t selected_end_index = 0;
    double max_abs_delta = 0.0;
    std::vector<AccelerationJumpEvent> jump_events;

    size_t trigger_row_count() const { return trigger_end_index - trigger_begin_index + 1; }
    size_t selected_row_count() const { return selected_end_index - selected_begin_index + 1; }
};

struct AccelerationJumpSelectionResult {
    std::vector<AccelerationJumpSegment> segments;
    std::string error_message;

    explicit operator bool() const { return error_message.empty(); }
};

inline MarkdownTableParseResult parse_markdown_table(std::string_view content) {
    MarkdownTableParseResult result;

    std::istringstream input{std::string{content}};
    std::string line;
    size_t line_number = 0;

    bool header_found = false;
    bool divider_found = false;

    while (std::getline(input, line)) {
        ++line_number;
        const std::string_view trimmed_line = detail::trim_view(line);

        if (!detail::is_markdown_table_row(trimmed_line)) {
            if (divider_found)
                break;
            continue;
        }

        auto cells = detail::split_markdown_row(trimmed_line);
        if (cells.empty())
            continue;

        if (!header_found) {
            result.table.header = std::move(cells);
            header_found = true;
            continue;
        }

        if (!divider_found) {
            if (!detail::is_divider_row(cells)) {
                result.error_message = "Markdown table divider row is missing or malformed.";
                return result;
            }

            result.table.divider_line = std::string{trimmed_line};
            for (size_t index = 0; index < result.table.header.size(); ++index)
                result.table.column_index.emplace(result.table.header[index], index);

            divider_found = true;
            continue;
        }

        if (cells.size() != result.table.header.size())
            continue;

        result.table.rows.emplace_back(
            MarkdownTableRow{
                .line_number = line_number,
                .raw_line = std::string{trimmed_line},
                .cells = std::move(cells),
            });
    }

    if (!header_found) {
        result.error_message = "No markdown table header was found in the input.";
        return result;
    }

    if (!divider_found) {
        result.error_message = "No markdown table divider row was found in the input.";
        return result;
    }

    if (result.table.divider_line.empty())
        result.table.divider_line = detail::make_divider_line(result.table.header.size());

    if (result.table.rows.empty())
        result.error_message = "The markdown table does not contain any data rows.";

    return result;
}

inline MarkdownTableParseResult load_markdown_table(const std::filesystem::path& file_path) {
    std::ifstream file{file_path};
    if (!file.is_open()) {
        return MarkdownTableParseResult{
            .table = {},
            .error_message = "Failed to open file: " + file_path.string(),
        };
    }

    std::ostringstream buffer;
    buffer << file.rdbuf();
    return parse_markdown_table(buffer.str());
}

inline std::optional<double> signal_value(
    const MarkdownTable& table, size_t row_index, const AccelerationSignalDescriptor& signal) {
    switch (signal.kind) {
    case AccelerationSignalKind::kAngularAccelerationX:
        return table.numeric_value(row_index, "alpha_x_dps2");
    case AccelerationSignalKind::kAngularAccelerationY:
        return table.numeric_value(row_index, "alpha_y_dps2");
    case AccelerationSignalKind::kAngularAccelerationZ:
        return table.numeric_value(row_index, "alpha_z_dps2");
    case AccelerationSignalKind::kAngularAccelerationMagnitude:
        return detail::vector_magnitude(
            table.numeric_value(row_index, "alpha_x_dps2"),
            table.numeric_value(row_index, "alpha_y_dps2"),
            table.numeric_value(row_index, "alpha_z_dps2"));
    case AccelerationSignalKind::kBodyAccelerationX:
        return table.numeric_value(row_index, "a_body_x_mps2");
    case AccelerationSignalKind::kBodyAccelerationY:
        return table.numeric_value(row_index, "a_body_y_mps2");
    case AccelerationSignalKind::kBodyAccelerationZ:
        return table.numeric_value(row_index, "a_body_z_mps2");
    case AccelerationSignalKind::kBodyAccelerationMagnitude:
        return detail::vector_magnitude(
            table.numeric_value(row_index, "a_body_x_mps2"),
            table.numeric_value(row_index, "a_body_y_mps2"),
            table.numeric_value(row_index, "a_body_z_mps2"));
    case AccelerationSignalKind::kWorldAccelerationX:
        return table.numeric_value(row_index, "a_world_x_mps2");
    case AccelerationSignalKind::kWorldAccelerationY:
        return table.numeric_value(row_index, "a_world_y_mps2");
    case AccelerationSignalKind::kWorldAccelerationZ:
        return table.numeric_value(row_index, "a_world_z_mps2");
    case AccelerationSignalKind::kWorldAccelerationMagnitude:
        return detail::vector_magnitude(
            table.numeric_value(row_index, "a_world_x_mps2"),
            table.numeric_value(row_index, "a_world_y_mps2"),
            table.numeric_value(row_index, "a_world_z_mps2"));
    case AccelerationSignalKind::kRecordedAccelerationMagnitude:
        return table.numeric_value(row_index, "accel_mag_mps2");
    case AccelerationSignalKind::kCustomColumn:
        if (signal.custom_column.empty())
            return std::nullopt;
        return table.numeric_value(row_index, signal.custom_column);
    }

    return std::nullopt;
}

inline AccelerationJumpSelectionResult select_acceleration_jump_segments(
    const MarkdownTable& table, const AccelerationJumpSelectorOptions& options = {}) {
    AccelerationJumpSelectionResult result;

    if (table.rows.size() < 2) {
        result.error_message = "At least two data rows are required to detect acceleration jumps.";
        return result;
    }

    std::vector<AccelerationJumpEvent> jump_events;
    jump_events.reserve(table.rows.size() / 8 + 1);

    for (size_t row_index = 1; row_index < table.rows.size(); ++row_index) {
        const auto previous_value = signal_value(table, row_index - 1, options.signal);
        const auto current_value = signal_value(table, row_index, options.signal);
        if (!previous_value || !current_value)
            continue;

        const double delta = *current_value - *previous_value;
        const double metric = options.use_absolute_delta ? std::abs(delta) : delta;
        if (metric < options.delta_threshold)
            continue;

        jump_events.emplace_back(
            AccelerationJumpEvent{
                .previous_row_index = row_index - 1,
                .current_row_index = row_index,
                .previous_value = *previous_value,
                .current_value = *current_value,
                .delta = delta,
            });
    }

    if (jump_events.empty())
        return result;

    auto flush_segment = [&](AccelerationJumpSegment& segment) {
        if (segment.jump_events.size() < options.min_jump_count)
            return;

        segment.selected_begin_index = segment.trigger_begin_index > options.context_before_rows
                                         ? segment.trigger_begin_index - options.context_before_rows
                                         : 0;
        segment.selected_end_index =
            std::min(table.rows.size() - 1, segment.trigger_end_index + options.context_after_rows);
        result.segments.emplace_back(segment);
    };

    AccelerationJumpSegment current_segment{
        .trigger_begin_index = jump_events.front().previous_row_index,
        .trigger_end_index = jump_events.front().current_row_index,
        .selected_begin_index = jump_events.front().previous_row_index,
        .selected_end_index = jump_events.front().current_row_index,
        .max_abs_delta = std::abs(jump_events.front().delta),
        .jump_events = {jump_events.front()},
    };

    for (size_t event_index = 1; event_index < jump_events.size(); ++event_index) {
        const auto& event = jump_events[event_index];
        if (event.previous_row_index
            <= current_segment.trigger_end_index + options.merge_gap_rows + 1) {
            current_segment.trigger_end_index =
                std::max(current_segment.trigger_end_index, event.current_row_index);
            current_segment.max_abs_delta =
                std::max(current_segment.max_abs_delta, std::abs(event.delta));
            current_segment.jump_events.emplace_back(event);
            continue;
        }

        flush_segment(current_segment);
        current_segment = AccelerationJumpSegment{
            .trigger_begin_index = event.previous_row_index,
            .trigger_end_index = event.current_row_index,
            .selected_begin_index = event.previous_row_index,
            .selected_end_index = event.current_row_index,
            .max_abs_delta = std::abs(event.delta),
            .jump_events = {event},
        };
    }

    flush_segment(current_segment);
    return result;
}

inline std::string
    export_segment_markdown(const MarkdownTable& table, const AccelerationJumpSegment& segment) {
    if (table.header.empty() || table.rows.empty())
        return {};

    std::ostringstream stream;
    stream << "|";
    for (const auto& column : table.header)
        stream << ' ' << column << " |";
    stream << '\n';
    stream
        << (table.divider_line.empty() ? detail::make_divider_line(table.header.size())
                                       : table.divider_line)
        << '\n';

    const size_t begin = std::min(segment.selected_begin_index, table.rows.size() - 1);
    const size_t end = std::min(segment.selected_end_index, table.rows.size() - 1);
    for (size_t row_index = begin; row_index <= end; ++row_index)
        stream << table.rows[row_index].raw_line << '\n';

    return stream.str();
}

class AccelerationJumpSegmentSelector {
public:
    explicit AccelerationJumpSegmentSelector(AccelerationJumpSelectorOptions options = {})
        : options_{std::move(options)} {}

    const AccelerationJumpSelectorOptions& options() const { return options_; }

    AccelerationJumpSelectionResult select(const MarkdownTable& table) const {
        return select_acceleration_jump_segments(table, options_);
    }

    static std::string
        export_markdown(const MarkdownTable& table, const AccelerationJumpSegment& segment) {
        return export_segment_markdown(table, segment);
    }

private:
    AccelerationJumpSelectorOptions options_;
};

} // namespace rmcs_aftereffect_visualization
