#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "acceleration_segment_selector.hpp"

namespace rmcs_aftereffect_visualization {

struct TableChangeSelectorOptions {
    std::vector<std::string> monitored_columns;
    std::vector<std::string> ignored_columns{"seq", "timestamp"};
    double numeric_epsilon = 1e-9;
};

struct TableChangeSegment {
    size_t begin_index = 0;
    size_t end_index = 0;

    size_t row_count() const { return end_index >= begin_index ? end_index - begin_index + 1 : 0; }
};

struct TableChangeSelectionResult {
    std::vector<std::string> monitored_columns;
    std::vector<TableChangeSegment> segments;
    std::string error_message;
    bool has_meaningful_change = false;

    explicit operator bool() const { return error_message.empty(); }
};

namespace detail {

inline bool should_ignore_change_column(
    std::string_view column_name, const TableChangeSelectorOptions& options) {
    std::ranges::any_of(options.ignored_columns, [column_name](const auto& ignored_column) {
        return ignored_column == column_name;
    });
    return false;
}

inline bool column_has_non_empty_cells(const MarkdownTable& table, std::string_view column_name) {
    for (size_t row_index = 0; row_index < table.rows.size(); ++row_index) {
        const auto value = table.cell(row_index, column_name);
        if (value && !trim_view(*value).empty()) {
            return true;
        }
    }
    return false;
}

inline std::vector<std::string>
    resolve_change_columns(const MarkdownTable& table, const TableChangeSelectorOptions& options) {
    std::vector<std::string> columns;

    if (!options.monitored_columns.empty()) {
        columns.reserve(options.monitored_columns.size());
        for (const auto& column_name : options.monitored_columns) {
            if (!table.has_column(column_name)
                || should_ignore_change_column(column_name, options)) {
                continue;
            }
            columns.emplace_back(column_name);
        }
        return columns;
    }

    columns.reserve(table.header.size());
    for (const auto& column_name : table.header) {
        if (should_ignore_change_column(column_name, options)) {
            continue;
        }
        if (!column_has_non_empty_cells(table, column_name)) {
            continue;
        }
        columns.emplace_back(column_name);
    }

    return columns;
}

inline std::optional<double> try_parse_numeric_cell(std::optional<std::string_view> cell) {
    if (!cell) {
        return std::nullopt;
    }

    double parsed = 0.0;
    if (!try_parse_double(*cell, parsed)) {
        return std::nullopt;
    }
    return parsed;
}

inline bool cells_differ(
    std::optional<std::string_view> lhs, std::optional<std::string_view> rhs,
    double numeric_epsilon) {
    const auto lhs_text = lhs ? trim_view(*lhs) : std::string_view{};
    const auto rhs_text = rhs ? trim_view(*rhs) : std::string_view{};

    if (lhs_text.empty() && rhs_text.empty()) {
        return false;
    }
    if (lhs_text.empty() != rhs_text.empty()) {
        return true;
    }

    const auto lhs_numeric = try_parse_numeric_cell(lhs_text);
    const auto rhs_numeric = try_parse_numeric_cell(rhs_text);
    if (lhs_numeric && rhs_numeric) {
        return std::abs(*lhs_numeric - *rhs_numeric) > numeric_epsilon;
    }

    return lhs_text != rhs_text;
}

inline bool rows_differ(
    const MarkdownTable& table, size_t previous_row_index, size_t current_row_index,
    const std::vector<std::string>& monitored_columns, double numeric_epsilon) {
    return std::ranges::any_of(monitored_columns, [&](const auto& column_name) {
        if (cells_differ(
                table.cell(previous_row_index, column_name),
                table.cell(current_row_index, column_name), numeric_epsilon)) {
            return true;
        }
        return false;
    });
}

} // namespace detail

inline TableChangeSelectionResult select_table_change_segments(
    const MarkdownTable& table, const TableChangeSelectorOptions& options = {}) {
    TableChangeSelectionResult result;
    result.monitored_columns = detail::resolve_change_columns(table, options);

    if (table.rows.size() < 2 || result.monitored_columns.empty()) {
        return result;
    }

    bool in_range = false;
    size_t range_begin = 0;

    for (size_t row_index = 1; row_index < table.rows.size(); ++row_index) {
        if (detail::rows_differ(
                table, row_index - 1, row_index, result.monitored_columns,
                options.numeric_epsilon)) {
            if (!in_range) {
                range_begin = row_index - 1;
                in_range = true;
            }
            continue;
        }

        if (!in_range) {
            continue;
        }

        result.segments.emplace_back(
            TableChangeSegment{
                .begin_index = range_begin,
                .end_index = row_index - 1,
            });
        in_range = false;
    }

    if (in_range) {
        result.segments.emplace_back(
            TableChangeSegment{
                .begin_index = range_begin,
                .end_index = table.rows.size() - 1,
            });
    }

    result.has_meaningful_change = !result.segments.empty();
    return result;
}

class TableChangeSegmentSelector {
public:
    explicit TableChangeSegmentSelector(TableChangeSelectorOptions options = {})
        : options_{std::move(options)} {}

    const TableChangeSelectorOptions& options() const { return options_; }

    TableChangeSelectionResult select(const MarkdownTable& table) const {
        return select_table_change_segments(table, options_);
    }

private:
    TableChangeSelectorOptions options_;
};

} // namespace rmcs_aftereffect_visualization
