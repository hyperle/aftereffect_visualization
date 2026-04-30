#pragma once

#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace rmcs_aftereffect_visualization {

namespace detail {

inline std::string escape_markdown_cell(std::string_view text) {
    std::string escaped;
    escaped.reserve(text.size());

    for (const char ch : text) {
        switch (ch) {
        case '|': escaped += "\\|"; break;
        case '\n': escaped += "<br>"; break;
        case '\r': break;
        default: escaped.push_back(ch); break;
        }
    }

    return escaped;
}

template <typename T>
std::string to_cell_string(const T& value) {
    if constexpr (
        std::is_same_v<std::remove_cvref_t<T>, std::string>
        || std::is_same_v<std::remove_cvref_t<T>, std::string_view>) {
        return std::string{value};
    } else if constexpr (std::is_same_v<std::remove_cvref_t<T>, const char*>) {
        return value == nullptr ? std::string{} : std::string{value};
    } else if constexpr (std::is_arithmetic_v<std::remove_cvref_t<T>>) {
        std::ostringstream stream;
        stream << value;
        return stream.str();
    } else {
        std::ostringstream stream;
        stream << value;
        return stream.str();
    }
}

inline bool file_exists_and_non_empty(const std::filesystem::path& file_path) {
    std::error_code error;
    return std::filesystem::exists(file_path, error)
        && std::filesystem::is_regular_file(file_path, error)
        && std::filesystem::file_size(file_path, error) > 0;
}

inline bool file_ends_with_newline(const std::filesystem::path& file_path) {
    std::ifstream file{file_path, std::ios::binary};
    if (!file.is_open())
        return true;

    file.seekg(0, std::ios::end);
    if (file.tellg() <= 0)
        return true;

    file.seekg(-1, std::ios::end);
    char last_char = '\n';
    file.get(last_char);
    return last_char == '\n';
}

} // namespace detail

class PersistentMarkdownTableWriter {
public:
    PersistentMarkdownTableWriter() = default;

    PersistentMarkdownTableWriter(
        std::filesystem::path file_path, std::string title, std::vector<std::string> columns)
        : file_path_{std::move(file_path)}
        , title_{std::move(title)}
        , columns_{std::move(columns)} {}

    ~PersistentMarkdownTableWriter() { close(); }

    PersistentMarkdownTableWriter(const PersistentMarkdownTableWriter&) = delete;
    PersistentMarkdownTableWriter& operator=(const PersistentMarkdownTableWriter&) = delete;

    PersistentMarkdownTableWriter(PersistentMarkdownTableWriter&& other) noexcept {
        std::scoped_lock lock(other.mutex_);
        move_from(std::move(other));
    }

    PersistentMarkdownTableWriter& operator=(PersistentMarkdownTableWriter&& other) noexcept {
        if (this == &other)
            return *this;

        std::scoped_lock lock(mutex_, other.mutex_);
        close_unlocked();
        move_from(std::move(other));
        return *this;
    }

    void configure(
        std::filesystem::path file_path, std::string title, std::vector<std::string> columns) {
        std::scoped_lock lock(mutex_);
        close_unlocked();
        file_path_ = std::move(file_path);
        title_ = std::move(title);
        columns_ = std::move(columns);
        last_error_.clear();
        header_written_ = false;
    }

    bool prepare() {
        std::scoped_lock lock(mutex_);
        return ensure_stream_open_unlocked();
    }

    bool append_line(std::string_view line) {
        std::scoped_lock lock(mutex_);
        if (!ensure_stream_open_unlocked())
            return false;

        stream_ << line;
        if (line.empty() || line.back() != '\n')
            stream_ << '\n';
        stream_.flush();
        return stream_.good();
    }

    bool append_row(const std::vector<std::string>& cells) {
        std::scoped_lock lock(mutex_);
        if (!ensure_stream_open_unlocked())
            return false;
        if (!validate_row_size_unlocked(cells.size()))
            return false;

        stream_ << make_table_row(cells) << '\n';
        stream_.flush();
        return stream_.good();
    }

    bool append_row(std::initializer_list<std::string_view> cells) {
        std::vector<std::string> storage;
        storage.reserve(cells.size());
        for (const auto cell : cells)
            storage.emplace_back(cell);
        return append_row(storage);
    }

    template <typename... Ts>
    bool append_row_values(const Ts&... values) {
        std::vector<std::string> cells;
        cells.reserve(sizeof...(Ts));
        (cells.emplace_back(detail::to_cell_string(values)), ...);
        return append_row(cells);
    }

    void close() {
        std::scoped_lock lock(mutex_);
        close_unlocked();
    }

    const std::filesystem::path& path() const { return file_path_; }
    const std::vector<std::string>& columns() const { return columns_; }
    const std::string& title() const { return title_; }
    const std::string& last_error() const { return last_error_; }

private:
    void move_from(PersistentMarkdownTableWriter&& other) {
        file_path_ = std::move(other.file_path_);
        title_ = std::move(other.title_);
        columns_ = std::move(other.columns_);
        last_error_ = std::move(other.last_error_);
        header_written_ = other.header_written_;
        stream_ = std::move(other.stream_);
        other.header_written_ = false;
    }

    void close_unlocked() {
        if (stream_.is_open())
            stream_.close();
    }

    bool ensure_stream_open_unlocked() {
        if (stream_.is_open())
            return true;

        if (file_path_.empty()) {
            last_error_ = "Markdown output file path is empty.";
            return false;
        }

        const auto parent = file_path_.parent_path();
        if (!parent.empty()) {
            std::error_code error;
            std::filesystem::create_directories(parent, error);
            if (error) {
                last_error_ = "Failed to create output directory: " + parent.string();
                return false;
            }
        }

        const bool file_has_content = detail::file_exists_and_non_empty(file_path_);
        const bool trailing_newline =
            !file_has_content || detail::file_ends_with_newline(file_path_);

        stream_.open(file_path_, std::ios::out | std::ios::app);
        if (!stream_.is_open()) {
            last_error_ = "Failed to open markdown output file: " + file_path_.string();
            return false;
        }

        if (file_has_content) {
            header_written_ = true;
            if (!trailing_newline)
                stream_ << '\n';
            return true;
        }

        write_header_unlocked();
        header_written_ = true;
        stream_.flush();
        return stream_.good();
    }

    void write_header_unlocked() {
        if (!title_.empty())
            stream_ << "# " << title_ << "\n\n";

        if (columns_.empty())
            return;

        stream_ << make_table_row(columns_) << '\n';
        stream_ << make_divider_row(columns_.size()) << '\n';
    }

    bool validate_row_size_unlocked(size_t row_size) {
        if (columns_.empty())
            return true;

        if (row_size == columns_.size())
            return true;

        last_error_ = "Markdown row size does not match table header size.";
        return false;
    }

    static std::string make_table_row(const std::vector<std::string>& cells) {
        std::ostringstream stream;
        stream << '|';
        for (const auto& cell : cells)
            stream << ' ' << detail::escape_markdown_cell(cell) << " |";
        return stream.str();
    }

    static std::string make_divider_row(size_t column_count) {
        std::ostringstream stream;
        for (size_t index = 0; index < column_count; ++index)
            stream << "| --- ";
        stream << '|';
        return stream.str();
    }

    mutable std::mutex mutex_;
    std::filesystem::path file_path_;
    std::string title_;
    std::vector<std::string> columns_;
    std::string last_error_;
    bool header_written_ = false;
    std::ofstream stream_;
};

} // namespace rmcs_aftereffect_visualization
