#pragma once

#include <filesystem>

inline std::filesystem::path configurationPath(const std::filesystem::path &path,
                                               const std::filesystem::path &working_directory)
{
    const auto absolute_path = path.is_absolute() ? path : working_directory / path;
    const auto relative_path = std::filesystem::relative(absolute_path, working_directory);
    return relative_path.empty() ? absolute_path : relative_path;
}
