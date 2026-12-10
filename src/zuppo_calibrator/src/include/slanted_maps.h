#pragma once

#include <map>
#include <set>
#include <string>

#include <opencv2/core/mat.hpp>

inline constexpr char slanted_map_before[] = "slanted_map_1_before";
inline constexpr char slanted_map_after[] = "slanted_map_2_after";

inline void beginSlantedMapRun(std::map<std::string, cv::Mat> &canvases,
                               std::set<std::string> &dirty)
{
    const auto previous = canvases.find(slanted_map_after);
    if (previous == canvases.end())
        return;

    canvases.insert_or_assign(slanted_map_before, previous->second.clone());
    dirty.insert(slanted_map_before);
    canvases.erase(previous);
    dirty.erase(slanted_map_after);
}
