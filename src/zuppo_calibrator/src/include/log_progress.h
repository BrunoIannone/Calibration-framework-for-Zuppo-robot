#pragma once

#include <cstddef>
#include <functional>

enum class LogProgressStage
{
    reading,
    assembling_scans,
    matching_frames,
    deskewing_horizontal,
    deskewing_slanted,
    matching_horizontal,
    matching_slanted,
    replaying_trajectory,
    localizing_horizontal,
    collecting_localization,
    collecting_slanted
};

using LogProgressCallback = std::function<void(LogProgressStage, std::size_t, std::size_t, std::size_t)>;
