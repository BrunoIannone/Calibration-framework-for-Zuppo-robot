#pragma once

enum class VisualizationRegion
{
    none,
    floor,
    wall
};

inline VisualizationRegion visualizationRegion(float height, float floor_min, float wall_min, float wall_max)
{
    if (height >= floor_min && height < wall_min)
        return VisualizationRegion::floor;
    if (height >= wall_min && height <= wall_max)
        return VisualizationRegion::wall;
    return VisualizationRegion::none;
}
