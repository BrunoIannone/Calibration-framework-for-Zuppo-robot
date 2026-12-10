#pragma once

#include <imgui.h>
#include <implot.h>
#include <vector>

inline void drawCostPlot(const char *title, const char *iterations_label,
                         const std::vector<float> &cost, bool &needs_fit)
{
    if (needs_fit)
        ImPlot::SetNextAxesToFit();
    if (ImPlot::BeginPlot(title, ImVec2(-1, -1)))
    {
        needs_fit = false;
        ImPlot::SetupAxes(iterations_label, title);
        ImPlot::PlotLine(title, cost.data(), static_cast<int>(cost.size()));
        ImPlot::EndPlot();
    }
}
