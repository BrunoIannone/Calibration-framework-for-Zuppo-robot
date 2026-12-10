#include "display_utils.h"
#include "draw_primitives.h"
#include "calibration_ui.h"

bool canvasToDisplayRgba(const Canvas &canvas, Canvas &rgba)
{
  if (canvas.channels() == 1)
    cv::cvtColor(canvas, rgba, cv::COLOR_GRAY2RGBA);
  else if (canvas.channels() == 3)
    cv::cvtColor(canvas, rgba, cv::COLOR_BGR2RGBA);
  else if (canvas.channels() == 4)
  {
    Canvas rgb;
    cv::cvtColor(canvas, rgb, cv::COLOR_BGRA2RGB);
    cv::cvtColor(rgb, rgba, cv::COLOR_RGB2RGBA);
  }
  else
    return false;
  return true;
}

int showCanvas(Canvas &canvas, const std::string &window_name, int timeout_ms)
{
  (void)timeout_ms;
  updateMainUiCanvas(window_name, canvas);
  return 0;
}

void renderDebugUI(const std::string &window_name, Canvas &canvas,
                   const GridMap &gmap, const Eigen::Isometry2f &pose,
                   const std::vector<Eigen::Vector2f> &points, const cv::Scalar &point_color)
{
  if (!points.empty())
  {
    drawPoints(canvas, gmap, points, point_color, pose);
  }
  drawCircle(canvas, gmap.worldToGrid(pose.translation()), 2, cv::Scalar(0, 255, 0));
  updateMainUiCanvas(window_name, canvas);
}
