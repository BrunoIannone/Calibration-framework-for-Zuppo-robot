#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>

void updateMainUiCanvas(const std::string &name, const cv::Mat &canvas);
void selectMainUiMap(const std::string &name);
// Points use world coordinates: X/Y on the map plane, Z vertical.
void updateMainUiPointCloud(const std::vector<Eigen::Vector3f> &walls,
                            const std::vector<Eigen::Vector3f> &floor);
void showMainUiPlots(const std::vector<Eigen::Vector2f> &odometry,
                     const std::vector<Eigen::Vector2f> &localized,
                     const std::vector<float> &cost,
                     const std::vector<Eigen::Vector2f> &calibrated);
void waitForReplayStart();
void beginReplay();
void replayCheckpoint();
void endReplay();
void renderMainUiFrame();
void shutdownMainUi();
