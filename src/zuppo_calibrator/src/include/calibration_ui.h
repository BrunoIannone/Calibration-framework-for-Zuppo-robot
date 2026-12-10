#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <opencv2/core/mat.hpp>
#include "log_progress.h"

void updateMainUiCanvas(const std::string &name, const cv::Mat &canvas);
void selectMainUiMap(const std::string &name);
// Points use world coordinates: X/Y on the map plane, Z vertical.
void updateMainUiPointCloud(std::vector<Eigen::Vector3f> walls,
                            std::vector<Eigen::Vector3f> floor);
void showMainUiPlots(const std::vector<Eigen::Vector2f> &odometry,
                     const std::vector<Eigen::Vector2f> &localized,
                     const std::vector<float> &cost,
                     const std::vector<Eigen::Vector2f> &calibrated);
void waitForReplayStart();
void beginReplay();
void replayCheckpoint();
void updateLogProgress(LogProgressStage stage, std::size_t completed, std::size_t total, std::size_t lidar_idx = 0);
void clearLogProgress();
void endReplay();
void renderMainUiFrame();
void shutdownMainUi();
