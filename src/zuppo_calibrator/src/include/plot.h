#pragma once

#include <vector>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

/**
 * @brief Render Chi2 per iteration
 * @param history Vector of Chi2 values per iteration
 */
void plotChi(const std::vector<float> &history);

/**
 * @brief Type of trajectory displayed in the comparison.
 */
enum class TrajectoryKind
{
    odometry,
    localized,
    localized_before,
    localized_after,
    calibrated
};

void plotTrajectory(const std::vector<Eigen::Vector2f> &trajectory, TrajectoryKind kind);

/**
 * @brief If given, renders the plot of Chi2, odometry and localized/calibrated trajectories.
 * @param odom_history Raw odometry trajectory points
 * @param localized_history Localized trajectory points
 * @param history Vector of Chi2 values per iteration
 * @param calibrated_history Post-calibration odometry trajectory points
 */
void renderPlot(const std::vector<Eigen::Vector2f> &odom_history = {},
                const std::vector<Eigen::Vector2f> &localized_history = {},
                const std::vector<float> &history = {},
                const std::vector<Eigen::Vector2f> &calibrated_history = {});

/**
 * @brief Render 2D map coloring walls (red) and floor (blue) points
 * @param calibration_vector Vector of calibration steps containing scan points
 * @param r_X_l Relative pose of the LiDAR w.r.t. the robot
 * @param gmap Grid map
 * @param map_name Identifier of the destination map
 */
void plotFloorAndWall2D(Canvas colored_bg,
                        const std::vector<SCalibrationStep> &calibration_vector,
                        const Eigen::Isometry3f &r_X_l,
                        const GridMap &gmap,
                        const std::string &map_name);

/**
 * @brief Render 3D point cloud coloring walls (red) and floor (blue) points
 * @param calibration_vector Vector of processed calibration steps containing scan points
 * @param r_X_l Relative pose of the LiDAR w.r.t. the robot
 * @param gmap Grid map
 */
void plotFloorAndWall3D(
    const std::vector<SCalibrationStep> &calibration_vector,
    const Eigen::Isometry3f &r_X_l,
    const GridMap &gmap);
