#pragma once
#include <iostream>
#include <cstdint>

struct CalibrationParameters
{
  int frame_start_idx = 100;
  int max_dt = 300001;
  float variance_threshold = 0.03f * 0.03f;
  int min_inliers = 400;
  float chunk_translation = 0.20f;
  float chunk_rotation = 0.174533f;
  float voxel_resolution = 0.03f;
  float max_range = 10.0f;
  bool use_bilinear = true;
  float localize_point_damping = 0.1f;
  float kernel_threshold = 0.001f;
  float localize_max_error = 0.1f;
  int localize_max_iterations = 100;
  float calibration_max_error = 0.1f;
  float calibration_kernel_threshold = 0.001f;
  int calibrate_max_iterations = 20;
  float calibration_damping = 0.3f;
  float scalibration_max_error = 0.2f;
  float scalibration_kernel_threshold = 0.02f;
  int scalibrate_max_iterations = 30;
  float scalibration_damping = 0.001f;
  float scalibration_solver_damping = 0.001f;
  float min_velocity = 0.01f;
  float z_wall_min = 0.5f;
  float z_wall_max = 2.0f;
  float z_floor_min = -0.1f;
  float z_floor_max = 0.1f;
};

inline CalibrationParameters active_parameters;
inline auto &FRAME_START_IDX = active_parameters.frame_start_idx;
inline auto &MAX_DT = active_parameters.max_dt;
inline auto &VARIANCE_THRESHOLD = active_parameters.variance_threshold;
inline auto &MIN_INLIERS = active_parameters.min_inliers;
inline auto &CHUNK_TRANSLATION = active_parameters.chunk_translation;
inline auto &CHUNK_ROTATION = active_parameters.chunk_rotation;
inline auto &VOXEL_RESOLUTION = active_parameters.voxel_resolution;
inline auto &MAX_RANGE = active_parameters.max_range;
inline auto &USE_BILINEAR = active_parameters.use_bilinear;
inline auto &LOCALIZE_POINT_DAMPING = active_parameters.localize_point_damping;
inline auto &KERNEL_THRESHOLD = active_parameters.kernel_threshold;
inline auto &LOCALIZE_MAX_ERROR = active_parameters.localize_max_error;
inline auto &LOCALIZE_MAX_ITERATIONS = active_parameters.localize_max_iterations;
inline auto &CALIBRATION_MAX_ERROR = active_parameters.calibration_max_error;
inline auto &CALIBRATION_KERNEL_THRESHOLD = active_parameters.calibration_kernel_threshold;
inline auto &CALIBRATE_MAX_ITERATIONS = active_parameters.calibrate_max_iterations;
inline auto &CALIBRATION_DAMPING = active_parameters.calibration_damping;
inline auto &SCALIBRATION_MAX_ERROR = active_parameters.scalibration_max_error;
inline auto &SCALIBRATION_KERNEL_THRESHOLD = active_parameters.scalibration_kernel_threshold;
inline auto &SCALIBRATE_MAX_ITERATIONS = active_parameters.scalibrate_max_iterations;
inline auto &SCALIBRATION_DAMPING = active_parameters.scalibration_damping;
inline auto &SCALIBRATION_SOLVER_DAMPING = active_parameters.scalibration_solver_damping;
inline auto &MIN_VELOCITY = active_parameters.min_velocity;
inline auto &Z_WALL_MIN = active_parameters.z_wall_min;
inline auto &Z_WALL_MAX = active_parameters.z_wall_max;
inline auto &Z_FLOOR_MIN = active_parameters.z_floor_min;
inline auto &Z_FLOOR_MAX = active_parameters.z_floor_max;

// ============================================================================
// Terminal colors
// ============================================================================

const std::string RED = "\033[31m";
const std::string GREEN = "\033[32m";
const std::string RESET = "\033[0m";
const std::string YELLOW = "\033[33m";

// ============================================================================
// ZUPPO
// ============================================================================

constexpr uint8_t LIDAR_NUM = 2;                   ///< Number of mounted LiDARS
constexpr int8_t LIDAR_STATUS[4] = {1, 1, -1, -1}; ///< Mounted LiDARs map

constexpr int PACKET_SIZE = 12; ///< Number of points per LiDAR packet

constexpr uint8_t HLIDAR_IDX_FOR_ODOMETRY_CALIBRATION = 0; ///< Horizontal LiDAR idx
constexpr uint8_t SLIDAR_IDX_FOR_CALIBRATION = 1;          ///< Slanted LiDAR idx

constexpr uint8_t LEFT_WHEEL_IDX = 1;  ///< Left wheel idx
constexpr uint8_t RIGHT_WHEEL_IDX = 0; ///< Right  wheel idx