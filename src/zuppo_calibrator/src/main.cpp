#include <iostream>
#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <chrono>
#include <map>
#include <set>
#include <thread>
#include <deque>
#include <mutex>
#include <streambuf>
#include <cerrno>
#include <cstring>
#if defined(__linux__)
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
extern char **environ;
#endif
#include "grid.h"
#include "grid_map.h"
#include "distance_map.h"
#include "voxel.h"
#include "voxel3d.h"

#include "packet_assembler.h"
#include <vector>
#include <opencv2/core/mat.hpp>
#include <opencv2/core/types.hpp>
#include <opencv2/imgproc.hpp>
#include "dmap_localizer.h"
#include "draw_primitives.h"
#include "display_utils.h"
#include "structs.h"
#include "plot.h"
#include "params.h"
#include "helpers.h"

#include "hpipeline.h"
#include "spipeline.h"

#include "zuppo.h"
#include "hlidar_calibrator.h"
#include "slidar_calibrator.h"
#include "cloud_renderer.h"
#include "polyscope_viewer.h"
#include "configuration_paths.h"
#include "cost_plot.h"
#include "slanted_maps.h"
#include <GLFW/glfw3.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>
#include <GL/gl.h>
#include "calibration_ui.h"

using namespace std;

namespace
{
  GLFWwindow *main_window = nullptr;
  ImPlotContext *main_implot_context = nullptr;
  bool main_ui_ready = false;
  int requested_tab = 0;
  enum class UiPhase
  {
    processing,
    awaiting_replay,
    replaying,
    paused,
    awaiting_slanted_start,
    awaiting_calibration_choice
  };
  enum class CalibrationChoice
  {
    none,
    repeat,
    reset_robot,
    test,
    save,
    next,
    quit,
    save_and_leave,
    leave_without_saving,
    cancel
  };
  UiPhase ui_phase = UiPhase::processing;
  CalibrationChoice calibration_choice = CalibrationChoice::none;
  CalibrationChoice pending_calibration_choice = CalibrationChoice::none;
  bool horizontal_calibration = true;
  bool slanted_context = false;
  std::string calibration_message;
  bool calibration_save_error = false;
  struct UiClosed {};
  std::map<std::string, cv::Mat> displayed_canvases;
  std::map<std::string, GLuint> canvas_textures;
  std::set<std::string> dirty_canvases;
  std::string requested_canvas;
  HorizontalReplay horizontal_replay;
  std::vector<Eigen::Vector2f> displayed_odometry;
  std::vector<Eigen::Vector2f> displayed_localized;
  std::vector<Eigen::Vector2f> displayed_calibrated;
  std::vector<float> displayed_cost;
  bool slanted_cost_needs_fit = false;
  std::vector<Eigen::Vector2f> test_odometry;
  std::vector<Eigen::Vector2f> test_localized;
  std::vector<Eigen::Vector2f> test_localized_before;
  bool test_available = false;
  bool test_replay_active = false;
  bool test_plot_needs_fit = false;
  bool restarting_from_log = false;
  bool plotting_enabled = true;
  bool log_messages_enabled = true;
  bool log_monitor_open = false;
  struct LogProgress
  {
    LogProgressStage stage;
    size_t completed;
    size_t total;
    size_t lidar_idx;
  };
  std::optional<LogProgress> log_progress;
  enum class UiLanguage { italian, english };
  UiLanguage ui_language = UiLanguage::italian;
  const char *tr(const char *italian, const char *english)
  {
    return ui_language == UiLanguage::english ? english : italian;
  }
  struct LogSegment
  {
    std::string text;
    ImVec4 color;
  };
  struct LogEntry
  {
    std::vector<LogSegment> segments;
  };
  std::deque<LogEntry> log_messages;
  std::mutex log_messages_mutex;
  ImVec4 current_log_color(0.9f, 0.9f, 0.9f, 1.0f);
  enum class ExpandedPanel { none, map, trajectory, cost };
  ExpandedPanel expanded_panel = ExpandedPanel::none;
  CalibrationParameters pending_parameters;
  size_t available_horizontal_frames = 0;
  size_t available_slanted_frames = 0;
  CloudRenderer cloud_renderer;
  std::string cloud_error;
  std::string polyscope_error;
  std::vector<Eigen::Vector3f> displayed_walls;
  std::vector<Eigen::Vector3f> displayed_floor;
#if defined(__linux__)
  pid_t polyscope_process = -1;
  int polyscope_socket = -1;
#endif

  void syncPolyscopeViewer()
  {
#if defined(__linux__)
    if (polyscope_process <= 0 || polyscope_socket < 0)
      return;
    try
    {
      sendPolyscopeScene(polyscope_socket, displayed_walls, displayed_floor);
      polyscope_error.clear();
    }
    catch (const std::runtime_error &error)
    {
      polyscope_error = std::string(tr("Errore aggiornamento Polyscope: ", "Polyscope update error: ")) + error.what();
      std::cerr << polyscope_error << std::endl;
    }
#endif
  }

  void pollPolyscopeViewer()
  {
#if defined(__linux__)
    if (polyscope_process <= 0)
      return;
    int status = 0;
    const pid_t result = waitpid(polyscope_process, &status, WNOHANG);
    if (result == 0 || (result < 0 && errno == EINTR))
      return;
    polyscope_process = -1;
    if (polyscope_socket >= 0)
    {
      close(polyscope_socket);
      polyscope_socket = -1;
    }
    if (result < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
    {
      polyscope_error = tr("Polyscope si e' chiuso con un errore; controlla il terminale.",
                           "Polyscope exited with an error; check the terminal.");
      std::cerr << polyscope_error << std::endl;
    }
#endif
  }

  void launchPolyscopeViewer()
  {
#if defined(__linux__)
    try
    {
      int sockets[2];
      if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets) != 0)
        throw std::runtime_error(std::string("Cannot create Polyscope connection: ") + std::strerror(errno));
      struct SocketPair
      {
        int *fds;
        ~SocketPair() { for (int i = 0; i < 2; ++i) if (fds[i] >= 0) close(fds[i]); }
      } socket_guard{sockets};
      sendPolyscopeScene(sockets[0], displayed_walls, displayed_floor);
      posix_spawn_file_actions_t actions;
      int error = posix_spawn_file_actions_init(&actions);
      if (error != 0)
        throw std::runtime_error(std::string("Cannot initialize viewer: ") + std::strerror(error));
      error = posix_spawn_file_actions_addclose(&actions, sockets[0]);
      if (error == 0)
        error = posix_spawn_file_actions_adddup2(&actions, sockets[1], STDIN_FILENO);
      if (error == 0 && sockets[1] != STDIN_FILENO)
        error = posix_spawn_file_actions_addclose(&actions, sockets[1]);
      char executable[] = "/proc/self/exe";
      char mode[] = "--polyscope-viewer";
      char italian[] = "it";
      char english[] = "en";
      char *arguments[] = {executable, mode, ui_language == UiLanguage::italian ? italian : english, nullptr};
      pid_t child = -1;
      if (error == 0)
        error = posix_spawn(&child, executable, &actions, nullptr, arguments, environ);
      posix_spawn_file_actions_destroy(&actions);
      if (error != 0)
        throw std::runtime_error(std::string("Cannot start Polyscope: ") + std::strerror(error));
      polyscope_process = child;
      polyscope_socket = sockets[0];
      sockets[0] = -1;
      polyscope_error.clear();
    }
    catch (const std::runtime_error &error)
    {
      polyscope_error = std::string(tr("Errore Polyscope: ", "Polyscope error: ")) + error.what();
      std::cerr << polyscope_error << std::endl;
    }
#endif
  }

  struct CloudView
  {
    float yaw = 0.7f;
    float pitch = 0.5f;
    float zoom = 1.0f;
    ImVec2 pan = ImVec2(0, 0);

    void rotate(const ImVec2 &delta)
    {
      yaw = std::remainder(yaw + delta.x * 0.01f, 2.0f * static_cast<float>(M_PI));
      pitch = std::clamp(pitch + delta.y * 0.01f, -1.55f, 1.55f);
    }

    void move(const ImVec2 &delta)
    {
      pan.x += delta.x;
      pan.y += delta.y;
    }

    void scale(float wheel, const ImVec2 &pointer_from_center)
    {
      const float old_zoom = zoom;
      zoom = std::clamp(zoom * std::pow(1.15f, wheel), 0.1f, 20.0f);
      const float ratio = zoom / old_zoom;
      pan.x = pointer_from_center.x - (pointer_from_center.x - pan.x) * ratio;
      pan.y = pointer_from_center.y - (pointer_from_center.y - pan.y) * ratio;
    }
  };
  CloudView cloud_view;

  std::vector<LogSegment> parseTerminalFormatting(const std::string &text, ImVec4 &color)
  {
    const ImVec4 default_color(0.9f, 0.9f, 0.9f, 1.0f);
    static const std::array<ImVec4, 8> ansi_colors = {
        ImVec4(0.15f, 0.15f, 0.15f, 1.0f), ImVec4(0.9f, 0.25f, 0.22f, 1.0f),
        ImVec4(0.25f, 0.8f, 0.35f, 1.0f), ImVec4(0.95f, 0.8f, 0.25f, 1.0f),
        ImVec4(0.3f, 0.5f, 0.95f, 1.0f), ImVec4(0.8f, 0.35f, 0.85f, 1.0f),
        ImVec4(0.25f, 0.8f, 0.8f, 1.0f), ImVec4(0.9f, 0.9f, 0.9f, 1.0f)};
    std::vector<LogSegment> segments;
    std::string segment;
    const auto flush_segment = [&]()
    {
      if (!segment.empty())
      {
        segments.push_back({std::move(segment), color});
        segment.clear();
      }
    };

    for (size_t index = 0; index < text.size();)
    {
      if (text[index] != '\033' || index + 1 >= text.size() || text[index + 1] != '[')
      {
        segment.push_back(text[index++]);
        continue;
      }

      size_t end = index + 2;
      while (end < text.size() && text[end] != 'm' &&
             !(text[end] >= 'A' && text[end] <= 'Z') &&
             !(text[end] >= 'a' && text[end] <= 'z'))
        ++end;
      if (end >= text.size())
        break;

      if (text[end] == 'm')
      {
        flush_segment();
        int value = 0;
        bool has_digits = false;
        for (size_t code_index = index + 2; code_index <= end; ++code_index)
        {
          const char character = code_index == end ? ';' : text[code_index];
          if (character >= '0' && character <= '9')
          {
            value = std::min(value * 10 + character - '0', 1000);
            has_digits = true;
          }
          else if (character == ';')
          {
            const int code = has_digits ? value : 0;
            if (code == 0)
              color = default_color;
            else if (code >= 30 && code <= 37)
              color = ansi_colors[static_cast<size_t>(code - 30)];
            else if (code >= 90 && code <= 97)
            {
              color = ansi_colors[static_cast<size_t>(code - 90)];
              color.x = std::min(color.x * 1.18f, 1.0f);
              color.y = std::min(color.y * 1.18f, 1.0f);
              color.z = std::min(color.z * 1.18f, 1.0f);
            }
            value = 0;
            has_digits = false;
          }
        }
      }
      index = end + 1;
    }
    flush_segment();
    return segments;
  }

  void appendUiLogLine(std::string line, bool replace)
  {
    std::lock_guard lock(log_messages_mutex);
    auto segments = parseTerminalFormatting(line, current_log_color);
    if (segments.empty())
      return;
    if (replace && !log_messages.empty())
      log_messages.back() = {std::move(segments)};
    else
      log_messages.push_back({std::move(segments)});
    while (log_messages.size() > 300)
      log_messages.pop_front();
  }

  class UiLogStreamBuffer : public std::streambuf
  {
  public:
    explicit UiLogStreamBuffer(std::streambuf *destination) : destination_(destination) {}

  protected:
    int_type overflow(int_type character) override
    {
      if (traits_type::eq_int_type(character, traits_type::eof()))
        return traits_type::not_eof(character);
      const char value = traits_type::to_char_type(character);
      return xsputn(&value, 1) == 1 ? character : traits_type::eof();
    }

    std::streamsize xsputn(const char *text, std::streamsize count) override
    {
      if (!log_messages_enabled)
      {
        pending_.clear();
        replace_next_line_ = false;
        return count;
      }

      const auto written = destination_->sputn(text, count);
      for (std::streamsize index = 0; index < written; ++index)
      {
        const char character = text[index];
        if (character == '\r')
        {
          appendUiLogLine(std::move(pending_), true);
          pending_.clear();
          replace_next_line_ = true;
        }
        else if (character == '\n')
        {
          appendUiLogLine(std::move(pending_), replace_next_line_);
          pending_.clear();
          replace_next_line_ = false;
        }
        else
          pending_.push_back(character);
      }
      return written;
    }

    int sync() override
    {
      return destination_->pubsync();
    }

  private:
    std::streambuf *destination_;
    std::string pending_;
    bool replace_next_line_ = false;
  };

  class UiLogRedirect
  {
  public:
    UiLogRedirect()
        : stdout_original_(std::cout.rdbuf()), stderr_original_(std::cerr.rdbuf()),
          stdout_buffer_(stdout_original_), stderr_buffer_(stderr_original_)
    {
      std::cout.rdbuf(&stdout_buffer_);
      std::cerr.rdbuf(&stderr_buffer_);
    }

    ~UiLogRedirect()
    {
      std::cout.rdbuf(stdout_original_);
      std::cerr.rdbuf(stderr_original_);
    }

  private:
    std::streambuf *stdout_original_;
    std::streambuf *stderr_original_;
    UiLogStreamBuffer stdout_buffer_;
    UiLogStreamBuffer stderr_buffer_;
  };

  std::string validateParameters(const CalibrationParameters &p)
  {
    const auto positive = [](float x) { return std::isfinite(x) && x > 0.0f; };
    const auto nonnegative = [](float x) { return std::isfinite(x) && x >= 0.0f; };
    if (p.frame_start_idx < 0 ||
        (available_horizontal_frames && static_cast<size_t>(p.frame_start_idx) >= available_horizontal_frames - 1) ||
        (available_slanted_frames && static_cast<size_t>(p.frame_start_idx) >= available_slanted_frames - 1))
      return tr("Il frame iniziale deve lasciare almeno un frame successivo per entrambi i LiDAR.", "The starting frame must leave at least one subsequent frame for both LiDARs.");
    if (p.max_dt <= 0 || p.min_inliers < 0 || p.localize_max_iterations <= 0 ||
        p.calibrate_max_iterations <= 0 || p.scalibrate_max_iterations <= 0)
      return tr("Intervallo massimo e iterazioni devono essere positivi; gli inlier non possono essere negativi.", "Maximum interval and iterations must be positive; inliers cannot be negative.");
    if (!positive(p.voxel_resolution) || p.voxel_resolution < 0.001f || !positive(p.max_range) ||
        !positive(p.localize_point_damping) || !positive(p.kernel_threshold) ||
        !positive(p.localize_max_error) || !positive(p.calibration_max_error) ||
        !positive(p.calibration_kernel_threshold) || !positive(p.calibration_damping) ||
        !positive(p.scalibration_max_error) || !positive(p.scalibration_kernel_threshold) ||
        !positive(p.scalibration_damping) || !positive(p.scalibration_solver_damping) ||
        !positive(p.chunk_translation) || !positive(p.chunk_rotation) || !nonnegative(p.variance_threshold) ||
        !nonnegative(p.min_velocity))
      return tr("Soglie, risoluzione e damping devono essere finiti e positivi (voxel almeno 0.001 m).", "Thresholds, resolution and damping must be finite and positive (voxel at least 0.001 m).");
    if (!std::isfinite(p.z_floor_min) || !std::isfinite(p.z_floor_max) ||
        !std::isfinite(p.z_wall_min) || !std::isfinite(p.z_wall_max) ||
        p.z_floor_min >= p.z_floor_max || p.z_wall_min >= p.z_wall_max ||
        p.z_floor_max > p.z_wall_min)
      return tr("Le fasce pavimento e parete devono essere finite, ordinate e non sovrapposte.", "Floor and wall ranges must be finite, ordered and non-overlapping.");
    return {};
  }

  void clearCalibrationViews()
  {
    slanted_context = false;
    horizontal_replay = HorizontalReplay{};
    displayed_odometry.clear();
    displayed_localized.clear();
    displayed_calibrated.clear();
    displayed_cost.clear();
    slanted_cost_needs_fit = false;
    cloud_renderer.clear();
    cloud_error.clear();
    polyscope_error.clear();
    displayed_walls.clear();
    displayed_floor.clear();
    syncPolyscopeViewer();
    test_available = false;
    test_replay_active = false;
    test_plot_needs_fit = false;
    test_odometry.clear();
    test_localized.clear();
    test_localized_before.clear();
    for (auto it = displayed_canvases.begin(); it != displayed_canvases.end();)
    {
      if (it->first == "Mappa" || it->first == "Mappa distanze")
        ++it;
      else
        it = displayed_canvases.erase(it);
    }
    requested_canvas.clear();
    requested_tab = 0;
  }

  void refreshDistanceMap(const DMapLocalizer &loc, const DistanceMap &dmap)
  {
    Canvas canvas = grid2cv(loc._distances, true);
    for (const auto &p : dmap._obstacles)
      cv::circle(canvas, cv::Point(p.second, p.first), 2, cv::Scalar(255));
    updateMainUiCanvas("Mappa distanze", canvas);
  }

  void renderParameterSettings()
  {
    ImGui::TextWrapped("%s", tr("Le modifiche valgono dalla prossima calibrazione o prova, non per l'elaborazione in corso.", "Changes apply to the next calibration or test, not the current run."));
    if (ImGui::Button(tr("Ripristina iperparametri predefiniti", "Reset default hyperparameters")))
      pending_parameters = CalibrationParameters{};
    auto &p = pending_parameters;
    if (ImGui::CollapsingHeader(tr("Raccolta e movimento", "Data collection and motion"), ImGuiTreeNodeFlags_DefaultOpen))
    {
      ImGui::InputInt(tr("Frame iniziale", "Starting frame"), &p.frame_start_idx);
      ImGui::InputInt(tr("Intervallo massimo (us)", "Maximum interval (us)"), &p.max_dt);
      ImGui::InputFloat(tr("Soglia varianza (m^2/s^2)", "Variance threshold (m^2/s^2)"), &p.variance_threshold, 0, 0, "%.6f");
      ImGui::InputInt(tr("Inlier minimi", "Minimum inliers"), &p.min_inliers);
      ImGui::InputFloat(tr("Soglia traslazione chunk (m)", "Chunk translation threshold (m)"), &p.chunk_translation, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Soglia rotazione chunk (rad)", "Chunk rotation threshold (rad)"), &p.chunk_rotation, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Velocita' minima (m/s)", "Minimum speed (m/s)"), &p.min_velocity, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Risoluzione voxel (m)", "Voxel resolution (m)"), &p.voxel_resolution, 0, 0, "%.4f");
    }
    if (ImGui::CollapsingHeader(tr("Localizzazione", "Localization")))
    {
      ImGui::InputFloat(tr("Distanza massima (m)", "Maximum range (m)"), &p.max_range);
      ImGui::Checkbox(tr("Interpolazione bilineare", "Bilinear interpolation"), &p.use_bilinear);
      ImGui::InputFloat(tr("Damping localizzazione", "Localization damping"), &p.localize_point_damping, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Kernel localizzazione", "Localization kernel"), &p.kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Errore massimo localizzazione", "Maximum localization error"), &p.localize_max_error, 0, 0, "%.5f");
      ImGui::InputInt(tr("Iterazioni localizzazione", "Localization iterations"), &p.localize_max_iterations);
    }
    if (ImGui::CollapsingHeader(tr("Calibrazione orizzontale", "Horizontal calibration")))
    {
      ImGui::InputFloat(tr("Errore massimo orizzontale", "Maximum horizontal error"), &p.calibration_max_error, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Kernel orizzontale", "Horizontal kernel"), &p.calibration_kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Damping orizzontale", "Horizontal damping"), &p.calibration_damping, 0, 0, "%.5f");
      ImGui::InputInt(tr("Iterazioni orizzontali", "Horizontal iterations"), &p.calibrate_max_iterations);
    }
    if (ImGui::CollapsingHeader(tr("Calibrazione inclinata", "Slanted calibration")))
    {
      ImGui::InputFloat(tr("Errore massimo inclinato", "Maximum slanted error"), &p.scalibration_max_error, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Kernel inclinato", "Slanted kernel"), &p.scalibration_kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Damping inclinato", "Slanted damping"), &p.scalibration_damping, 0, 0, "%.5f");
      ImGui::InputFloat(tr("Damping sistema inclinato", "Slanted system damping"), &p.scalibration_solver_damping, 0, 0, "%.5f");
      ImGui::InputInt(tr("Iterazioni inclinate", "Slanted iterations"), &p.scalibrate_max_iterations);
      ImGui::InputFloat(tr("Altezza minima pavimento (m)", "Minimum floor height (m)"), &p.z_floor_min);
      ImGui::InputFloat(tr("Altezza massima pavimento per calibrazione (m)", "Maximum floor height for calibration (m)"), &p.z_floor_max);
      ImGui::InputFloat(tr("Altezza minima parete (m)", "Minimum wall height (m)"), &p.z_wall_min);
      ImGui::InputFloat(tr("Altezza massima parete (m)", "Maximum wall height (m)"), &p.z_wall_max);
      ImGui::TextWrapped("%s", tr("Visualizzazione: pavimento dalla quota minima fino alla quota minima parete (esclusa); pareti fino alla quota massima inclusa.",
                                  "Visualization: floor from its minimum height up to (but excluding) the wall minimum; walls up to and including their maximum."));
    }
    const auto error = validateParameters(p);
    if (!error.empty())
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", error.c_str());
  }

  struct CalibrationConfig
  {
    std::string map_path;
    std::string data_path;
    std::optional<SavedCalibration> saved_parameters;
    bool start_slanted = false;
    float resolution = 0.02f;
    bool plotting = true;
  };

  struct NativeFileDialogResult
  {
    enum class Status { selected, cancelled, failed };
    Status status = Status::cancelled;
    std::filesystem::path path;
    std::string error;
  };

  enum class FileDialogTarget { map, log, parameters };

  enum class ConfigurationResult
  {
    started,
    cancelled,
    failed
  };

  void configureUiStyle()
  {
    ImGui::StyleColorsDark();
    auto &style = ImGui::GetStyle();
    style.WindowRounding = 5.0f;
    style.ChildRounding = 5.0f;
    style.FrameRounding = 4.0f;
    style.PopupRounding = 5.0f;
    style.GrabRounding = 4.0f;
    style.TabRounding = 4.0f;
    style.FontScaleMain = 1.25f;
    style.FramePadding = ImVec2(6.0f, 4.0f);

    auto *colors = style.Colors;
    colors[ImGuiCol_WindowBg] = ImVec4(0.10f, 0.11f, 0.12f, 1.0f);
    colors[ImGuiCol_ChildBg] = ImVec4(0.13f, 0.14f, 0.15f, 1.0f);
    colors[ImGuiCol_PopupBg] = ImVec4(0.14f, 0.15f, 0.16f, 0.98f);
    colors[ImGuiCol_Border] = ImVec4(0.32f, 0.33f, 0.32f, 1.0f);
    colors[ImGuiCol_FrameBg] = ImVec4(0.21f, 0.22f, 0.22f, 1.0f);
    colors[ImGuiCol_FrameBgHovered] = ImVec4(0.32f, 0.31f, 0.25f, 1.0f);
    colors[ImGuiCol_FrameBgActive] = ImVec4(0.40f, 0.35f, 0.23f, 1.0f);
    colors[ImGuiCol_Button] = ImVec4(0.28f, 0.30f, 0.29f, 1.0f);
    colors[ImGuiCol_ButtonHovered] = ImVec4(0.39f, 0.41f, 0.37f, 1.0f);
    colors[ImGuiCol_ButtonActive] = ImVec4(0.48f, 0.47f, 0.37f, 1.0f);
    colors[ImGuiCol_CheckMark] = ImVec4(0.97f, 0.72f, 0.32f, 1.0f);
    colors[ImGuiCol_SliderGrab] = ImVec4(0.78f, 0.55f, 0.27f, 1.0f);
    colors[ImGuiCol_SliderGrabActive] = ImVec4(0.97f, 0.72f, 0.32f, 1.0f);
    colors[ImGuiCol_Header] = ImVec4(0.25f, 0.36f, 0.32f, 1.0f);
    colors[ImGuiCol_HeaderHovered] = ImVec4(0.31f, 0.47f, 0.40f, 1.0f);
    colors[ImGuiCol_HeaderActive] = ImVec4(0.37f, 0.54f, 0.44f, 1.0f);
    colors[ImGuiCol_Separator] = ImVec4(0.35f, 0.37f, 0.34f, 1.0f);
    colors[ImGuiCol_SeparatorHovered] = ImVec4(0.72f, 0.55f, 0.31f, 1.0f);
    colors[ImGuiCol_SeparatorActive] = ImVec4(0.92f, 0.69f, 0.35f, 1.0f);
    colors[ImGuiCol_Tab] = ImVec4(0.22f, 0.25f, 0.24f, 1.0f);
    colors[ImGuiCol_TabHovered] = ImVec4(0.33f, 0.44f, 0.37f, 1.0f);
    colors[ImGuiCol_TabSelected] = ImVec4(0.29f, 0.37f, 0.31f, 1.0f);
    colors[ImGuiCol_TabSelectedOverline] = ImVec4(0.96f, 0.70f, 0.32f, 1.0f);
    colors[ImGuiCol_TabDimmed] = ImVec4(0.18f, 0.20f, 0.19f, 1.0f);
    colors[ImGuiCol_TabDimmedSelected] = ImVec4(0.25f, 0.30f, 0.26f, 1.0f);
    colors[ImGuiCol_TabDimmedSelectedOverline] = ImVec4(0.70f, 0.51f, 0.28f, 1.0f);
    colors[ImGuiCol_TextSelectedBg] = ImVec4(0.42f, 0.58f, 0.43f, 0.55f);
    colors[ImGuiCol_NavCursor] = ImVec4(0.97f, 0.72f, 0.32f, 1.0f);
  }

  enum class ButtonColor
  {
    green,
    amber,
    red,
    purple
  };

  bool coloredButton(const char *label, ButtonColor color, ImVec2 size = ImVec2(0, 0))
  {
    const ImVec4 base = color == ButtonColor::green ? ImVec4(0.18f, 0.43f, 0.31f, 1.0f)
                        : color == ButtonColor::amber ? ImVec4(0.48f, 0.32f, 0.14f, 1.0f)
                        : color == ButtonColor::purple ? ImVec4(0.40f, 0.26f, 0.55f, 1.0f)
                                                       : ImVec4(0.48f, 0.22f, 0.20f, 1.0f);
    const ImVec4 hovered = color == ButtonColor::green ? ImVec4(0.24f, 0.55f, 0.39f, 1.0f)
                           : color == ButtonColor::amber ? ImVec4(0.61f, 0.41f, 0.18f, 1.0f)
                           : color == ButtonColor::purple ? ImVec4(0.53f, 0.36f, 0.69f, 1.0f)
                                                          : ImVec4(0.61f, 0.29f, 0.25f, 1.0f);
    const ImVec4 active = color == ButtonColor::green ? ImVec4(0.14f, 0.35f, 0.25f, 1.0f)
                          : color == ButtonColor::amber ? ImVec4(0.39f, 0.25f, 0.10f, 1.0f)
                          : color == ButtonColor::purple ? ImVec4(0.32f, 0.19f, 0.44f, 1.0f)
                                                         : ImVec4(0.38f, 0.16f, 0.15f, 1.0f);
    ImGui::PushStyleColor(ImGuiCol_Button, base);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, hovered);
    ImGui::PushStyleColor(ImGuiCol_ButtonActive, active);
    const bool clicked = ImGui::Button(label, size);
    ImGui::PopStyleColor(3);
    return clicked;
  }

  bool folderButton(const char *id)
  {
    ImGui::PushID(id);
    const bool clicked = ImGui::Button("##browse", ImVec2(40.0f, 30.0f));
    const ImVec2 minimum = ImGui::GetItemRectMin();
    const ImVec2 maximum = ImGui::GetItemRectMax();
    const ImVec2 origin(minimum.x + (maximum.x - minimum.x - 24.0f) * 0.5f,
                        minimum.y + (maximum.y - minimum.y - 20.0f) * 0.5f);
    const ImU32 folder_color = ImGui::GetColorU32(ImGui::IsItemHovered()
                                                      ? ImVec4(1.0f, 0.78f, 0.38f, 1.0f)
                                                      : ImVec4(0.94f, 0.65f, 0.26f, 1.0f));
    ImDrawList *draw_list = ImGui::GetWindowDrawList();
    draw_list->AddRectFilled(ImVec2(origin.x + 2.0f, origin.y + 2.0f),
                             ImVec2(origin.x + 12.0f, origin.y + 8.0f), folder_color, 2.0f);
    const ImVec2 folder_points[] = {
        ImVec2(origin.x, origin.y + 6.0f),
        ImVec2(origin.x + 24.0f, origin.y + 6.0f),
        ImVec2(origin.x + 21.0f, origin.y + 20.0f),
        ImVec2(origin.x, origin.y + 20.0f)};
    draw_list->AddConvexPolyFilled(folder_points, 4, folder_color);
    if (ImGui::IsItemHovered())
    {
      ImGui::BeginTooltip();
      ImGui::TextUnformatted(tr("Sfoglia file...", "Browse files..."));
      ImGui::EndTooltip();
    }
    ImGui::PopID();
    return clicked;
  }

  bool languageFlag(const char *id, bool english, bool selected)
  {
    ImGui::PushID(id);
    const bool clicked = ImGui::Button("##language", ImVec2(48.0f, 32.0f));
    const ImVec2 min = ImGui::GetItemRectMin();
    ImDrawList *draw = ImGui::GetWindowDrawList();
    const ImVec2 a(min.x + 7.0f, min.y + 6.0f);
    const ImVec2 b(a.x + 34.0f, a.y + 20.0f);
    if (english)
    {
      draw->AddRectFilled(a, b, IM_COL32(25, 45, 110, 255));
      draw->AddLine(a, b, IM_COL32(255, 255, 255, 255), 5.0f);
      draw->AddLine(ImVec2(b.x, a.y), ImVec2(a.x, b.y), IM_COL32(255, 255, 255, 255), 5.0f);
      draw->AddLine(a, b, IM_COL32(200, 30, 45, 255), 2.0f);
      draw->AddLine(ImVec2(b.x, a.y), ImVec2(a.x, b.y), IM_COL32(200, 30, 45, 255), 2.0f);
      draw->AddRectFilled(ImVec2(a.x + 13, a.y), ImVec2(a.x + 21, b.y), IM_COL32(255, 255, 255, 255));
      draw->AddRectFilled(ImVec2(a.x, a.y + 6), ImVec2(b.x, a.y + 14), IM_COL32(255, 255, 255, 255));
      draw->AddRectFilled(ImVec2(a.x + 15, a.y), ImVec2(a.x + 19, b.y), IM_COL32(200, 30, 45, 255));
      draw->AddRectFilled(ImVec2(a.x, a.y + 8), ImVec2(b.x, a.y + 12), IM_COL32(200, 30, 45, 255));
    }
    else
    {
      draw->AddRectFilled(a, ImVec2(a.x + 11, b.y), IM_COL32(0, 145, 75, 255));
      draw->AddRectFilled(ImVec2(a.x + 11, a.y), ImVec2(a.x + 23, b.y), IM_COL32(255, 255, 255, 255));
      draw->AddRectFilled(ImVec2(a.x + 23, a.y), b, IM_COL32(210, 35, 45, 255));
    }
    if (selected)
      draw->AddRect(ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), IM_COL32(255, 190, 75, 255), 4.0f, 0, 2.0f);
    if (ImGui::IsItemHovered())
      ImGui::SetTooltip("%s", english ? "English" : "Italiano");
    ImGui::PopID();
    return clicked;
  }

  void showItemTooltip(const char *text)
  {
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
    {
      ImGui::BeginTooltip();
      ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28.0f);
      ImGui::TextWrapped("%s", text);
      ImGui::PopTextWrapPos();
      ImGui::EndTooltip();
    }
  }

  void sameLineIfFits(const char *label)
  {
    const float button_width = ImGui::CalcTextSize(label).x + 2.0f * ImGui::GetStyle().FramePadding.x;
    const float right_edge = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    if (ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x + button_width <= right_edge)
      ImGui::SameLine();
  }

  void panelExpandButton(const char *id, ExpandedPanel panel)
  {
    ImGui::PushID(id);
    if (ImGui::Button(expanded_panel == panel ? tr("Ripristina", "Restore") : tr("Espandi", "Expand")))
      expanded_panel = expanded_panel == panel ? ExpandedPanel::none : panel;
    ImGui::PopID();
  }

  bool initializeMainWindow()
  {
    if (!glfwInit())
    {
      std::cerr << "Unable to initialize GLFW for the main window.\n";
      return false;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
    main_window = glfwCreateWindow(1200, 800, "Zuppo Calibrator", nullptr, nullptr);
    if (!main_window)
    {
      std::cerr << "Unable to create the main window.\n";
      glfwTerminate();
      return false;
    }

    glfwMakeContextCurrent(main_window);
    glfwSwapInterval(0);
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::GetIO().Fonts->AddFontDefaultVector();
    main_implot_context = ImPlot::CreateContext();
    configureUiStyle();
    const bool imgui_glfw_ready = ImGui_ImplGlfw_InitForOpenGL(main_window, true);
    const bool imgui_opengl_ready = imgui_glfw_ready && ImGui_ImplOpenGL3_Init("#version 130");
    if (!imgui_opengl_ready)
    {
      std::cerr << "Unable to initialize Dear ImGui for the main window.\n";
      if (imgui_glfw_ready)
        ImGui_ImplGlfw_Shutdown();
      ImPlot::DestroyContext(main_implot_context);
      ImGui::DestroyContext();
      main_implot_context = nullptr;
      glfwDestroyWindow(main_window);
      main_window = nullptr;
      glfwTerminate();
      return false;
    }
    main_ui_ready = true;
    return true;
  }

  std::filesystem::path findRepositoryRoot()
  {
    auto directory = std::filesystem::current_path();
    while (true)
    {
      if (std::filesystem::exists(directory / "assets/map/Hall/hall.png") &&
          std::filesystem::exists(directory / "dataset/calibration/Hall/hall_log.txt"))
        return directory;
      if (directory == directory.root_path())
        return std::filesystem::current_path();
      directory = directory.parent_path();
    }
  }

  NativeFileDialogResult runFileDialogCommand(std::vector<std::string> arguments)
  {
#if defined(__linux__)
    std::vector<char *> argv;
    argv.reserve(arguments.size() + 1);
    for (auto &argument : arguments)
      argv.push_back(argument.data());
    argv.push_back(nullptr);

    int output_pipe[2];
    if (pipe(output_pipe) != 0)
      return {NativeFileDialogResult::Status::failed, {}, std::strerror(errno)};

    const pid_t child = fork();
    if (child < 0)
    {
      const std::string error = std::strerror(errno);
      close(output_pipe[0]);
      close(output_pipe[1]);
      return {NativeFileDialogResult::Status::failed, {}, error};
    }

    if (child == 0)
    {
      close(output_pipe[0]);
      if (dup2(output_pipe[1], STDOUT_FILENO) < 0)
        _exit(127);
      close(output_pipe[1]);
      execvp(argv.front(), argv.data());
      _exit(127);
    }

    close(output_pipe[1]);
    std::string output;
    char buffer[512];
    int read_error = 0;
    while (true)
    {
      const ssize_t bytes_read = read(output_pipe[0], buffer, sizeof(buffer));
      if (bytes_read > 0)
      {
        output.append(buffer, static_cast<size_t>(bytes_read));
        continue;
      }
      if (bytes_read < 0 && errno == EINTR)
        continue;
      if (bytes_read < 0)
        read_error = errno;
      break;
    }
    close(output_pipe[0]);

    int child_status = 0;
    while (waitpid(child, &child_status, 0) < 0)
    {
      if (errno == EINTR)
        continue;
      return {NativeFileDialogResult::Status::failed, {}, std::strerror(errno)};
    }
    if (read_error != 0)
      return {NativeFileDialogResult::Status::failed, {}, std::strerror(read_error)};
    if (!WIFEXITED(child_status))
      return {NativeFileDialogResult::Status::failed, {}, tr("Il selettore file si e' chiuso in modo inatteso.", "The file chooser closed unexpectedly.")};
    const int exit_code = WEXITSTATUS(child_status);
    if (exit_code == 127)
      return {NativeFileDialogResult::Status::failed, {}, {}};
    if (exit_code != 0)
      return {NativeFileDialogResult::Status::cancelled, {}, {}};

    while (!output.empty() && (output.back() == '\n' || output.back() == '\r'))
      output.pop_back();
    if (output.empty())
      return {NativeFileDialogResult::Status::failed, {}, tr("Il selettore file non ha restituito un percorso.", "The file chooser returned no path.")};
    return {NativeFileDialogResult::Status::selected, std::filesystem::path(output), {}};
#else
    (void)arguments;
    return {NativeFileDialogResult::Status::failed, {},
            tr("Il selettore file nativo e' attualmente supportato solo su Linux.", "The native file chooser is currently supported only on Linux.")};
#endif
  }

  NativeFileDialogResult openNativeFileDialog(FileDialogTarget target, const std::filesystem::path &initial_directory)
  {
    const std::string title = target == FileDialogTarget::map ? tr("Seleziona immagine mappa", "Select map image")
                              : target == FileDialogTarget::log ? tr("Seleziona log dataset", "Select dataset log")
                                                                 : tr("Seleziona parametri salvati", "Select saved parameters");
    const std::string kdialog_filter = target == FileDialogTarget::map
                                           ? tr("Immagini (*.png *.pgm *.jpg *.jpeg *.bmp *.tif *.tiff)", "Images (*.png *.pgm *.jpg *.jpeg *.bmp *.tif *.tiff)")
                                       : target == FileDialogTarget::log
                                           ? tr("Log e dati (*.txt *.log *.csv);;Tutti i file (*)", "Logs and data (*.txt *.log *.csv);;All files (*)")
                                           : tr("File di testo (*.txt);;Tutti i file (*)", "Text files (*.txt);;All files (*)");
    const std::string zenity_filter = target == FileDialogTarget::map
                                          ? tr("Immagini | *.png *.pgm *.jpg *.jpeg *.bmp *.tif *.tiff", "Images | *.png *.pgm *.jpg *.jpeg *.bmp *.tif *.tiff")
                                      : target == FileDialogTarget::log
                                          ? tr("Log e dati | *.txt *.log *.csv", "Logs and data | *.txt *.log *.csv")
                                          : tr("File di testo | *.txt", "Text files | *.txt");

    auto result = runFileDialogCommand({"kdialog", "--getopenfilename", initial_directory.string(),
                                        kdialog_filter, "--title", title});
    if (result.status != NativeFileDialogResult::Status::failed || !result.error.empty())
      return result;

    result = runFileDialogCommand({"zenity", "--file-selection", "--filename=" + initial_directory.string() + "/",
                                  "--title=" + title, "--file-filter=" + zenity_filter,
                                  std::string("--file-filter=") + tr("Tutti i file | *", "All files | *")});
    if (result.status == NativeFileDialogResult::Status::failed && result.error.empty())
      result.error = tr("Nessun selettore file nativo disponibile. Installa kdialog o zenity.", "No native file chooser is available. Install kdialog or zenity.");
    return result;
  }

  void browseForFile(FileDialogTarget target, const std::array<char, 4096> &current_path,
                     std::array<char, 4096> &destination, std::string &error)
  {
    std::filesystem::path initial_directory(current_path.data());
    if (initial_directory.empty())
      initial_directory = std::filesystem::current_path();
    else if (initial_directory.has_filename())
      initial_directory = initial_directory.parent_path();
    if (initial_directory.empty())
      initial_directory = std::filesystem::current_path();
    else
      initial_directory = std::filesystem::absolute(initial_directory);

    const auto result = openNativeFileDialog(target, initial_directory);
    if (result.status == NativeFileDialogResult::Status::failed)
    {
      error = result.error;
      return;
    }
    if (result.status == NativeFileDialogResult::Status::selected)
    {
      const auto selected_path = configurationPath(result.path, std::filesystem::current_path()).string();
      if (selected_path.size() >= destination.size())
      {
        error = tr("Il percorso selezionato e' troppo lungo.", "The selected path is too long.");
        return;
      }
      destination.fill('\0');
      std::copy_n(selected_path.c_str(), std::min(selected_path.size(), destination.size() - 1),
                  destination.data());
    }
    error.clear();
  }

  ConfigurationResult showConfigurationWindow(CalibrationConfig &config)
  {
    const auto root = findRepositoryRoot();
    const auto working_directory = std::filesystem::current_path();
    config.map_path = configurationPath(root / "assets/map/Hall/hall.png", working_directory).string();
    config.data_path = configurationPath(root / "dataset/calibration/Hall/hall_log.txt", working_directory).string();

    if (!main_ui_ready)
      return ConfigurationResult::failed;

    std::array<char, 4096> map_path{};
    std::array<char, 4096> data_path{};
    std::array<char, 4096> parameters_path{};
    std::copy_n(config.map_path.c_str(), std::min(config.map_path.size(), map_path.size() - 1), map_path.data());
    std::copy_n(config.data_path.c_str(), std::min(config.data_path.size(), data_path.size() - 1), data_path.data());
    bool started = false;
    std::string validation_message;

    while (!glfwWindowShouldClose(main_window) && !started)
    {
      glfwPollEvents();
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();

      ImGui::SetNextWindowPos(ImVec2(0, 0));
      ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
      ImGui::Begin("Configurazione calibrazione", nullptr,
                   ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                       ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);
      const ImVec2 available = ImGui::GetContentRegionAvail();
      const float card_width = std::min(920.0f, std::max(360.0f, available.x - 40.0f));
      const float card_height = std::min(740.0f, std::max(300.0f, available.y - 32.0f));
      ImGui::SetCursorPos(ImVec2(std::max(16.0f, (available.x - card_width) * 0.5f),
                                 std::max(12.0f, (available.y - card_height) * 0.5f)));
      ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, 10.0f);
      ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(24.0f, 22.0f));
      ImGui::BeginChild("Setup card", ImVec2(card_width, card_height), true);

      ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "ZUPPO CALIBRATOR  /  SETUP");
      ImGui::SameLine();
      ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(), ImGui::GetWindowWidth() - 132.0f));
      if (languageFlag("italiano", false, ui_language == UiLanguage::italian))
        ui_language = UiLanguage::italian;
      ImGui::SameLine();
      if (languageFlag("english", true, ui_language == UiLanguage::english))
        ui_language = UiLanguage::english;
      ImGui::Spacing();
      ImGui::SetWindowFontScale(1.45f);
      ImGui::TextUnformatted(tr("Configura una calibrazione", "Configure calibration"));
      ImGui::SetWindowFontScale(1.0f);
      ImGui::TextDisabled("%s", tr("Scegli mappa, dataset e modalita'. I percorsi Hall sono gia' selezionati.", "Choose map, dataset and mode. Hall paths are preselected."));
      ImGui::Spacing();

      ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.16f, 0.17f, 0.18f, 1.0f));
      ImGui::BeginChild("File di input", ImVec2(0, 330), true);
      ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "%s", tr("01  FILE DI INPUT", "01  INPUT FILES"));
      ImGui::TextDisabled("%s", tr("Percorsi relativi alla cartella di avvio; YAML accanto alla mappa.", "Paths relative to launch directory; YAML next to map."));
      ImGui::Spacing();

      const auto path_row = [](const char *label, const char *input_id, const char *button_id,
                               std::array<char, 4096> &path,
                               FileDialogTarget target, std::string &error)
      {
        ImGui::TextUnformatted(label);
        const float button_width = 40.0f;
        ImGui::SetNextItemWidth(std::max(120.0f, ImGui::GetContentRegionAvail().x - button_width -
                                                        ImGui::GetStyle().ItemSpacing.x));
        ImGui::InputText(input_id, path.data(), path.size());
        ImGui::SameLine();
        if (folderButton(button_id))
          browseForFile(target, path, path, error);
        ImGui::Spacing();
      };
      path_row(tr("Immagine mappa", "Map image"), "##map_path", "mappa", map_path, FileDialogTarget::map, validation_message);
      path_row(tr("Log del dataset", "Dataset log"), "##data_path", "log", data_path, FileDialogTarget::log, validation_message);
      path_row(tr("Parametri salvati (facoltativo)", "Saved parameters (optional)"), "##parameters_path", "parametri", parameters_path,
               FileDialogTarget::parameters, validation_message);
      ImGui::TextDisabled("%s", tr("Lascia vuoto per usare i parametri iniziali contenuti nel log.", "Leave empty to use the initial parameters from the log."));
      ImGui::EndChild();
      ImGui::PopStyleColor();

      ImGui::Spacing();
      ImGui::PushStyleColor(ImGuiCol_ChildBg, ImVec4(0.16f, 0.17f, 0.18f, 1.0f));
      ImGui::BeginChild("Opzioni calibrazione", ImVec2(0, 176), true);
      ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "%s", tr("02  OPZIONI", "02  OPTIONS"));
      ImGui::Spacing();
      ImGui::TextUnformatted(tr("Sensore iniziale", "Starting sensor"));
      if (ImGui::RadioButton(tr("Orizzontale", "Horizontal"), !config.start_slanted))
        config.start_slanted = false;
      ImGui::SameLine(180.0f);
      if (ImGui::RadioButton(tr("Inclinato", "Slanted"), config.start_slanted))
        config.start_slanted = true;
      ImGui::SetNextItemWidth(250.0f);
      ImGui::InputFloat(tr("Risoluzione mappa (m/pixel)", "Map resolution (m/pixel)"), &config.resolution, 0.001f, 0.01f, "%.4f");
      ImGui::Checkbox(tr("Mostra visualizzazioni durante la calibrazione", "Show visualizations during calibration"), &config.plotting);
      ImGui::EndChild();
      ImGui::PopStyleColor();

      ImGui::Spacing();
      ImGui::TextDisabled("%s", tr("Dopo la calibrazione potrai ripetere, salvare o passare alla fase successiva.", "After calibration, you can repeat, save, or proceed to the next stage."));
      if (!validation_message.empty())
      {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", validation_message.c_str());
      }

      ImGui::Spacing();
      const char *cancel_label = tr("Annulla", "Cancel");
      const char *start_label = tr("Avvia calibrazione", "Start calibration");
      const float padding = ImGui::GetStyle().FramePadding.x * 2.0f;
      const float cancel_width = std::max(120.0f, ImGui::CalcTextSize(cancel_label).x + padding);
      const float start_width = std::max(168.0f, ImGui::CalcTextSize(start_label).x + padding);
      const float action_width = cancel_width + start_width + ImGui::GetStyle().ItemSpacing.x;
      const bool actions_fit = action_width <= ImGui::GetContentRegionAvail().x;
      ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(),
                                    ImGui::GetWindowWidth() - (actions_fit ? action_width : cancel_width) -
                                        ImGui::GetStyle().WindowPadding.x));
      if (ImGui::Button(cancel_label, ImVec2(cancel_width, 42)))
        glfwSetWindowShouldClose(main_window, GLFW_TRUE);
      if (actions_fit)
        ImGui::SameLine();
      else
        ImGui::SetCursorPosX(std::max(ImGui::GetCursorPosX(),
                                      ImGui::GetWindowWidth() - start_width - ImGui::GetStyle().WindowPadding.x));
      if (coloredButton(start_label, ButtonColor::green, ImVec2(start_width, 42)))
      {
        const std::filesystem::path map_file(map_path.data());
        auto yaml_file = map_file;
        yaml_file.replace_extension(".yaml");
        const std::filesystem::path log_file(data_path.data());
        if (map_file.empty() || !std::filesystem::is_regular_file(map_file))
          validation_message = tr("Il file immagine della mappa non esiste.", "The map image file does not exist.");
        else if (!std::filesystem::is_regular_file(yaml_file))
          validation_message = tr("Non trovo il file YAML della mappa accanto all'immagine.", "The map YAML file was not found next to the image.");
        else if (!std::filesystem::is_regular_file(log_file))
          validation_message = tr("Il file di log del dataset non esiste.", "The dataset log file does not exist.");
        else if (!std::isfinite(config.resolution) || config.resolution <= 0.0f)
          validation_message = tr("La risoluzione deve essere un numero positivo.", "Resolution must be a positive number.");
        else
        {
          try
          {
            std::optional<SavedCalibration> saved;
            if (parameters_path[0] != '\0')
              saved = loadSavedCalibration(parameters_path.data());
            config.map_path = map_path.data();
            config.data_path = data_path.data();
            config.saved_parameters = std::move(saved);
            validation_message.clear();
            started = true;
          }
          catch (const std::runtime_error &error)
          {
            validation_message = error.what();
          }
        }
      }
      ImGui::EndChild();
      ImGui::PopStyleVar(2);
      ImGui::End();

      ImGui::Render();
      int display_width = 0;
      int display_height = 0;
      glfwGetFramebufferSize(main_window, &display_width, &display_height);
      glViewport(0, 0, display_width, display_height);
      glClearColor(0.10f, 0.10f, 0.12f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT);
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      glfwSwapBuffers(main_window);
    }

    return started ? ConfigurationResult::started : ConfigurationResult::cancelled;
  }
}

void renderMainUiFrame()
{
  if (!main_ui_ready || glfwWindowShouldClose(main_window))
    return;

  pollPolyscopeViewer();
  glfwMakeContextCurrent(main_window);
  glfwPollEvents();
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();

  ImGui::SetNextWindowPos(ImVec2(0, 0));
  ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
  ImGui::Begin("Zuppo Calibrator", nullptr,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);
  ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "%s", tr("Zuppo - visualizzazioni calibrazione", "Zuppo - calibration views"));
  if (ui_phase == UiPhase::awaiting_replay)
  {
    ImGui::Checkbox(tr("Mostra visualizzazioni durante il replay", "Show visualizations during replay"), &plotting_enabled);
    if (coloredButton(tr("Avvia replay", "Start replay"), ButtonColor::green))
    {
      calibration_message = validateParameters(pending_parameters);
      if (calibration_message.empty())
        ui_phase = UiPhase::replaying;
    }
    ImGui::SameLine();
    ImGui::TextUnformatted(restarting_from_log
                              ? tr("Parametri nominali del log ripristinati. Avvia il replay quando sei pronto.", "Nominal log parameters restored. Start replay when ready.")
                              : tr("Mappa caricata. Avvia il replay quando sei pronto.", "Map loaded. Start replay when ready."));
    if (!calibration_message.empty())
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", calibration_message.c_str());
  }
  else if (ui_phase == UiPhase::replaying || ui_phase == UiPhase::paused)
  {
    const bool paused = ui_phase == UiPhase::paused;
    if (coloredButton(paused ? tr("Riprendi", "Resume") : tr("Pausa", "Pause"), paused ? ButtonColor::green : ButtonColor::amber))
      ui_phase = paused ? UiPhase::replaying : UiPhase::paused;
    ImGui::SameLine();
    ImGui::TextColored(paused ? ImVec4(1.0f, 0.75f, 0.37f, 1.0f)
                              : ImVec4(0.55f, 0.87f, 0.66f, 1.0f),
                       "%s", test_replay_active
                                 ? (paused ? tr("Replay di prova in pausa.", "Test replay paused.") : tr("Replay di prova in corso.", "Test replay in progress."))
                                 : (paused ? tr("Calibrazione in pausa.", "Calibration paused.") : tr("Calibrazione in corso.", "Calibration in progress.")));
  }
  else if (ui_phase == UiPhase::awaiting_slanted_start)
  {
    if (coloredButton(tr("Avvia calibrazione inclinata", "Start slanted calibration"), ButtonColor::green))
      ui_phase = UiPhase::replaying;
    ImGui::SameLine();
    ImGui::TextWrapped("%s", tr("Anteprime pronte: consulta Pavimento e pareti - prima e Nuvola 3D prima di avviare.", "Pre-calibration previews are ready: inspect Floor and walls - before and 3D cloud before starting."));
    ImGui::TextDisabled("%s", tr("Gli iperparametri modificati ora si applicano alla prossima calibrazione, non a questa.", "Hyperparameter changes now apply to the next calibration, not this one."));
  }
  else if (ui_phase == UiPhase::awaiting_calibration_choice)
  {
    ImGui::TextColored(ImVec4(0.55f, 0.87f, 0.66f, 1.0f), "%s",
                       horizontal_calibration ? tr("Calibrazione orizzontale completata.", "Horizontal calibration complete.")
                                              : tr("Calibrazione inclinata completata.", "Slanted calibration complete."));
    ImGui::Checkbox(tr("Mostra visualizzazioni durante il prossimo replay", "Show visualizations during the next replay"), &plotting_enabled);
    ImGui::BeginDisabled(pending_calibration_choice != CalibrationChoice::none);
    if (coloredButton(tr("Ripeti calibrazione", "Repeat calibration"), ButtonColor::amber))
      calibration_choice = CalibrationChoice::repeat;
    sameLineIfFits(tr("Ripristina parametri del log", "Restore log parameters"));
    if (coloredButton(tr("Ripristina parametri del log", "Restore log parameters"), ButtonColor::amber))
      calibration_choice = CalibrationChoice::reset_robot;
    showItemTooltip(tr("Annulla le calibrazioni correnti, ripristina i parametri nominali del robot dal log e ricomincia dalla calibrazione orizzontale. Gli iperparametri e i file salvati non vengono modificati.",
                       "Discards the current calibrations, restores the nominal robot parameters from the log and restarts horizontal calibration. Hyperparameters and saved files are unchanged."));
    sameLineIfFits(tr("Salva parametri", "Save parameters"));
    if (coloredButton(tr("Salva parametri", "Save parameters"), ButtonColor::green))
      calibration_choice = CalibrationChoice::save;
    if (horizontal_calibration)
    {
      sameLineIfFits(tr("Prova", "Test"));
      ImGui::BeginDisabled(test_available);
      if (coloredButton(tr("Prova", "Test"), ButtonColor::purple))
        calibration_choice = CalibrationChoice::test;
      ImGui::EndDisabled();
      showItemTooltip(tr("Rielabora il log con i parametri calibrati e confronta odometria e localizzazione con il risultato precedente.",
                         "Replays the log with calibrated parameters and compares odometry and localization with the previous result."));
      sameLineIfFits(tr("Passa al LiDAR inclinato", "Switch to slanted LiDAR"));
      if (coloredButton(tr("Passa al LiDAR inclinato", "Switch to slanted LiDAR"), ButtonColor::green))
        calibration_choice = CalibrationChoice::next;
    }
    sameLineIfFits(tr("Termina", "Finish"));
    if (coloredButton(tr("Termina", "Finish"), ButtonColor::red))
      calibration_choice = CalibrationChoice::quit;
    ImGui::EndDisabled();
    if (pending_calibration_choice != CalibrationChoice::none)
    {
      const char *popup_id = tr("Salvare la calibrazione?###save_confirmation",
                                "Save calibration?###save_confirmation");
      if (!ImGui::IsPopupOpen(popup_id))
        ImGui::OpenPopup(popup_id);
      ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
      if (ImGui::BeginPopupModal(popup_id, nullptr, ImGuiWindowFlags_AlwaysAutoResize))
      {
        ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
        ImGui::TextUnformatted(tr("Vuoi salvare i parametri prima di proseguire?", "Save parameters before continuing?"));
        if (!calibration_message.empty())
          ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", calibration_message.c_str());
        ImGui::Separator();
        if (coloredButton(tr("Salva e prosegui", "Save and continue"), ButtonColor::green))
        {
          calibration_choice = CalibrationChoice::save_and_leave;
          ImGui::CloseCurrentPopup();
        }
        sameLineIfFits(tr("Prosegui senza salvare", "Continue without saving"));
        if (coloredButton(tr("Prosegui senza salvare", "Continue without saving"), ButtonColor::amber))
        {
          calibration_choice = CalibrationChoice::leave_without_saving;
          ImGui::CloseCurrentPopup();
        }
        sameLineIfFits(tr("Annulla", "Cancel"));
        if (ImGui::Button(tr("Annulla", "Cancel")) || ImGui::IsKeyPressed(ImGuiKey_Escape))
        {
          calibration_choice = CalibrationChoice::cancel;
          ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
      }
    }
    if (!calibration_message.empty() && pending_calibration_choice == CalibrationChoice::none)
    {
      ImGui::TextColored(calibration_save_error ? ImVec4(1.0f, 0.35f, 0.3f, 1.0f)
                                               : ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                         "%s", calibration_message.c_str());
    }
  }
  else
  {
    ImGui::TextUnformatted(tr("Elaborazione in corso.", "Processing."));
  }
  if (log_progress)
  {
    const auto &progress = *log_progress;
    const char *label = "";
    switch (progress.stage)
    {
    case LogProgressStage::reading: label = tr("Lettura del log", "Reading log"); break;
    case LogProgressStage::assembling_scans: label = tr("Assemblaggio scansioni", "Assembling scans"); break;
    case LogProgressStage::matching_frames: label = tr("Associazione frame", "Matching frames"); break;
    case LogProgressStage::deskewing_horizontal: label = tr("Correzione scansioni orizzontali", "Deskewing horizontal scans"); break;
    case LogProgressStage::deskewing_slanted: label = tr("Correzione scansioni inclinate", "Deskewing slanted scans"); break;
    case LogProgressStage::matching_horizontal: label = tr("Associazione frame orizzontali", "Matching horizontal frames"); break;
    case LogProgressStage::matching_slanted: label = tr("Associazione frame inclinati", "Matching slanted frames"); break;
    case LogProgressStage::replaying_trajectory: label = tr("Replay traiettoria", "Replaying trajectory"); break;
    case LogProgressStage::localizing_horizontal: label = tr("Localizzazione e raccolta calibrazione orizzontale", "Localization and horizontal calibration collection"); break;
    case LogProgressStage::collecting_localization: label = tr("Raccolta posizioni di localizzazione", "Collecting localization poses"); break;
    case LogProgressStage::collecting_slanted: label = tr("Raccolta calibrazione inclinata", "Collecting slanted calibration"); break;
    }
    if (progress.stage == LogProgressStage::assembling_scans || progress.stage == LogProgressStage::matching_frames)
      ImGui::Text("%s - LiDAR %zu", label, progress.lidar_idx);
    else
      ImGui::TextUnformatted(label);
    const float fraction = progress.total == 0 ? 1.0f :
        static_cast<float>(std::min(progress.completed, progress.total)) / static_cast<float>(progress.total);
    ImGui::ProgressBar(fraction, ImVec2(-1.0f, 0.0f));
  }
  ImGui::Separator();

  const int selected_tab = requested_tab;
  requested_tab = -1;
  if (ImGui::BeginTabBar("Visualizzazioni"))
  {
    if (ImGui::BeginTabItem(tr("Mappa e grafici###map_and_plots", "Map and plots###map_and_plots"), nullptr, selected_tab == 0 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      const auto panel_mode = expanded_panel;
      const bool show_map = panel_mode == ExpandedPanel::none || panel_mode == ExpandedPanel::map;
      const bool show_plots = panel_mode != ExpandedPanel::map;
      static float map_fraction = 0.5f;
      constexpr float splitter_width = 8.0f;
      const ImVec2 panel_area = ImGui::GetContentRegionAvail();
      const float usable_width = std::max(2.0f, panel_area.x - splitter_width);
      const float min_panel_width = std::min(200.0f, usable_width * 0.4f);
      const float map_width = std::clamp(usable_width * map_fraction, min_panel_width,
                                         usable_width - min_panel_width);
      static float map_zoom = 1.0f;
      static ImVec2 map_pan(0.0f, 0.0f);

      if (show_map)
      {
        ImGui::BeginChild("Pannello mappa", ImVec2(show_plots ? map_width : panel_area.x, panel_area.y), true);
        ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "%s", tr("Mappe", "Maps"));
        sameLineIfFits(panel_mode == ExpandedPanel::map ? tr("Ripristina", "Restore") : tr("Espandi", "Expand"));
        panelExpandButton("mappa", ExpandedPanel::map);
        if (slanted_context ? !displayed_canvases.contains(slanted_map_before) &&
                                  !displayed_canvases.contains(slanted_map_after)
                            : displayed_canvases.empty())
        {
          ImGui::TextDisabled("%s", tr("Le mappe appariranno qui durante la calibrazione.", "Maps will appear here during calibration."));
        }
        else
        {
          if (ImGui::Button(tr("Adatta mappa", "Fit map")))
          {
            map_zoom = 1.0f;
            map_pan = ImVec2(0.0f, 0.0f);
          }
          ImGui::SameLine();
          ImGui::TextDisabled("%s", tr("Rotellina: zoom | Trascina col tasto destro o centrale: sposta", "Wheel: zoom | Right or middle drag: pan"));

          if (ImGui::BeginTabBar("Mappe disponibili"))
          {
            for (const auto &[name, canvas] : displayed_canvases)
            {
              if (slanted_context && name != slanted_map_before && name != slanted_map_after)
                continue;
              const auto tab_flags = name == requested_canvas ? ImGuiTabItemFlags_SetSelected : 0;
              const std::string label = (name == "Mappa" ? tr("Mappa", "Map")
                                         : name == "Mappa distanze" ? tr("Mappa distanze", "Distance map")
                                         : name == slanted_map_before ? tr("Pavimento e pareti - prima", "Floor and walls - before")
                                         : name == slanted_map_after ? tr("Pavimento e pareti - dopo", "Floor and walls - after")
                                         : name.c_str()) + std::string("###") + name;
              if (!ImGui::BeginTabItem(label.c_str(), nullptr, tab_flags))
                continue;

              if (name == "Localized" && !slanted_context && horizontal_calibration &&
                  ui_phase == UiPhase::awaiting_calibration_choice && horizontal_replay.available())
              {
                uint64_t frame = horizontal_replay.currentFrame();
                const uint64_t last_frame = horizontal_replay.frameCount();
                const uint64_t first_frame = 0;
                ImGui::BeginDisabled(frame == first_frame);
                if (ImGui::Button(tr("Precedente", "Previous")))
                  --frame;
                ImGui::EndDisabled();
                ImGui::SameLine();
                ImGui::BeginDisabled(frame == last_frame);
                if (ImGui::Button(tr("Successivo", "Next")))
                  ++frame;
                ImGui::EndDisabled();
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderScalar("##frame_replay", ImGuiDataType_U64,
                                    &frame, &first_frame, &last_frame, "Frame %llu");
                if (frame != horizontal_replay.currentFrame())
                {
                  displayed_canvases.at(name) = horizontal_replay.seek(static_cast<size_t>(frame)).clone();
                  dirty_canvases.insert(name);
                }
                ImGui::TextDisabled(tr("Frame %llu / %llu (0 = mappa iniziale)",
                                       "Frame %llu / %llu (0 = initial map)"),
                                    static_cast<unsigned long long>(frame),
                                    static_cast<unsigned long long>(last_frame));
              }

              auto &texture = canvas_textures[name];
              if (texture == 0)
              {
                glGenTextures(1, &texture);
                dirty_canvases.insert(name);
              }

              cv::Mat rgba;
              if (dirty_canvases.contains(name))
              {
                if (!canvasToDisplayRgba(canvas, rgba))
                {
                  ImGui::TextDisabled("%s", tr("Formato immagine non supportato.", "Unsupported image format."));
                  ImGui::EndTabItem();
                  continue;
                }

                glBindTexture(GL_TEXTURE_2D, texture);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rgba.cols, rgba.rows, 0,
                             GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
                dirty_canvases.erase(name);
              }

              const ImVec2 viewport_min = ImGui::GetCursorScreenPos();
              const ImVec2 available = ImGui::GetContentRegionAvail();
              const ImVec2 viewport_size(std::max(available.x, 1.0f),
                                         std::max(available.y, 1.0f));
              ImGui::InvisibleButton(("Viewport mappa##" + name).c_str(), viewport_size,
                                     ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
              const auto &io = ImGui::GetIO();
              if (ImGui::IsItemHovered() && io.MouseWheel != 0.0f)
              {
                const ImVec2 center(viewport_min.x + viewport_size.x * 0.5f,
                                    viewport_min.y + viewport_size.y * 0.5f);
                const ImVec2 pointer_offset(io.MousePos.x - center.x, io.MousePos.y - center.y);
                const float old_zoom = map_zoom;
                map_zoom = std::clamp(map_zoom * std::pow(1.15f, io.MouseWheel), 0.1f, 16.0f);
                const float zoom_ratio = map_zoom / old_zoom;
                map_pan.x = pointer_offset.x - (pointer_offset.x - map_pan.x) * zoom_ratio;
                map_pan.y = pointer_offset.y - (pointer_offset.y - map_pan.y) * zoom_ratio;
              }
              if (ImGui::IsItemActive() &&
                  (ImGui::IsMouseDragging(ImGuiMouseButton_Right) ||
                   ImGui::IsMouseDragging(ImGuiMouseButton_Middle)))
              {
                map_pan.x += io.MouseDelta.x;
                map_pan.y += io.MouseDelta.y;
              }

              const float image_width = static_cast<float>(canvas.cols);
              const float image_height = static_cast<float>(canvas.rows);
              float fit_scale = std::min(viewport_size.x / image_width,
                                         viewport_size.y / image_height);
              if (show_plots)
                fit_scale = std::min(fit_scale, 1.0f);
              const ImVec2 image_size(image_width * fit_scale * map_zoom,
                                      image_height * fit_scale * map_zoom);
              const ImVec2 center(viewport_min.x + viewport_size.x * 0.5f,
                                  viewport_min.y + viewport_size.y * 0.5f);
              const ImVec2 image_min(center.x + map_pan.x - image_size.x * 0.5f,
                                     center.y + map_pan.y - image_size.y * 0.5f);
              ImDrawList *draw_list = ImGui::GetWindowDrawList();
              draw_list->PushClipRect(viewport_min,
                                      ImVec2(viewport_min.x + viewport_size.x,
                                             viewport_min.y + viewport_size.y),
                                      true);
              draw_list->AddImage(static_cast<ImTextureID>(texture), image_min,
                                  ImVec2(image_min.x + image_size.x, image_min.y + image_size.y),
                                  ImVec2(0, 1), ImVec2(1, 0));
              draw_list->PopClipRect();
              ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
            requested_canvas.clear();
          }
        }
        ImGui::EndChild();
      }

      if (show_map && show_plots)
      {
        ImGui::SameLine(0, 0);
        ImGui::InvisibleButton("Ridimensiona pannelli", ImVec2(splitter_width, panel_area.y));
        const bool splitter_hovered = ImGui::IsItemHovered();
        const bool splitter_active = ImGui::IsItemActive();
        if (splitter_hovered || splitter_active)
          ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
        if (splitter_active)
          map_fraction = std::clamp((map_width + ImGui::GetIO().MouseDelta.x) / usable_width,
                                    min_panel_width / usable_width,
                                    1.0f - min_panel_width / usable_width);
        ImGui::GetWindowDrawList()->AddRectFilled(
            ImGui::GetItemRectMin(), ImGui::GetItemRectMax(),
            ImGui::GetColorU32(splitter_active ? ImGuiCol_SeparatorActive
                                               : splitter_hovered ? ImGuiCol_SeparatorHovered
                                                                  : ImGuiCol_Separator));

        ImGui::SameLine(0, 0);
      }
      if (show_plots)
      {
        ImGui::BeginChild("Pannello traiettoria", ImVec2(show_map ? usable_width - map_width : panel_area.x, panel_area.y), true);
        ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "%s",
                           slanted_context ? tr("Costo calibrazione inclinata", "Slanted calibration cost")
                                           : tr("Traiettoria e costo", "Trajectory and cost"));
        if (!displayed_calibrated.empty() && !displayed_localized.empty())
          ImGui::TextWrapped("%s", tr("La localizzazione mostrata qui precede la calibrazione. Usa Prova per ricalcolarla.", "Localization shown here is from before calibration. Use Test to recompute it."));
        if (displayed_odometry.empty() && displayed_localized.empty() &&
            displayed_calibrated.empty() && displayed_cost.empty())
        {
          if (panel_mode == ExpandedPanel::trajectory || panel_mode == ExpandedPanel::cost)
            panelExpandButton("grafico vuoto", panel_mode);
          ImGui::TextDisabled("%s", slanted_context
                                         ? tr("Il costo apparira' al termine della calibrazione.", "The cost will appear after calibration.")
                                         : tr("I grafici appariranno qui durante la calibrazione.", "Plots will appear here during calibration."));
        }
        else
        {
          const bool has_trajectory = panel_mode != ExpandedPanel::cost &&
                                      (!displayed_odometry.empty() || !displayed_localized.empty() ||
                                       !displayed_calibrated.empty());
          const bool has_cost = panel_mode != ExpandedPanel::trajectory && !displayed_cost.empty();
          if (!has_trajectory && !has_cost)
          {
            panelExpandButton("grafico vuoto", panel_mode);
            ImGui::TextDisabled("%s", tr("Il grafico selezionato non e' ancora disponibile.", "The selected plot is not yet available."));
          }
          const bool show_splitter = has_trajectory && has_cost;
          static float trajectory_fraction = 0.65f;
          constexpr float plot_splitter_height = 8.0f;
          const float spacing = ImGui::GetStyle().ItemSpacing.y;
          const float available_height = ImGui::GetContentRegionAvail().y;
          const float control_height = ImGui::GetFrameHeightWithSpacing();
          const float usable_height = std::max(2.0f, available_height - (show_splitter ? plot_splitter_height + 2.0f * spacing + 2.0f * control_height : control_height));
          const float minimum_height = std::min(120.0f, usable_height * 0.4f);
          const float trajectory_height = std::clamp(usable_height * trajectory_fraction,
                                                     minimum_height, usable_height - minimum_height);
          if (has_trajectory)
          {
            panelExpandButton("traiettoria", ExpandedPanel::trajectory);
            if (ImPlot::BeginPlot(tr("Traiettoria", "Trajectory"), ImVec2(-1, show_splitter ? trajectory_height : -1)))
            {
              ImPlot::SetupAxes("X [m]", "Y [m]");
              if (!displayed_odometry.empty())
                plotTrajectory(displayed_odometry, TrajectoryKind::odometry);
              if (!displayed_localized.empty())
                plotTrajectory(displayed_localized, TrajectoryKind::localized);
              if (!displayed_calibrated.empty())
                plotTrajectory(displayed_calibrated, TrajectoryKind::calibrated);
              ImPlot::EndPlot();
            }
          }
          if (show_splitter)
          {
            ImGui::InvisibleButton("Ridimensiona traiettoria e costo",
                                   ImVec2(ImGui::GetContentRegionAvail().x, plot_splitter_height));
            const bool hovered = ImGui::IsItemHovered();
            const bool active = ImGui::IsItemActive();
            if (hovered || active)
              ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            if (active)
              trajectory_fraction = std::clamp((trajectory_height + ImGui::GetIO().MouseDelta.y) / usable_height,
                                               minimum_height / usable_height, 1.0f - minimum_height / usable_height);
            ImGui::GetWindowDrawList()->AddRectFilled(
                ImGui::GetItemRectMin(), ImGui::GetItemRectMax(),
                ImGui::GetColorU32(active ? ImGuiCol_SeparatorActive
                                          : hovered ? ImGuiCol_SeparatorHovered
                                                    : ImGuiCol_Separator));
          }
          if (has_cost)
          {
            panelExpandButton("costo", ExpandedPanel::cost);
            drawCostPlot(tr("Costo", "Cost"), tr("Iterazioni", "Iterations"),
                         displayed_cost, slanted_cost_needs_fit);
          }
        }
        ImGui::EndChild();
      }
      ImGui::EndTabItem();
    }

    if (test_available &&
        ImGui::BeginTabItem(tr("Prova parametri", "Test parameters"), nullptr, selected_tab == 1 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      ImGui::TextWrapped("%s", tr("Confronto tra la localizzazione precedente e le traiettorie ricalcolate con odometria, posa LiDAR e deskew calibrati.",
                                   "Compare previous localization with trajectories recomputed using calibrated odometry, LiDAR pose and deskew."));
      if (test_replay_active)
        ImGui::TextDisabled("%s", tr("Replay in corso: il grafico apparira' al termine.", "Replay in progress: the plot will appear when it completes."));
      else
      {
        if (test_plot_needs_fit)
          ImPlot::SetNextAxesToFit();
        if (ImPlot::BeginPlot(tr("Traiettorie della prova", "Test trajectories"), ImVec2(-1, -1)))
        {
          test_plot_needs_fit = false;
          ImPlot::SetupAxes("X [m]", "Y [m]");
          if (!test_localized_before.empty())
            plotTrajectory(test_localized_before, TrajectoryKind::localized_before);
          if (!test_odometry.empty())
            plotTrajectory(test_odometry, TrajectoryKind::calibrated);
          if (!test_localized.empty())
            plotTrajectory(test_localized, TrajectoryKind::localized_after);
          ImPlot::EndPlot();
        }
      }
      ImGui::EndTabItem();
    }

    if (ImGui::BeginTabItem(tr("Iperparametri", "Hyperparameters"), nullptr, selected_tab == 3 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      renderParameterSettings();
      ImGui::EndTabItem();
    }

    if (ImGui::BeginTabItem(tr("Nuvola 3D", "3D cloud"), nullptr, selected_tab == 2 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      if (ImGui::Button(tr("Ripristina vista 3D", "Reset 3D view")))
        cloud_view = CloudView{};
      sameLineIfFits(tr("Apri in Polyscope", "Open in Polyscope"));
      const bool no_cloud = displayed_walls.empty() && displayed_floor.empty();
#if defined(__linux__)
      ImGui::BeginDisabled(no_cloud || polyscope_process > 0);
      if (ImGui::Button(tr("Apri in Polyscope", "Open in Polyscope")))
        launchPolyscopeViewer();
      ImGui::EndDisabled();
      showItemTooltip(tr("Apre la nuvola in una finestra separata, aggiornata automaticamente con i nuovi risultati.",
                         "Opens the cloud in a separate window, automatically updated with new results."));
#else
      ImGui::BeginDisabled();
      ImGui::Button(tr("Apri in Polyscope", "Open in Polyscope"));
      ImGui::EndDisabled();
      showItemTooltip(tr("Disponibile solo su Linux.", "Available only on Linux."));
      (void)no_cloud;
#endif
      sameLineIfFits(tr("Sinistro: ruota | Destro: sposta | Rotellina: zoom", "Left: rotate | Right: pan | Wheel: zoom"));
      ImGui::TextWrapped("%s", tr("Sinistro: ruota | Destro: sposta | Rotellina: zoom", "Left: rotate | Right: pan | Wheel: zoom"));
      if (!polyscope_error.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", polyscope_error.c_str());

      const ImVec2 area_min = ImGui::GetCursorScreenPos();
      const ImVec2 available = ImGui::GetContentRegionAvail();
      const ImVec2 area_size(std::max(available.x, 1.0f), std::max(available.y, 1.0f));
      ImGui::InvisibleButton("Area nuvola 3D", area_size,
                             ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
      const auto &io = ImGui::GetIO();
      if (ImGui::IsItemActive())
      {
        if (ImGui::IsMouseDragging(ImGuiMouseButton_Left))
          cloud_view.rotate(io.MouseDelta);
        else if (ImGui::IsMouseDragging(ImGuiMouseButton_Right))
          cloud_view.move(io.MouseDelta);
      }
      if (ImGui::IsItemHovered() && io.MouseWheel != 0.0f)
        cloud_view.scale(io.MouseWheel, ImVec2(io.MousePos.x - area_min.x - area_size.x * 0.5f,
                                               io.MousePos.y - area_min.y - area_size.y * 0.5f));
      ImDrawList *draw_list = ImGui::GetWindowDrawList();
      draw_list->AddRectFilled(area_min, ImVec2(area_min.x + area_size.x, area_min.y + area_size.y),
                               IM_COL32(20, 23, 28, 255));
      draw_list->PushClipRect(area_min, ImVec2(area_min.x + area_size.x, area_min.y + area_size.y), true);
      if (!cloud_error.empty())
      {
        draw_list->AddText(ImVec2(area_min.x + 16, area_min.y + 16),
                           IM_COL32(255, 100, 90, 255), cloud_error.c_str());
      }
      else if (cloud_renderer.empty())
      {
        draw_list->AddText(ImVec2(area_min.x + 16, area_min.y + 16),
                           IM_COL32(190, 190, 190, 255), tr("La nuvola 3D apparira' qui.", "The 3D cloud will appear here."));
      }
      else
      {
        try
        {
          const int width = std::max(1, static_cast<int>(std::ceil(area_size.x * io.DisplayFramebufferScale.x)));
          const int height = std::max(1, static_cast<int>(std::ceil(area_size.y * io.DisplayFramebufferScale.y)));
          const auto texture = cloud_renderer.render(width, height, area_size.x, area_size.y,
                                                      cloud_view.yaw, cloud_view.pitch, cloud_view.zoom,
                                                      cloud_view.pan.x, cloud_view.pan.y);
          draw_list->AddImage(static_cast<ImTextureID>(texture), area_min,
                              ImVec2(area_min.x + area_size.x, area_min.y + area_size.y),
                              ImVec2(0, 1), ImVec2(1, 0));
        }
        catch (const std::runtime_error &error)
        {
          cloud_error = std::string(tr("Errore vista 3D: ", "3D view error: ")) + error.what();
          std::cerr << cloud_error << std::endl;
          draw_list->AddText(ImVec2(area_min.x + 16, area_min.y + 16),
                             IM_COL32(255, 100, 90, 255), cloud_error.c_str());
        }
        draw_list->AddText(ImVec2(area_min.x + 12, area_min.y + 12),
                           IM_COL32(220, 220, 220, 255), tr("Pavimento: blu  Pareti: rosso", "Floor: blue  Walls: red"));
      }
      draw_list->PopClipRect();
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
  ImGui::End();

  const ImVec2 display_size = ImGui::GetIO().DisplaySize;
  if (log_monitor_open)
  {
    const float control_height = ImGui::GetFrameHeight() + 2.0f * ImGui::GetStyle().WindowPadding.y;
    ImGui::SetNextWindowPos(ImVec2(std::max(8.0f, display_size.x - 476.0f),
                                   std::max(8.0f, display_size.y - control_height - 304.0f)),
                            ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(460.0f, 280.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin(tr("Monitor messaggi###message_monitor", "Message monitor###message_monitor"), &log_monitor_open,
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoBringToFrontOnFocus))
    {
      if (pending_calibration_choice == CalibrationChoice::none)
        ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
      if (ImGui::Button(tr("Pulisci", "Clear")))
      {
        std::lock_guard lock(log_messages_mutex);
        log_messages.clear();
      }
      if (!log_messages_enabled)
        ImGui::TextDisabled("%s", tr("Messaggi disattivati.", "Messages disabled."));
      else
      {
        ImGui::BeginChild("Elenco messaggi", ImVec2(0, 0), true);
        const bool was_at_bottom = ImGui::GetScrollY() >= ImGui::GetScrollMaxY();
        {
          std::lock_guard lock(log_messages_mutex);
          for (const auto &line : log_messages)
          {
            bool first_segment = true;
            for (const auto &segment : line.segments)
            {
              if (!first_segment)
                ImGui::SameLine(0.0f, 0.0f);
              ImGui::TextColored(segment.color, "%s", segment.text.c_str());
              first_segment = false;
            }
            if (first_segment)
              ImGui::TextUnformatted("");
          }
        }
        if (was_at_bottom)
          ImGui::SetScrollHereY(1.0f);
        ImGui::EndChild();
      }
    }
    ImGui::End();
  }

  const ImVec2 controls_size(190.0f, ImGui::GetFrameHeight() + 2.0f * ImGui::GetStyle().WindowPadding.y);
  ImGui::SetNextWindowPos(ImVec2(std::max(8.0f, display_size.x - controls_size.x - 16.0f),
                                 std::max(8.0f, display_size.y - controls_size.y - 16.0f)),
                          ImGuiCond_Always);
  ImGui::SetNextWindowSize(controls_size, ImGuiCond_Always);
  ImGui::SetNextWindowBgAlpha(0.94f);
  ImGui::Begin("Monitor controls", nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoFocusOnAppearing |
                   ImGuiWindowFlags_NoBringToFrontOnFocus | ImGuiWindowFlags_NoNav);
  if (pending_calibration_choice == CalibrationChoice::none)
    ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
  ImGui::PushStyleColor(ImGuiCol_Button, log_monitor_open ? ImVec4(0.18f, 0.43f, 0.31f, 1.0f)
                                                          : ImVec4(0.20f, 0.22f, 0.21f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, log_monitor_open ? ImVec4(0.24f, 0.55f, 0.39f, 1.0f)
                                                                 : ImVec4(0.30f, 0.33f, 0.31f, 1.0f));
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, log_monitor_open ? ImVec4(0.14f, 0.35f, 0.25f, 1.0f)
                                                                : ImVec4(0.16f, 0.19f, 0.17f, 1.0f));
  const bool toggle_monitor = ImGui::Button("Monitor", ImVec2(-1.0f, 0.0f));
  ImGui::PopStyleColor(3);
  if (toggle_monitor)
    log_monitor_open = !log_monitor_open;
  const ImVec2 button_min = ImGui::GetItemRectMin();
  const ImVec2 button_max = ImGui::GetItemRectMax();
  ImGui::SetNextWindowPos(ImVec2(button_max.x, button_min.y - ImGui::GetStyle().ItemSpacing.y),
                          ImGuiCond_Always, ImVec2(1.0f, 1.0f));
  if (ImGui::BeginPopupContextItem("Monitor options", ImGuiPopupFlags_MouseButtonRight))
  {
    ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow());
    ImGui::MenuItem(tr("Messaggi attivi", "Messages enabled"), nullptr, &log_messages_enabled);
    ImGui::EndPopup();
  }
  ImGui::End();

  ImGui::Render();
  int display_width = 0;
  int display_height = 0;
  glfwGetFramebufferSize(main_window, &display_width, &display_height);
  glViewport(0, 0, display_width, display_height);
  glClearColor(0.10f, 0.10f, 0.12f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT);
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  glfwSwapBuffers(main_window);
}

void updateMainUiCanvas(const std::string &name, const cv::Mat &canvas)
{
  if (canvas.empty())
    return;
  displayed_canvases.insert_or_assign(name, canvas.clone());
  dirty_canvases.insert(name);
  static auto last_render = std::chrono::steady_clock::time_point{};
  static bool rendered_once = false;
  const auto now = std::chrono::steady_clock::now();
  if (!rendered_once || now - last_render >= std::chrono::milliseconds(16))
  {
    rendered_once = true;
    last_render = now;
    renderMainUiFrame();
  }
}

void updateMainUiPointCloud(std::vector<Eigen::Vector3f> walls,
                            std::vector<Eigen::Vector3f> floor)
{
  cloud_error.clear();
  cloud_renderer.clear();
  displayed_walls = std::move(walls);
  displayed_floor = std::move(floor);
  syncPolyscopeViewer();
  glfwMakeContextCurrent(main_window);
  try
  {
    cloud_renderer.upload(displayed_walls, displayed_floor);
  }
  catch (const std::runtime_error &error)
  {
    cloud_error = std::string(tr("Errore vista 3D: ", "3D view error: ")) + error.what();
    std::cerr << cloud_error << std::endl;
  }
  requested_tab = 2;
  renderMainUiFrame();
}

void selectMainUiMap(const std::string &name)
{
  requested_tab = 0;
  requested_canvas = name;
}

void showMainUiPlots(const std::vector<Eigen::Vector2f> &odometry,
                     const std::vector<Eigen::Vector2f> &localized,
                     const std::vector<float> &cost,
                     const std::vector<Eigen::Vector2f> &calibrated)
{
  displayed_odometry = odometry;
  displayed_localized = localized;
  displayed_calibrated = calibrated;
  displayed_cost = cost;
  slanted_cost_needs_fit = slanted_context && !cost.empty();
  requested_tab = 0;
  replayCheckpoint();
}

void waitForReplayStart()
{
  ui_phase = UiPhase::awaiting_replay;
  while (ui_phase == UiPhase::awaiting_replay)
  {
    renderMainUiFrame();
    if (glfwWindowShouldClose(main_window))
      throw UiClosed{};
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
  }
}

void waitForSlantedStart()
{
  ui_phase = UiPhase::awaiting_slanted_start;
  while (ui_phase == UiPhase::awaiting_slanted_start)
  {
    renderMainUiFrame();
    if (glfwWindowShouldClose(main_window))
      throw UiClosed{};
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
  }
}

void waitForRestartFromLog()
{
  restarting_from_log = true;
  waitForReplayStart();
  active_parameters = pending_parameters;
  restarting_from_log = false;
}

void beginReplay()
{
  ui_phase = UiPhase::replaying;
  replayCheckpoint();
}

void updateLogProgress(LogProgressStage stage, size_t completed, size_t total, size_t lidar_idx)
{
  log_progress = LogProgress{stage, completed, total, lidar_idx};
}

void clearLogProgress()
{
  log_progress.reset();
}

void replayCheckpoint()
{
  static auto last_render = std::chrono::steady_clock::time_point{};
  const auto now = std::chrono::steady_clock::now();
  if (now - last_render >= std::chrono::milliseconds(16))
  {
    renderMainUiFrame();
    last_render = std::chrono::steady_clock::now();
  }
  if (glfwWindowShouldClose(main_window))
    throw UiClosed{};
  while (ui_phase == UiPhase::paused)
  {
    renderMainUiFrame();
    if (glfwWindowShouldClose(main_window))
      throw UiClosed{};
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
  }
}

void endReplay()
{
  replayCheckpoint();
  ui_phase = UiPhase::processing;
  renderMainUiFrame();
  if (glfwWindowShouldClose(main_window))
    throw UiClosed{};
}

CalibrationChoice waitForCalibrationChoice(const Zuppo &zuppo, bool horizontal)
{
  constexpr const char *output_path = "../calibrated_log_params.txt";
  horizontal_calibration = horizontal;
  calibration_message.clear();
  calibration_save_error = false;
  calibration_choice = CalibrationChoice::none;
  pending_calibration_choice = CalibrationChoice::none;
  ui_phase = UiPhase::awaiting_calibration_choice;
  const auto applyPending = [&]()
  {
    calibration_message = validateParameters(pending_parameters);
    calibration_save_error = !calibration_message.empty();
    if (calibration_save_error)
      return false;
    active_parameters = pending_parameters;
    return true;
  };
  while (true)
  {
    renderMainUiFrame();
    if (glfwWindowShouldClose(main_window))
      throw UiClosed{};
    if (calibration_choice == CalibrationChoice::save ||
        calibration_choice == CalibrationChoice::save_and_leave)
    {
      const bool leave_after_save = calibration_choice == CalibrationChoice::save_and_leave;
      if (leave_after_save && pending_calibration_choice == CalibrationChoice::next &&
          !applyPending())
      {
        calibration_choice = CalibrationChoice::none;
        continue;
      }
      const bool saved = saveCalibrationToLogFormat(output_path, zuppo);
      calibration_save_error = !saved;
      calibration_message = saved ? std::string(tr("Parametri salvati: ", "Parameters saved: ")) + output_path
                                  : std::string(tr("Errore nel salvataggio: ", "Error saving: ")) + output_path;
      calibration_choice = CalibrationChoice::none;
      if (saved && leave_after_save)
      {
        ui_phase = UiPhase::processing;
        return pending_calibration_choice;
      }
    }
    else if (calibration_choice == CalibrationChoice::next || calibration_choice == CalibrationChoice::quit)
    {
      pending_calibration_choice = calibration_choice;
      calibration_choice = CalibrationChoice::none;
      calibration_message.clear();
      calibration_save_error = false;
    }
    else if (calibration_choice == CalibrationChoice::leave_without_saving)
    {
      if (pending_calibration_choice == CalibrationChoice::next && !applyPending())
      {
        calibration_choice = CalibrationChoice::none;
        continue;
      }
      ui_phase = UiPhase::processing;
      return pending_calibration_choice;
    }
    else if (calibration_choice == CalibrationChoice::cancel)
    {
      pending_calibration_choice = CalibrationChoice::none;
      calibration_choice = CalibrationChoice::none;
      calibration_message.clear();
      calibration_save_error = false;
    }
    else if (calibration_choice == CalibrationChoice::reset_robot)
    {
      ui_phase = UiPhase::processing;
      return calibration_choice;
    }
    else if (calibration_choice == CalibrationChoice::repeat ||
             calibration_choice == CalibrationChoice::test)
    {
      if (!applyPending())
      {
        calibration_choice = CalibrationChoice::none;
        continue;
      }
      ui_phase = UiPhase::processing;
      return calibration_choice;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(8));
  }
}

void shutdownMainUi()
{
#if defined(__linux__)
  if (polyscope_socket >= 0)
  {
    close(polyscope_socket);
    polyscope_socket = -1;
  }
#endif
  if (!main_ui_ready)
    return;
  glfwMakeContextCurrent(main_window);
  cloud_renderer.shutdown();
  for (const auto &[name, texture] : canvas_textures)
  {
    (void)name;
    glDeleteTextures(1, &texture);
  }
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImPlot::DestroyContext(main_implot_context);
  ImGui::DestroyContext();
  glfwDestroyWindow(main_window);
  main_window = nullptr;
  main_implot_context = nullptr;
  main_ui_ready = false;
  glfwTerminate();
}

int runCalibration(int argc, char **argv)
{
  CalibrationConfig config;
  if (argc == 1)
  {
    if (!initializeMainWindow())
      return 1;
    const auto result = showConfigurationWindow(config);
    if (result == ConfigurationResult::failed)
    {
      shutdownMainUi();
      return 1;
    }
    if (result == ConfigurationResult::cancelled)
    {
      shutdownMainUi();
      return 0;
    }
  }
  else if (argc == 5)
  {
    config.map_path = argv[1];
    try
    {
      config.resolution = std::stof(argv[2]);
    }
    catch (const std::exception &error)
    {
      std::cerr << "Invalid map resolution: " << error.what() << '\n';
      return 1;
    }
    config.data_path = argv[3];
    config.plotting = std::string(argv[4]) == "true";
  }
  else
  {
    std::cerr << "Usage: ./zuppo_calibrator [<path_to_image> <resolution> <path_to_data> <plot:true|false>]\n";
    return 1;
  }

  const std::string &path_to_image = config.map_path;
  const float resolution = config.resolution;
  const std::string &path_to_data = config.data_path;
  plotting_enabled = config.plotting;
  if (!main_ui_ready && !initializeMainWindow())
  {
    return 1;
  }

  Eigen::Vector2f map_origin = parseOriginFromYaml(path_to_image);
  GridMap gmap;
  gmap.loadFromImage(path_to_image, resolution, map_origin);

  DistanceMap dmap;
  dmap.loadFromGridMap(gmap);

  DMapLocalizer initial_loc(dmap, MAX_RANGE, USE_BILINEAR, LOCALIZE_POINT_DAMPING, KERNEL_THRESHOLD, LOCALIZE_MAX_ERROR);

  Canvas colored_bg = cv::imread(path_to_image, cv::IMREAD_UNCHANGED);
  if (colored_bg.rows == 0 || colored_bg.channels() != 4)
  {
    throw std::runtime_error(
        "unable to load image or image does not have 4 channels");
  }
  showCanvas(colored_bg, "Mappa", -1);

  Canvas dmap_canvas = grid2cv(initial_loc._distances, true);
  for (const auto &p : dmap._obstacles)
    cv::circle(dmap_canvas, cv::Point(p.second, p.first), 2, cv::Scalar(255));
  showCanvas(dmap_canvas, "Mappa distanze", -1);
  waitForReplayStart();
  auto initial_parameters = pending_parameters;

  PacketAssembler assembler(path_to_data, replayCheckpoint, updateLogProgress);
  clearLogProgress();
  const auto all_frames = assembler.getAllFrames();
  const auto all_T = assembler.getAllT();
  if (all_frames.size() <= std::max(HLIDAR_IDX_FOR_ODOMETRY_CALIBRATION, SLIDAR_IDX_FOR_CALIBRATION) ||
      all_frames[HLIDAR_IDX_FOR_ODOMETRY_CALIBRATION].size() < 2 ||
      all_frames[SLIDAR_IDX_FOR_CALIBRATION].size() < 2)
    throw std::runtime_error("Il log deve contenere almeno due frame per entrambi i LiDAR.");
  available_horizontal_frames = all_frames[HLIDAR_IDX_FOR_ODOMETRY_CALIBRATION].size();
  available_slanted_frames = all_frames[SLIDAR_IDX_FOR_CALIBRATION].size();
  calibration_message = validateParameters(initial_parameters);
  if (!calibration_message.empty())
  {
    waitForReplayStart();
    initial_parameters = pending_parameters;
  }
  active_parameters = initial_parameters;

  Zuppo zuppo(all_T.size(), assembler.getUnicycleConfig(), all_T);
  if (config.saved_parameters)
    applySavedCalibration(*config.saved_parameters, zuppo);
  bool start_slanted_directly = config.start_slanted;

  while (true)
  {
    slanted_context = false;
    uint8_t lidar_idx = HLIDAR_IDX_FOR_ODOMETRY_CALIBRATION;

    // zuppo._lidar_vec[lidar_idx]._r_X_l.translation() = Eigen::Vector3f(-0.15f, 0.f, 0.f);
    //  zuppo._lidar_vec[lidar_idx]._r_X_l.linear() = Eigen::AngleAxisf(M_PI / 2.f, Eigen::Vector3f::UnitZ()).toRotationMatrix();

    // zuppo._kl = -0.0001f;
    // zuppo._kr = 0.0001f;
    // zuppo._wb = 0.3f;

    auto all_framesH = all_frames[lidar_idx];
    Eigen::Isometry2f start = Eigen::Isometry2f::Identity();
    start.linear() = zuppo._lidar_vec[lidar_idx]._r_X_l.linear().topLeftCorner<2, 2>();
    bool restart = !start_slanted_directly;
    if (start_slanted_directly)
    {
      HLidarCalibrator lidarc(zuppo, lidar_idx, CALIBRATION_MAX_ERROR, CALIBRATION_KERNEL_THRESHOLD, CALIBRATION_DAMPING);
      all_framesH = assembleDeskewedHFrames(assembler.getLogData(), lidar_idx, lidarc, zuppo);
      start_slanted_directly = false;
    }

    while (restart) // Horizontal calibration
    {
      HLidarCalibrator lidarc(zuppo, lidar_idx, CALIBRATION_MAX_ERROR, CALIBRATION_KERNEL_THRESHOLD, CALIBRATION_DAMPING);
      DMapLocalizer loc(dmap, MAX_RANGE, USE_BILINEAR, LOCALIZE_POINT_DAMPING, KERNEL_THRESHOLD, LOCALIZE_MAX_ERROR);
      Voxel voxel(VOXEL_RESOLUTION);
      refreshDistanceMap(loc, dmap);
      test_available = false;
      test_odometry.clear();
      test_localized.clear();
      test_localized_before.clear();

      std::vector<Eigen::Vector2f> odom_history;
      std::vector<Eigen::Vector2f> loc_history;

      odom_history.reserve(all_framesH.size());
      loc_history.reserve(all_framesH.size());

      replayCheckpoint();
      replayTrajectory(all_framesH, lidarc, odom_history, zuppo, start);
      renderPlot(odom_history);
      odom_history.clear();

      const auto deskewed_frames = assembleDeskewedHFrames(assembler.getLogData(), lidar_idx, lidarc, zuppo);

      auto calibration_vector = collectHCalibrationSteps(deskewed_frames, gmap, loc, lidarc, voxel, colored_bg, plotting_enabled, odom_history, loc_history, zuppo, start, &horizontal_replay);
      cout << GREEN << "\nCalibration steps collected: " << RESET << calibration_vector.size() << std::endl;

      renderPlot(odom_history, loc_history);

      std::cout << YELLOW << "\nCalibration started!" << std::endl;
      const std::vector<float> history = lidarc.calibrate(calibration_vector, CALIBRATE_MAX_ITERATIONS, replayCheckpoint);

      std::cerr << GREEN << "\nCurrent calibrated values: " << RESET << "\n-WB: " << lidarc._wb << "\n-KL: " << lidarc._kl << "\n-KR: " << lidarc._kr << "\n-Lidar pose:\n"
                << lidarc._r_X_l.matrix() << std::endl;

      // Replay trajectory after calibration
      std::vector<Eigen::Vector2f> calibrated_odom_history;
      calibrated_odom_history.reserve(deskewed_frames.size());
      replayTrajectory(deskewed_frames, lidarc, calibrated_odom_history, zuppo, start);

      renderPlot(odom_history, loc_history, history, calibrated_odom_history);
      endReplay();

      auto choice = waitForCalibrationChoice(zuppo, true);
      while (choice == CalibrationChoice::test)
      {
        test_available = true;
        test_odometry.clear();
        test_localized.clear();
        test_localized_before.clear();
        requested_tab = 1;
        test_replay_active = true;
        beginReplay();

        const auto test_frames = assembleDeskewedHFrames(assembler.getLogData(), lidar_idx, lidarc, zuppo);
        HLidarCalibrator test_lidarc(zuppo, lidar_idx, CALIBRATION_MAX_ERROR, CALIBRATION_KERNEL_THRESHOLD, CALIBRATION_DAMPING);
        DMapLocalizer test_loc(dmap, MAX_RANGE, USE_BILINEAR, LOCALIZE_POINT_DAMPING, KERNEL_THRESHOLD, LOCALIZE_MAX_ERROR);
        refreshDistanceMap(test_loc, dmap);
        Voxel test_voxel(VOXEL_RESOLUTION);
        std::vector<Eigen::Vector2f> odometry;
        std::vector<Eigen::Vector2f> localized;
        odometry.reserve(test_frames.size());
        localized.reserve(test_frames.size());
        collectHCalibrationSteps(test_frames, gmap, test_loc, test_lidarc, test_voxel, colored_bg, false,
                                 odometry, localized, zuppo, start, &horizontal_replay);
        endReplay();
        test_odometry = std::move(odometry);
        test_localized = std::move(localized);
        test_localized_before = loc_history;
        test_plot_needs_fit = true;
        test_replay_active = false;
        choice = waitForCalibrationChoice(zuppo, true);
      }
      if (choice == CalibrationChoice::next)
      {
        std::cout << GREEN << "\nMoving to slanted LiDAR calibration." << RESET << std::endl;
        horizontal_replay = HorizontalReplay{};
        all_framesH = deskewed_frames;
        restart = false;
      }
      else if (choice == CalibrationChoice::quit)
      {
        std::cout << GREEN << "\nHave fun with your halfly-calibrated Zuppo!" << RESET << std::endl;
        shutdownMainUi();
        return 0;
      }
      if (choice == CalibrationChoice::repeat)
        beginReplay();
      else if (choice == CalibrationChoice::reset_robot)
      {
        zuppo = Zuppo(all_T.size(), assembler.getUnicycleConfig(), all_T);
        start.linear() = zuppo._lidar_vec[lidar_idx]._r_X_l.linear().topLeftCorner<2, 2>();
        clearCalibrationViews();
        waitForRestartFromLog();
      }
    }

    // zuppo._lidar_vec[SLIDAR_IDX_FOR_CALIBRATION]._r_X_l.linear() = Eigen::AngleAxisf(M_PI / 180.f * 60.f, Eigen::Vector3f::UnitY()).matrix() *
    //                                                                Eigen::AngleAxisf(-M_PI / 2.f, Eigen::Vector3f::UnitZ()).matrix();
    // zuppo._lidar_vec[SLIDAR_IDX_FOR_CALIBRATION]._r_X_l.translation().z() = 0.15f;

    lidar_idx = SLIDAR_IDX_FOR_CALIBRATION;
    slanted_context = true;
    displayed_canvases.erase(slanted_map_before);
    displayed_canvases.erase(slanted_map_after);
    requested_canvas.clear();
    displayed_odometry.clear();
    displayed_localized.clear();
    displayed_calibrated.clear();
    displayed_cost.clear();
    test_available = false;
    expanded_panel = ExpandedPanel::none;

    std::cerr << YELLOW << "\nVertical lidar matrix:\n"
              << RESET
              << zuppo._lidar_vec[SLIDAR_IDX_FOR_CALIBRATION]._r_X_l.matrix() << std::endl;

    beginReplay();
    restart = true;
    bool first_slanted_run = true;

    while (restart)
    {
      if (!first_slanted_run)
      {
        beginSlantedMapRun(displayed_canvases, dirty_canvases);
        selectMainUiMap(slanted_map_before);
      }
      DMapLocalizer loc(dmap, MAX_RANGE, USE_BILINEAR, LOCALIZE_POINT_DAMPING, KERNEL_THRESHOLD, LOCALIZE_MAX_ERROR);
      refreshDistanceMap(loc, dmap);
      Voxel voxel(VOXEL_RESOLUTION);
      Voxel3D voxel3d(VOXEL_RESOLUTION);
      std::map<uint64_t, Eigen::Isometry2f> odom_buffer;
      std::vector<Eigen::Vector2f> loc_history;
      displayed_cost.clear();
      collectLocalizationPoses(all_framesH, loc, voxel, loc_history, zuppo, odom_buffer, start);
      SLidarCalibrator slidarc(zuppo, SLIDAR_IDX_FOR_CALIBRATION, gmap, loc, SCALIBRATION_MAX_ERROR, SCALIBRATION_KERNEL_THRESHOLD, SCALIBRATION_DAMPING);

      const auto deskewed_sframes = assembleDeskewedSFrames(assembler.getLogData(), SLIDAR_IDX_FOR_CALIBRATION, slidarc, zuppo);

      auto calibration_vector = collectSCalibrationSteps(deskewed_sframes, voxel3d, zuppo, odom_buffer);

      if (first_slanted_run)
        plotFloorAndWall2D(colored_bg.clone(), calibration_vector, slidarc._r_X_l, gmap, slanted_map_before);
      if (plotting_enabled || first_slanted_run)
      {
        plotFloorAndWall3D(calibration_vector, slidarc._r_X_l, gmap);
        selectMainUiMap(slanted_map_before);
      }

      if (first_slanted_run)
      {
        waitForSlantedStart();
        first_slanted_run = false;
      }

      std::cout << YELLOW << "\nCalibration started!" << std::endl;

      auto history = slidarc.calibrate(calibration_vector, SCALIBRATE_MAX_ITERATIONS, replayCheckpoint);
      std::cerr << YELLOW << "\nVertical lidar matrix:\n"
                << RESET
                << zuppo._lidar_vec[SLIDAR_IDX_FOR_CALIBRATION]._r_X_l.matrix() << std::endl;
      renderPlot({}, {}, history);

      plotFloorAndWall2D(colored_bg.clone(), calibration_vector, slidarc._r_X_l, gmap, slanted_map_after);
#if defined(__linux__)
      pollPolyscopeViewer();
      if (plotting_enabled || polyscope_process > 0)
#else
      if (plotting_enabled)
#endif
        plotFloorAndWall3D(calibration_vector, slidarc._r_X_l, gmap);

      selectMainUiMap(slanted_map_after);
      endReplay();
      const auto choice = waitForCalibrationChoice(zuppo, false);
      if (choice == CalibrationChoice::quit)
        restart = false;
      else if (choice == CalibrationChoice::reset_robot)
      {
        zuppo = Zuppo(all_T.size(), assembler.getUnicycleConfig(), all_T);
        clearCalibrationViews();
        waitForRestartFromLog();
        break;
      }
      else
        beginReplay();
    }
    if (restart)
      continue;
    break;
  }
  std::cout << GREEN << "\nHave fun with your calibrated Zuppo!" << RESET << std::endl;
  shutdownMainUi();
  return 0;
}

int main(int argc, char **argv)
{
  if (argc == 3 && std::string(argv[1]) == "--polyscope-viewer")
  {
    try
    {
      return runPolyscopeViewer(std::string(argv[2]) == "it");
    }
    catch (const std::exception &error)
    {
      std::cerr << "Polyscope: " << error.what() << '\n';
      return 1;
    }
  }
  UiLogRedirect log_redirect;
  try
  {
    return runCalibration(argc, argv);
  }
  catch (const UiClosed &)
  {
    shutdownMainUi();
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "Errore durante la calibrazione: " << error.what() << '\n';
    shutdownMainUi();
    return 1;
  }
}