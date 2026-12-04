#include <iostream>
#include <algorithm>
#include <array>
#include <cctype>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <chrono>
#include <map>
#include <set>
#include <thread>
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
#include <GLFW/glfw3.h>
#include <backends/imgui_impl_glfw.h>
#include <backends/imgui_impl_opengl3.h>
#include <imgui.h>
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
  std::string calibration_message;
  bool calibration_save_error = false;
  struct UiClosed {};
  std::map<std::string, cv::Mat> displayed_canvases;
  std::map<std::string, GLuint> canvas_textures;
  std::set<std::string> dirty_canvases;
  std::string requested_canvas;
  std::vector<Eigen::Vector2f> displayed_odometry;
  std::vector<Eigen::Vector2f> displayed_localized;
  std::vector<Eigen::Vector2f> displayed_calibrated;
  std::vector<float> displayed_cost;
  std::vector<Eigen::Vector2f> test_odometry;
  std::vector<Eigen::Vector2f> test_localized;
  std::vector<Eigen::Vector2f> test_localized_before;
  bool test_available = false;
  bool test_replay_active = false;
  bool test_plot_needs_fit = false;
  bool restarting_from_log = false;
  enum class ExpandedPanel { none, map, trajectory, cost };
  ExpandedPanel expanded_panel = ExpandedPanel::none;
  CalibrationParameters pending_parameters;
  size_t available_horizontal_frames = 0;
  size_t available_slanted_frames = 0;
  CloudRenderer cloud_renderer;
  std::string cloud_error;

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

  std::string validateParameters(const CalibrationParameters &p)
  {
    const auto positive = [](float x) { return std::isfinite(x) && x > 0.0f; };
    const auto nonnegative = [](float x) { return std::isfinite(x) && x >= 0.0f; };
    if (p.frame_start_idx < 0 ||
        (available_horizontal_frames && static_cast<size_t>(p.frame_start_idx) >= available_horizontal_frames - 1) ||
        (available_slanted_frames && static_cast<size_t>(p.frame_start_idx) >= available_slanted_frames - 1))
      return "Il frame iniziale deve lasciare almeno un frame successivo per entrambi i LiDAR.";
    if (p.max_dt <= 0 || p.min_inliers < 0 || p.localize_max_iterations <= 0 ||
        p.calibrate_max_iterations <= 0 || p.scalibrate_max_iterations <= 0)
      return "Intervallo massimo e iterazioni devono essere positivi; gli inlier non possono essere negativi.";
    if (!positive(p.voxel_resolution) || p.voxel_resolution < 0.001f || !positive(p.max_range) ||
        !positive(p.localize_point_damping) || !positive(p.kernel_threshold) ||
        !positive(p.localize_max_error) || !positive(p.calibration_max_error) ||
        !positive(p.calibration_kernel_threshold) || !positive(p.calibration_damping) ||
        !positive(p.scalibration_max_error) || !positive(p.scalibration_kernel_threshold) ||
        !positive(p.scalibration_damping) || !positive(p.scalibration_solver_damping) ||
        !positive(p.chunk_translation) || !positive(p.chunk_rotation) || !nonnegative(p.variance_threshold) ||
        !nonnegative(p.min_velocity))
      return "Soglie, risoluzione e damping devono essere finiti e positivi (voxel almeno 0.001 m).";
    if (!std::isfinite(p.z_floor_min) || !std::isfinite(p.z_floor_max) ||
        !std::isfinite(p.z_wall_min) || !std::isfinite(p.z_wall_max) ||
        p.z_floor_min >= p.z_floor_max || p.z_wall_min >= p.z_wall_max ||
        p.z_floor_max > p.z_wall_min)
      return "Le fasce pavimento e parete devono essere finite, ordinate e non sovrapposte.";
    return {};
  }

  void clearCalibrationViews()
  {
    displayed_odometry.clear();
    displayed_localized.clear();
    displayed_calibrated.clear();
    displayed_cost.clear();
    cloud_renderer.clear();
    cloud_error.clear();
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
    ImGui::TextWrapped("Le modifiche valgono dalla prossima calibrazione o prova, non per l'elaborazione in corso.");
    if (ImGui::Button("Ripristina iperparametri predefiniti"))
      pending_parameters = CalibrationParameters{};
    auto &p = pending_parameters;
    if (ImGui::CollapsingHeader("Raccolta e movimento", ImGuiTreeNodeFlags_DefaultOpen))
    {
      ImGui::InputInt("Frame iniziale", &p.frame_start_idx);
      ImGui::InputInt("Intervallo massimo (us)", &p.max_dt);
      ImGui::InputFloat("Soglia varianza (m^2/s^2)", &p.variance_threshold, 0, 0, "%.6f");
      ImGui::InputInt("Inlier minimi", &p.min_inliers);
      ImGui::InputFloat("Soglia traslazione chunk (m)", &p.chunk_translation, 0, 0, "%.5f");
      ImGui::InputFloat("Soglia rotazione chunk (rad)", &p.chunk_rotation, 0, 0, "%.5f");
      ImGui::InputFloat("Velocita' minima (m/s)", &p.min_velocity, 0, 0, "%.5f");
      ImGui::InputFloat("Risoluzione voxel (m)", &p.voxel_resolution, 0, 0, "%.4f");
    }
    if (ImGui::CollapsingHeader("Localizzazione"))
    {
      ImGui::InputFloat("Distanza massima (m)", &p.max_range);
      ImGui::Checkbox("Interpolazione bilineare", &p.use_bilinear);
      ImGui::InputFloat("Damping localizzazione", &p.localize_point_damping, 0, 0, "%.5f");
      ImGui::InputFloat("Kernel localizzazione", &p.kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat("Errore massimo localizzazione", &p.localize_max_error, 0, 0, "%.5f");
      ImGui::InputInt("Iterazioni localizzazione", &p.localize_max_iterations);
    }
    if (ImGui::CollapsingHeader("Calibrazione orizzontale"))
    {
      ImGui::InputFloat("Errore massimo orizzontale", &p.calibration_max_error, 0, 0, "%.5f");
      ImGui::InputFloat("Kernel orizzontale", &p.calibration_kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat("Damping orizzontale", &p.calibration_damping, 0, 0, "%.5f");
      ImGui::InputInt("Iterazioni orizzontali", &p.calibrate_max_iterations);
    }
    if (ImGui::CollapsingHeader("Calibrazione inclinata"))
    {
      ImGui::InputFloat("Errore massimo inclinato", &p.scalibration_max_error, 0, 0, "%.5f");
      ImGui::InputFloat("Kernel inclinato", &p.scalibration_kernel_threshold, 0, 0, "%.5f");
      ImGui::InputFloat("Damping inclinato", &p.scalibration_damping, 0, 0, "%.5f");
      ImGui::InputFloat("Damping sistema inclinato", &p.scalibration_solver_damping, 0, 0, "%.5f");
      ImGui::InputInt("Iterazioni inclinate", &p.scalibrate_max_iterations);
      ImGui::InputFloat("Altezza minima pavimento (m)", &p.z_floor_min);
      ImGui::InputFloat("Altezza massima pavimento (m)", &p.z_floor_max);
      ImGui::InputFloat("Altezza minima parete (m)", &p.z_wall_min);
      ImGui::InputFloat("Altezza massima parete (m)", &p.z_wall_max);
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

  struct FileBrowserState
  {
    enum class Target { map, log, parameters };
    Target target = Target::map;
    std::filesystem::path current_directory;
    std::array<char, 4096> directory_input{};
    std::string error;
  };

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
    if (ImGui::Button(expanded_panel == panel ? "Ripristina" : "Espandi"))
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

  void setDirectoryInput(FileBrowserState &browser)
  {
    const std::string path = browser.current_directory.string();
    browser.directory_input.fill('\0');
    std::copy_n(path.c_str(), std::min(path.size(), browser.directory_input.size() - 1),
                browser.directory_input.data());
  }

  bool isSupportedMapImage(const std::filesystem::path &path)
  {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    return extension == ".png" || extension == ".pgm" || extension == ".jpg" ||
           extension == ".jpeg" || extension == ".bmp" || extension == ".tif" ||
           extension == ".tiff";
  }

  std::optional<std::filesystem::path> renderFileBrowser(FileBrowserState &browser)
  {
    std::optional<std::filesystem::path> selected_file;
    if (!ImGui::BeginPopupModal("Seleziona file", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
      return selected_file;

    ImGui::TextUnformatted(browser.target == FileBrowserState::Target::map ? "Seleziona l'immagine della mappa"
                           : browser.target == FileBrowserState::Target::log ? "Seleziona il log del dataset"
                                                                            : "Seleziona i parametri salvati");
    ImGui::SetNextItemWidth(480);
    if (ImGui::InputText("Cartella", browser.directory_input.data(), browser.directory_input.size(),
                         ImGuiInputTextFlags_EnterReturnsTrue))
    {
      const std::filesystem::path requested_directory(browser.directory_input.data());
      std::error_code error;
      if (std::filesystem::is_directory(requested_directory, error) && !error)
      {
        browser.current_directory = requested_directory;
        browser.error.clear();
      }
      else
      {
        browser.error = "La cartella indicata non esiste o non e' accessibile.";
        setDirectoryInput(browser);
      }
    }

    if (ImGui::Button("Cartella superiore") && browser.current_directory.has_parent_path())
    {
      browser.current_directory = browser.current_directory.parent_path();
      setDirectoryInput(browser);
      browser.error.clear();
    }

    std::vector<std::filesystem::path> directories;
    std::vector<std::filesystem::path> files;
    std::error_code iteration_error;
    std::filesystem::directory_iterator iterator(
        browser.current_directory, std::filesystem::directory_options::skip_permission_denied,
        iteration_error);
    const std::filesystem::directory_iterator end;
    while (!iteration_error && iterator != end)
    {
      const auto entry = *iterator;
      std::error_code entry_error;
      if (entry.is_directory(entry_error) && !entry_error)
        directories.push_back(entry.path());
      else if (entry.is_regular_file(entry_error) && !entry_error &&
               (browser.target != FileBrowserState::Target::map || isSupportedMapImage(entry.path())))
        files.push_back(entry.path());
      iterator.increment(iteration_error);
    }
    if (iteration_error)
      browser.error = "Impossibile leggere completamente questa cartella.";

    const auto by_filename = [](const auto &left, const auto &right)
    {
      return left.filename().string() < right.filename().string();
    };
    std::sort(directories.begin(), directories.end(), by_filename);
    std::sort(files.begin(), files.end(), by_filename);

    ImGui::BeginChild("Elenco file", ImVec2(520, 260), true);
    for (const auto &directory : directories)
    {
      const std::string label = "[Cartella] " + directory.filename().string();
      ImGui::PushID(directory.string().c_str());
      if (ImGui::Selectable(label.c_str()))
      {
        browser.current_directory = directory;
        setDirectoryInput(browser);
        browser.error.clear();
      }
      ImGui::PopID();
    }
    for (const auto &file : files)
    {
      ImGui::PushID(file.string().c_str());
      if (ImGui::Selectable(file.filename().string().c_str()))
      {
        selected_file = file;
        ImGui::CloseCurrentPopup();
      }
      ImGui::PopID();
    }
    if (directories.empty() && files.empty())
      ImGui::TextDisabled(browser.target == FileBrowserState::Target::map ? "Nessuna immagine supportata in questa cartella."
                                              : "Nessun file in questa cartella.");
    ImGui::EndChild();

    if (!browser.error.empty())
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", browser.error.c_str());
    if (ImGui::Button("Annulla selezione"))
      ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
    return selected_file;
  }

  ConfigurationResult showConfigurationWindow(CalibrationConfig &config)
  {
    const auto root = findRepositoryRoot();
    config.map_path = (root / "assets/map/Hall/hall.png").string();
    config.data_path = (root / "dataset/calibration/Hall/hall_log.txt").string();

    if (!main_ui_ready)
      return ConfigurationResult::failed;

    std::array<char, 4096> map_path{};
    std::array<char, 4096> data_path{};
    std::array<char, 4096> parameters_path{};
    std::copy_n(config.map_path.c_str(), std::min(config.map_path.size(), map_path.size() - 1), map_path.data());
    std::copy_n(config.data_path.c_str(), std::min(config.data_path.size(), data_path.size() - 1), data_path.data());
    bool started = false;
    std::string validation_message;
    FileBrowserState browser;

    while (!glfwWindowShouldClose(main_window) && !started)
    {
      glfwPollEvents();
      ImGui_ImplOpenGL3_NewFrame();
      ImGui_ImplGlfw_NewFrame();
      ImGui::NewFrame();
      bool open_browser_requested = false;

      ImGui::SetNextWindowPos(ImVec2(0, 0));
      ImGui::SetNextWindowSize(ImGui::GetIO().DisplaySize);
      ImGui::Begin("Configurazione calibrazione", nullptr,
                   ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                       ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar);
      ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "Zuppo - configurazione della calibrazione");
      ImGui::Separator();
      ImGui::TextWrapped("Inserisci i percorsi della mappa e del log; i valori predefiniti puntano al dataset Hall.");
      ImGui::Spacing();
      ImGui::SetNextItemWidth(-1);
      ImGui::InputText("Immagine mappa", map_path.data(), map_path.size());
      if (ImGui::Button("Sfoglia mappa..."))
      {
        browser.target = FileBrowserState::Target::map;
        browser.current_directory = std::filesystem::path(map_path.data()).parent_path();
        if (browser.current_directory.empty())
          browser.current_directory = std::filesystem::current_path();
        setDirectoryInput(browser);
        browser.error.clear();
        open_browser_requested = true;
      }
      ImGui::SetNextItemWidth(-1);
      ImGui::InputText("Log del dataset", data_path.data(), data_path.size());
      if (ImGui::Button("Sfoglia log..."))
      {
        browser.target = FileBrowserState::Target::log;
        browser.current_directory = std::filesystem::path(data_path.data()).parent_path();
        if (browser.current_directory.empty())
          browser.current_directory = std::filesystem::current_path();
        setDirectoryInput(browser);
        browser.error.clear();
        open_browser_requested = true;
      }
      ImGui::SetNextItemWidth(-1);
      ImGui::InputText("Parametri salvati (facoltativo)", parameters_path.data(), parameters_path.size());
      if (ImGui::Button("Sfoglia parametri..."))
      {
        browser.target = FileBrowserState::Target::parameters;
        browser.current_directory = std::filesystem::path(parameters_path.data()).parent_path();
        if (browser.current_directory.empty())
          browser.current_directory = std::filesystem::current_path();
        setDirectoryInput(browser);
        browser.error.clear();
        open_browser_requested = true;
      }
      ImGui::TextDisabled("Vuoto: usa i parametri iniziali del log.");
      if (ImGui::RadioButton("Parti dal LiDAR orizzontale", !config.start_slanted))
        config.start_slanted = false;
      ImGui::SameLine();
      if (ImGui::RadioButton("Parti dal LiDAR inclinato", config.start_slanted))
        config.start_slanted = true;
      ImGui::InputFloat("Risoluzione mappa (m/pixel)", &config.resolution, 0.001f, 0.01f, "%.4f");
      ImGui::Checkbox("Mostra visualizzazioni durante la calibrazione", &config.plotting);
      ImGui::Spacing();
      ImGui::TextWrapped("Dopo ogni calibrazione puoi ripetere, salvare o passare alla fase successiva dalla finestra.");
      if (!validation_message.empty())
      {
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", validation_message.c_str());
      }

      ImGui::Spacing();
      if (coloredButton("Avvia calibrazione", ButtonColor::green, ImVec2(200, 40)))
      {
        const std::filesystem::path map_file(map_path.data());
        auto yaml_file = map_file;
        yaml_file.replace_extension(".yaml");
        const std::filesystem::path log_file(data_path.data());
        if (map_file.empty() || !std::filesystem::is_regular_file(map_file))
          validation_message = "Il file immagine della mappa non esiste.";
        else if (!std::filesystem::is_regular_file(yaml_file))
          validation_message = "Non trovo il file YAML della mappa accanto all'immagine.";
        else if (!std::filesystem::is_regular_file(log_file))
          validation_message = "Il file di log del dataset non esiste.";
        else if (!std::isfinite(config.resolution) || config.resolution <= 0.0f)
          validation_message = "La risoluzione deve essere un numero positivo.";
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
      ImGui::SameLine();
      if (ImGui::Button("Annulla", ImVec2(120, 40)))
        glfwSetWindowShouldClose(main_window, GLFW_TRUE);
      ImGui::End();

      if (open_browser_requested)
        ImGui::OpenPopup("Seleziona file");
      const auto selected_file = renderFileBrowser(browser);
      if (selected_file)
      {
        auto &target = browser.target == FileBrowserState::Target::map ? map_path
                       : browser.target == FileBrowserState::Target::log ? data_path : parameters_path;
        target.fill('\0');
        const auto selected_path = selected_file->string();
        std::copy_n(selected_path.c_str(), std::min(selected_path.size(), target.size() - 1),
                    target.data());
      }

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
  ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "Zuppo - visualizzazioni calibrazione");
  if (ui_phase == UiPhase::awaiting_replay)
  {
    if (coloredButton("Avvia replay", ButtonColor::green))
    {
      calibration_message = validateParameters(pending_parameters);
      if (calibration_message.empty())
        ui_phase = UiPhase::replaying;
    }
    ImGui::SameLine();
    ImGui::TextUnformatted(restarting_from_log
                              ? "Parametri del log ripristinati. Imposta gli iperparametri e avvia il replay."
                              : "Mappa caricata. Avvia il replay quando sei pronto.");
    if (!calibration_message.empty())
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", calibration_message.c_str());
  }
  else if (ui_phase == UiPhase::replaying || ui_phase == UiPhase::paused)
  {
    const bool paused = ui_phase == UiPhase::paused;
    if (coloredButton(paused ? "Riprendi" : "Pausa", paused ? ButtonColor::green : ButtonColor::amber))
      ui_phase = paused ? UiPhase::replaying : UiPhase::paused;
    ImGui::SameLine();
    ImGui::TextColored(paused ? ImVec4(1.0f, 0.75f, 0.37f, 1.0f)
                              : ImVec4(0.55f, 0.87f, 0.66f, 1.0f),
                       "%s", test_replay_active
                                 ? (paused ? "Replay di prova in pausa." : "Replay di prova in corso.")
                                 : (paused ? "Calibrazione in pausa." : "Calibrazione in corso."));
  }
  else if (ui_phase == UiPhase::awaiting_slanted_start)
  {
    if (coloredButton("Avvia calibrazione inclinata", ButtonColor::green))
      ui_phase = UiPhase::replaying;
    ImGui::SameLine();
    ImGui::TextWrapped("Anteprime pre-calibrazione pronte: consulta Pavimento e pareti e Nuvola 3D prima di avviare.");
    ImGui::TextDisabled("Gli iperparametri modificati ora si applicano alla prossima calibrazione, non a questa.");
  }
  else if (ui_phase == UiPhase::awaiting_calibration_choice)
  {
    ImGui::TextColored(ImVec4(0.55f, 0.87f, 0.66f, 1.0f), "%s",
                       horizontal_calibration ? "Calibrazione orizzontale completata."
                                              : "Calibrazione inclinata completata.");
    if (pending_calibration_choice == CalibrationChoice::none)
    {
      if (coloredButton("Ripeti calibrazione", ButtonColor::amber))
        calibration_choice = CalibrationChoice::repeat;
      sameLineIfFits("Ricomincia dal log");
      if (coloredButton("Ricomincia dal log", ButtonColor::amber))
        calibration_choice = CalibrationChoice::reset_robot;
      sameLineIfFits("Salva parametri");
      if (coloredButton("Salva parametri", ButtonColor::green))
        calibration_choice = CalibrationChoice::save;
      if (horizontal_calibration)
      {
        sameLineIfFits("Prova");
        ImGui::BeginDisabled(test_available);
        if (coloredButton("Prova", ButtonColor::purple))
          calibration_choice = CalibrationChoice::test;
        ImGui::EndDisabled();
        sameLineIfFits("Passa al LiDAR inclinato");
        if (coloredButton("Passa al LiDAR inclinato", ButtonColor::green))
          calibration_choice = CalibrationChoice::next;
      }
      sameLineIfFits("Termina");
      if (coloredButton("Termina", ButtonColor::red))
        calibration_choice = CalibrationChoice::quit;
    }
    else
    {
      ImGui::TextUnformatted("Vuoi salvare i parametri prima di proseguire?");
      if (coloredButton("Salva e prosegui", ButtonColor::green))
        calibration_choice = CalibrationChoice::save_and_leave;
      sameLineIfFits("Prosegui senza salvare");
      if (coloredButton("Prosegui senza salvare", ButtonColor::amber))
        calibration_choice = CalibrationChoice::leave_without_saving;
      sameLineIfFits("Annulla");
      if (ImGui::Button("Annulla"))
        calibration_choice = CalibrationChoice::cancel;
    }
    if (!calibration_message.empty())
    {
      ImGui::TextColored(calibration_save_error ? ImVec4(1.0f, 0.35f, 0.3f, 1.0f)
                                               : ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                         "%s", calibration_message.c_str());
    }
  }
  else
  {
    ImGui::TextUnformatted("Elaborazione in corso.");
  }
  ImGui::Separator();

  const int selected_tab = requested_tab;
  requested_tab = -1;
  if (ImGui::BeginTabBar("Visualizzazioni"))
  {
    if (ImGui::BeginTabItem("Mappa e traiettoria", nullptr, selected_tab == 0 ? ImGuiTabItemFlags_SetSelected : 0))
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

      if (show_map)
      {
        ImGui::BeginChild("Pannello mappa", ImVec2(show_plots ? map_width : panel_area.x, panel_area.y), true);
        ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "Mappe");
        sameLineIfFits(panel_mode == ExpandedPanel::map ? "Ripristina" : "Espandi");
        panelExpandButton("mappa", ExpandedPanel::map);
        if (displayed_canvases.empty())
        {
          ImGui::TextDisabled("Le mappe appariranno qui durante la calibrazione.");
        }
        else if (ImGui::BeginTabBar("Mappe disponibili"))
        {
          for (const auto &[name, canvas] : displayed_canvases)
          {
            const auto tab_flags = name == requested_canvas ? ImGuiTabItemFlags_SetSelected : 0;
            if (!ImGui::BeginTabItem(name.c_str(), nullptr, tab_flags))
              continue;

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
                ImGui::TextDisabled("Formato immagine non supportato.");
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

            const ImVec2 available = ImGui::GetContentRegionAvail();
            const float image_width = static_cast<float>(canvas.cols);
            const float image_height = static_cast<float>(canvas.rows);
            const float scale = std::min(available.x / image_width, available.y / image_height);
            ImGui::Image(static_cast<ImTextureID>(texture),
                         ImVec2(image_width * (show_plots ? std::min(scale, 1.0f) : scale),
                                image_height * (show_plots ? std::min(scale, 1.0f) : scale)),
                         ImVec2(0, 1), ImVec2(1, 0));
            ImGui::EndTabItem();
          }
          ImGui::EndTabBar();
          requested_canvas.clear();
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
        ImGui::TextColored(ImVec4(0.97f, 0.72f, 0.36f, 1.0f), "Traiettoria e costo");
        if (!displayed_calibrated.empty() && !displayed_localized.empty())
          ImGui::TextWrapped("La localizzazione mostrata qui precede la calibrazione. Usa Prova per ricalcolarla.");
        if (displayed_odometry.empty() && displayed_localized.empty() &&
            displayed_calibrated.empty() && displayed_cost.empty())
        {
          if (panel_mode == ExpandedPanel::trajectory || panel_mode == ExpandedPanel::cost)
            panelExpandButton("grafico vuoto", panel_mode);
          ImGui::TextDisabled("I grafici appariranno qui durante la calibrazione.");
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
            ImGui::TextDisabled("Il grafico selezionato non e' ancora disponibile.");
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
            if (ImPlot::BeginPlot("Traiettoria", ImVec2(-1, show_splitter ? trajectory_height : -1)))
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
            if (ImPlot::BeginPlot("Costo", ImVec2(-1, -1)))
            {
              ImPlot::SetupAxes("Iterazioni", "Costo");
              ImPlot::PlotLine("Costo", displayed_cost.data(), static_cast<int>(displayed_cost.size()));
              ImPlot::EndPlot();
            }
          }
        }
        ImGui::EndChild();
      }
      ImGui::EndTabItem();
    }

    if (test_available &&
        ImGui::BeginTabItem("Prova parametri", nullptr, selected_tab == 1 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      ImGui::TextWrapped("Confronto tra la localizzazione precedente e le traiettorie ricalcolate "
                         "con odometria, posa LiDAR e deskew calibrati.");
      if (test_replay_active)
        ImGui::TextDisabled("Replay in corso: il grafico apparira' al termine.");
      else
      {
        if (test_plot_needs_fit)
          ImPlot::SetNextAxesToFit();
        if (ImPlot::BeginPlot("Traiettorie della prova", ImVec2(-1, -1)))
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

    if (ImGui::BeginTabItem("Iperparametri", nullptr, selected_tab == 3 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      renderParameterSettings();
      ImGui::EndTabItem();
    }

    if (ImGui::BeginTabItem("Nuvola 3D", nullptr, selected_tab == 2 ? ImGuiTabItemFlags_SetSelected : 0))
    {
      if (ImGui::Button("Ripristina vista 3D"))
        cloud_view = CloudView{};
      ImGui::SameLine();
      ImGui::TextWrapped("Sinistro: ruota | Destro: sposta | Rotellina: zoom");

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
                           IM_COL32(190, 190, 190, 255), "La nuvola 3D apparira' qui.");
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
          cloud_error = std::string("Errore vista 3D: ") + error.what();
          std::cerr << cloud_error << std::endl;
          draw_list->AddText(ImVec2(area_min.x + 16, area_min.y + 16),
                             IM_COL32(255, 100, 90, 255), cloud_error.c_str());
        }
        draw_list->AddText(ImVec2(area_min.x + 12, area_min.y + 12),
                           IM_COL32(220, 220, 220, 255), "Pavimento: blu  Pareti: rosso");
      }
      draw_list->PopClipRect();
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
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

void updateMainUiPointCloud(const std::vector<Eigen::Vector3f> &walls,
                            const std::vector<Eigen::Vector3f> &floor)
{
  cloud_error.clear();
  cloud_renderer.clear();
  glfwMakeContextCurrent(main_window);
  try
  {
    cloud_renderer.upload(walls, floor);
  }
  catch (const std::runtime_error &error)
  {
    cloud_error = std::string("Errore vista 3D: ") + error.what();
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
  requested_tab = 3;
  waitForReplayStart();
  active_parameters = pending_parameters;
  restarting_from_log = false;
}

void beginReplay()
{
  ui_phase = UiPhase::replaying;
  replayCheckpoint();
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
      calibration_message = saved ? std::string("Parametri salvati: ") + output_path
                                  : std::string("Errore nel salvataggio: ") + output_path;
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
  const bool plotting = config.plotting;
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

  PacketAssembler assembler(path_to_data, replayCheckpoint);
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

      auto calibration_vector = collectHCalibrationSteps(deskewed_frames, gmap, loc, lidarc, voxel, colored_bg, plotting, odom_history, loc_history, zuppo, start);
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
                                 odometry, localized, zuppo, start);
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

    std::cerr << YELLOW << "\nVertical lidar matrix:\n"
              << RESET
              << zuppo._lidar_vec[SLIDAR_IDX_FOR_CALIBRATION]._r_X_l.matrix() << std::endl;

    beginReplay();
    restart = true;
    bool first_slanted_run = true;

    while (restart)
    {
      DMapLocalizer loc(dmap, MAX_RANGE, USE_BILINEAR, LOCALIZE_POINT_DAMPING, KERNEL_THRESHOLD, LOCALIZE_MAX_ERROR);
      refreshDistanceMap(loc, dmap);
      Voxel voxel(VOXEL_RESOLUTION);
      Voxel3D voxel3d(VOXEL_RESOLUTION);
      std::map<uint64_t, Eigen::Isometry2f> odom_buffer;
      std::vector<Eigen::Vector2f> loc_history;
      collectLocalizationPoses(all_framesH, loc, voxel, colored_bg, loc_history, zuppo, odom_buffer, start);
      SLidarCalibrator slidarc(zuppo, SLIDAR_IDX_FOR_CALIBRATION, gmap, loc, SCALIBRATION_MAX_ERROR, SCALIBRATION_KERNEL_THRESHOLD, SCALIBRATION_DAMPING);

      const auto deskewed_sframes = assembleDeskewedSFrames(assembler.getLogData(), SLIDAR_IDX_FOR_CALIBRATION, slidarc, zuppo);

      auto calibration_vector = collectSCalibrationSteps(deskewed_sframes, voxel3d, colored_bg, zuppo, odom_buffer);

      if (plotting || first_slanted_run)
      {
        plotFloorAndWall2D(colored_bg.clone(), calibration_vector, slidarc._r_X_l, gmap);
        plotFloorAndWall3D(calibration_vector, slidarc._r_X_l, gmap);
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

      if (plotting)
      {
        plotFloorAndWall2D(colored_bg.clone(), calibration_vector, slidarc._r_X_l, gmap);
        plotFloorAndWall3D(calibration_vector, slidarc._r_X_l, gmap);
      }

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