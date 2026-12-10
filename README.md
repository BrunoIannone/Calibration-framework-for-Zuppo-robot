# Calibration framework for Zuppo robot
Zuppo is a low-cost, DIY differential-drive robot built for 3D reconstruction using two 2D LiDARs. This repository contains the robot software, calibration tools, and datasets. The thesis presents an offline, targetless calibration framework that estimates the odometry parameters and both LiDAR poses using the robot's onboard measurements.

<table align="center">
  <tr>
    <td align="center">
      <img src="images/irl/zuppo_measurements_readme.png" alt="Nominal robot measurements: 30 cm wheel baseline and 15 cm LiDAR offsets" width="280"><br>
      <em>Nominal measurements</em>
    </td>
    <td align="center">
      <img src="images/irl/zuppo_frames_readme.png" alt="Robot and LiDAR coordinate frame orientations" width="280"><br>
      <em>Coordinate frames</em>
    </td>
  </tr>
</table>

## Nominal values in the robot reference frame

The robot frame $\mathrm{r}$ is located at the midpoint of the wheel baseline. The table summarizes the nominal odometry parameters and sensor poses relative to that frame; these are initial estimates, not the calibrated results.

| Quantity | Nominal value | Reference |
| --- | --- | --- |
| Left wheel distance per encoder tick, $k_\mathrm{l}$ | $-0.0001\ \mathrm{m/tick}$ | Odometry |
| Right wheel distance per encoder tick, $k_\mathrm{r}$ | $+0.0001\ \mathrm{m/tick}$ | Odometry |
| Wheel baseline, $b$ | $30\ \mathrm{cm}$ | Odometry |
| Horizontal LiDAR translation, ${}^{\mathrm{r}}\mathbf{t}_{\mathrm{h}}$ | $(-15,\ 0,\ 0)\ \mathrm{cm}$ | Robot frame |
| Horizontal LiDAR rotation, ${}^{\mathrm{r}}R_{\mathrm{h}}$ | $R_z(90^\circ)$ | Robot frame |
| Slanted LiDAR translation, ${}^{\mathrm{r}}\mathbf{t}_{\mathrm{s}}$ | $(0,\ 0,\ 15)\ \mathrm{cm}$ | Robot frame |
| Slanted LiDAR rotation, ${}^{\mathrm{r}}R_{\mathrm{s}}$ | $R_y(60^\circ)R_z(-90^\circ)$ | Robot frame |

The sensor rotations are written in the order used in the thesis. See the diagrams above for the measurement and axis conventions.

## Calibrated values in the robot reference frame

The horizontal LiDAR and odometry parameters were calibrated on DIAG and then refined on Hall. The slanted LiDAR was calibrated independently on both datasets; the thesis reports the resulting poses as practically the same.

| Quantity | DIAG | Hall |
| --- | ---: | ---: |
| Left wheel distance per encoder tick, $k_\mathrm{l}$ | $-9.829\times10^{-5}\ \mathrm{m/tick}$ | $-9.790\times10^{-5}\ \mathrm{m/tick}$ |
| Right wheel distance per encoder tick, $k_\mathrm{r}$ | $9.800\times10^{-5}\ \mathrm{m/tick}$ | $9.738\times10^{-5}\ \mathrm{m/tick}$ |
| Wheel baseline, $b$ | $36.8\ \mathrm{cm}$ | $37.2\ \mathrm{cm}$ |
| Horizontal LiDAR translation, ${}^{\mathrm{r}}\mathbf{t}_{\mathrm{h}}$ | $(-14.5,\ 0.8,\ 0)\ \mathrm{cm}$ | $(-13.8,\ 0.2,\ 0)\ \mathrm{cm}$ |
| Horizontal LiDAR rotation, ${}^{\mathrm{r}}R_{\mathrm{h}}$ | $R_z(92.4^\circ)$ | $R_z(92.0^\circ)$ |

| Slanted LiDAR calibrated pose | Reported estimate |
| --- | --- |
| Translation, ${}^{\mathrm{r}}\mathbf{t}_{\mathrm{s}}$ | $(3.6,\ 0.2,\ 15)\ \mathrm{cm}$ |
| Rotation, ${}^{\mathrm{r}}R_{\mathrm{s}}$ | $R_y(55.9^\circ)R_z(-89.3^\circ)$ |

The horizontal LiDAR builds a 2D map and localizes the robot. A second, slanted LiDAR accumulates scans as the robot moves to produce a 3D point cloud.

## What the system does

- Builds a static 2D map from the horizontal LiDAR.
- Localizes the robot against that map and uses the resulting trajectory to calibrate odometry and the horizontal LiDAR pose.
- Deskews scans to compensate for robot motion during acquisition.
- Calibrates the slanted LiDAR pose by optimizing floor and wall measurements.
- Produces 3D reconstructions from accumulated slanted-LiDAR scans.

## Selected results

The framework was evaluated on two real-world datasets, **DIAG** and **Hall**. Odometry calibration brought the estimated trajectory closer to the localized trajectory, and the estimated parameters transferred well between datasets. After slanted-LiDAR calibration, reconstructed walls appear more consistent and the floor points form a more uniform surface.

### Deskewing

Deskewing substantially reduces scan distortion, and horizontal LiDAR calibration provides a further improvement. The DIAG sequence below shows accumulated scans with nominal parameters before deskewing, after deskewing, and after deskewing plus horizontal LiDAR calibration.

<p align="center">
  <img src="images/deskew/no_deskew_diag.png" alt="DIAG scans accumulated without deskewing" width="32%">
  <img src="images/deskew/deskew_diag.png" alt="DIAG scans accumulated with deskewing and nominal calibration" width="32%">
  <img src="images/h_calib/Diag/diag_loc_calib.png" alt="DIAG scans accumulated with deskewing and calibrated horizontal LiDAR parameters" width="32%">
</p>
<p align="center"><em>DIAG scans: before deskewing (left), deskewed with nominal parameters (center), and deskewed with calibrated horizontal LiDAR parameters (right). Red: scans; green: localized trajectory.</em></p>

### Horizontal LiDAR and odometry calibration

The horizontal calibration optimizes the odometry parameters and the horizontal LiDAR pose so that the odometry trajectory follows the trajectory obtained by scan localization. The figures below show the DIAG progression: before calibration, after the first run, and after the second run. The repeated optimization brings the odometry estimate closer to the localized trajectory and reduces drift.

<p align="center">
  <img src="images/h_calib/Diag/diag_pre.svg" alt="DIAG trajectory before horizontal LiDAR calibration" width="32%">
  <img src="images/h_calib/Diag/diag_pre2.svg" alt="DIAG trajectory after the first horizontal LiDAR calibration run" width="32%">
  <img src="images/h_calib/Diag/diag_post2.svg" alt="DIAG trajectory after the second horizontal LiDAR calibration run" width="32%">
</p>
<p align="center"><em>Odometry (red) versus localized trajectory (green): before calibration (left), after the first run (center), and after the second run (right).</em></p>

In Hall, the parameters calibrated on DIAG already provide a close trajectory match; an additional calibration run further refines them. The estimated wheel baseline changes from 36.8 cm to 37.2 cm, while the horizontal LiDAR yaw changes from 92.4° to 92.0°.

<p align="center">
  <img src="images/h_calib/Terrazzo/pre_terrazzo.svg" alt="Hall trajectory using parameters calibrated on DIAG" width="48%">
  <img src="images/h_calib/Terrazzo/post_terrazzo.svg" alt="Hall trajectory after horizontal LiDAR calibration" width="48%">
</p>
<p align="center"><em>Hall odometry (red) versus localized trajectory (green): using DIAG-calibrated parameters (left) and after Hall calibration (right).</em></p>

### Slanted LiDAR calibration

The top-down projections show floor points in blue and wall points in red. Calibration improves the consistency of the walls and the coverage of the floor. The 2D and 3D views below compare the DIAG and Hall reconstructions before and after calibration.

<p align="center">
  <img src="images/3D/DIAG/2dmap_pre.png" alt="DIAG point-cloud projection before calibration" width="49%">
  <img src="images/3D/DIAG/2dmap_post.png" alt="DIAG point-cloud projection after calibration" width="49%">
</p>
<p align="center"><em>Top-down point-cloud projection before calibration (left) and after calibration (right).</em></p>

<p align="center">
  <img src="images/3D/DIAG/pre_1.png" alt="DIAG 3D reconstruction before calibration" width="49%">
  <img src="images/3D/DIAG/post_1.png" alt="DIAG 3D reconstruction after calibration" width="49%">
</p>
<p align="center"><em>3D reconstruction before calibration (left) and after calibration (right). Blue: floor points; red: wall points.</em></p>

<p align="center">
  <img src="images/3D/Terrace/2dmap_pre.png" alt="Hall point-cloud projection before slanted LiDAR calibration" width="49%">
  <img src="images/3D/Terrace/2dmap_post.png" alt="Hall point-cloud projection after slanted LiDAR calibration" width="49%">
</p>
<p align="center"><em>Hall top-down point-cloud projection before calibration (left) and after calibration (right).</em></p>

<p align="center">
  <img src="images/3D/Terrace/pre_1.png" alt="Hall 3D reconstruction before slanted LiDAR calibration" width="49%">
  <img src="images/3D/Terrace/post_1.png" alt="Hall 3D reconstruction after slanted LiDAR calibration" width="49%">
</p>
<p align="center"><em>Hall 3D reconstruction before calibration (left) and after calibration (right). Blue: floor points; red: wall points.</em></p>

### Floor-height measurements

Calibration reduced the spread of reconstructed floor-point heights in both datasets. A residual positive height bias remains, so these results show improved consistency rather than verified absolute accuracy.

| Dataset | Floor height standard deviation, before → after | Mean floor height, before → after |
| --- | ---: | ---: |
| DIAG | 2.0 → 1.8 cm | 1.3 → 1.1 cm |
| Hall | 2.2 → 2.0 cm | 1.0 → 1.6 cm |

## Zuppo — Map creation & LiDAR Calibration


The instructions below cover map generation and calibration. Run commands from the **repository root** unless a step says otherwise.

### Prerequisites

- ROS 2 Jazzy installed at `/opt/ros/jazzy`
- A built workspace with `install/setup.bash` available
- The `lidar_publisher` and `map_builder` packages present in your workspace

## 1. Generating the Map

This workflow uses three terminals running concurrently.

### Terminal 1 — Build the workspace

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select lidar_publisher map_builder
```

### Terminal 2 — Run the cost map node

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run map_builder map_builder --ros-args -p resolution:=0.02 -p max_range:=12.0
```

### Terminal 3 — Replay LiDAR data

```bash
ros2 run lidar_publisher lidar_publisher \
  --ros-args \
  -p map_path:=dataset/calibration/Hall/hall_log.txt \
  -p lidar_idx:=0 \
  -p halt_line:=33442
```

- `halt_line`: The last line before the robot starts moving.
- `max_range`: The LiDAR maximum range in meters.

### After the replay finishes

Back in **Terminal 1**, save the generated map:

```bash
ros2 run nav2_map_server map_saver_cli -f assets/map/my_map --fmt png
```

This produces `assets/map/my_map.png` (plus the accompanying YAML metadata file).

## 2. Calibration

### Step 1 — Configure parameters

If needed, edit the relevant parameters in `params.h` before building.

### Step 2 — Install dependencies

Make the setup script executable, then run it:

```bash
chmod +x setup.sh
./setup.sh
```

### Step 3 — Build the calibrator

```bash
cd src/zuppo_calibrator && mkdir build && cd build
cmake ../
make -j $(nproc)
```

### Step 4 — Run the calibrator

Run without arguments to open the graphical configuration window. The setup screen groups the map, dataset, and optional saved parameters separately from the calibration options. It starts with the Hall map and dataset selected; use the browse buttons or edit the paths directly, then adjust map resolution and visualizations before starting:

```bash
./zuppo_calibrator
```

Choose Italian or English using the flag buttons at the top of the setup screen. The monitor starts hidden; select **Monitor** in the bottom-right corner to open it above the button. Terminal output and detailed errors from external libraries retain their original language.

The browse buttons open the system file chooser (on Linux, `kdialog` or `zenity` must be installed); paths can also be entered directly. During log loading, replay and scan preparation, a progress bar identifies the current phase and its percentage; it resets for each phase rather than estimating the total time for the whole calibration.

Optionally select a previously saved calibration parameter file in the configuration window; leave it empty to use the robot parameters from the log. Choose whether to start with the horizontal LiDAR or go directly to the slanted LiDAR. Direct slanted startup still deskews the horizontal scans and localizes the robot to prepare the slanted calibration, but does not optimize the horizontal parameters. The selected file supplies odometry and both LiDAR poses, not the log, map, or hyperparameters. **Ripristina parametri del log** discards the current calibrations, restores the nominal log parameters and returns to horizontal calibration. Saving still writes `../calibrated_log_params.txt`, and can overwrite an existing file at that location.

To test the parameter save/load format, configure with `-DZUPPO_BUILD_TESTS=ON`, build the `saved_calibration_test` target and run `ctest --test-dir src/zuppo_calibrator/build -R '^saved_calibration_test$' --output-on-failure`.

Maps and trajectory/cost plots are shown side by side in the same tab; drag the vertical divider to resize the panels and the horizontal divider to resize the trajectory and cost plots. After loading the map, select **Avvia replay** to start processing the log. Processing continues automatically through the horizontal calibration, while **Pausa** and **Riprendi** let you pause and resume. If visualizations during calibration are disabled, the per-frame map animation is skipped and the final map still shows the accumulated LiDAR scans in red and localized robot trajectory in green. The visualization flag can also be changed in the main window before repeating a replay. Zoom maps with the mouse wheel, pan them with the right or middle mouse button, and select **Adatta mappa** to reset the view. The 3D point cloud has its own tab in the same window. After horizontal calibration, hover over **Prova** for an explanation; the button re-deskews the log with the calibrated parameters and replays both odometry and localization. When the replay finishes, **Prova parametri** compares them with the localization from before calibration; the original calibration plots remain unchanged. Pan the comparison by dragging, zoom with the mouse wheel, and double-click to fit the data. The replay can also be paused. **Prova** can be run once per horizontal calibration; repeating calibration enables it again. The **Monitor messaggi** window stays in front of the other GUI panels and shows terminal output with its ANSI colors. Click **Monitor** at the bottom right to show or hide it; the button is brighter when the monitor is open. Right-click the button to enable or suppress messages in the monitor and terminal. After each calibration, use the GUI controls to repeat with the current parameters, save them, switch to slanted-LiDAR calibration, or finish. Saving writes `../calibrated_log_params.txt`, relative to the process working directory.

On the first transition to the slanted LiDAR, the GUI collects localization and scan data and prepares the pre-calibration **Pavimento e pareti** map and **Nuvola 3D**. Inspect both tabs, then select **Avvia calibrazione inclinata** to start optimization. These initial previews are generated even if visualizations during calibration are disabled; later previews still follow that setting. Selecting **Ripeti calibrazione** after completion starts the next slanted run without another preview confirmation. Hyperparameter edits made while inspecting the previews are staged for the next run, not the already-prepared one.

Use **Espandi** on the map, trajectory or cost panel to fill the visualization area. Select **Ripristina** on the expanded panel to return to the resizable split view.

In the **Nuvola 3D** tab, the cloud uses world X/Y for the map plane and Z for height. Drag with the left mouse button to orbit around the cloud (horizontally around its vertical axis, vertically to change the viewing elevation), drag with the right button to pan, and use the mouse wheel to zoom around the pointer. **Ripristina vista 3D** restores the initial view. The full point cloud is rendered inside the GUI using OpenGL. On Linux, **Apri in Polyscope** opens the current cloud in a separate Polyscope window, with floor in blue, walls in red, Z pointing up and point radius 0.003 in world units. The window updates automatically when a new cloud is generated, including after slanted calibration with replay visualizations disabled. The main application can continue while Polyscope is open; closing the main application leaves the last cloud visible in Polyscope.

The floor/wall 2D and 3D visualizations classify points using `z_floor_min <= z < z_wall_min` for floor and `z_wall_min <= z <= z_wall_max` for walls, after the existing map filtering. These visualization intervals do not change the calibration's own floor and wall thresholds: calibration still uses `z_floor_min <= z < z_floor_max` and `z_wall_min <= z < z_wall_max`.

To run the optional offscreen OpenGL renderer test (requires EGL development headers and an EGL OpenGL driver):

```bash
cmake -S src/zuppo_calibrator -B src/zuppo_calibrator/build -DZUPPO_BUILD_GPU_TESTS=ON
cmake --build src/zuppo_calibrator/build --target cloud_renderer_test
ctest --test-dir src/zuppo_calibrator/build -R '^cloud_renderer_test$' --output-on-failure
```

The **Iperparametri** tab contains the adjustable motion, localization, voxelization and calibration settings. Changes are staged and applied at the next calibration or test replay, not midway through a run; invalid settings are reported and prevent starting the next operation. **Ripristina iperparametri predefiniti** restores the original settings for the next operation. After a calibration, **Ripristina parametri del log** restores the nominal odometry and both LiDAR poses from the loaded log and returns to the map; press **Avvia replay** to start horizontal calibration again. Hyperparameters can still be adjusted manually, but are not reset, and saved files are not deleted. When finishing or switching to the slanted LiDAR, a confirmation dialog offers to save, continue without saving, or cancel. Structural constants such as packet format and sensor indices are not editable.

After horizontal calibration, the trajectory comparison and cost are displayed together without an additional confirmation: blue is pre-calibration odometry, orange is localization, and green is post-calibration odometry. The exported `trajectories.svg` uses the same colors and labels. The command-line invocation remains available:

```text
./zuppo_calibrator <path_to_image: str> <resolution: float> <path_to_data:str> <plot:bool>
```

Example runs (from `/build`):

```bash
./zuppo_calibrator ../../../assets/map/Hall/hall.png 0.02 ../../../dataset/calibration/Hall/hall_log.txt true
```

## Doxygen documentation

Doxygen documentation can be found [here](https://brunoiannone.github.io/Calibration-framework-for-Zuppo-robot/).
