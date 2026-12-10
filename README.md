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

Run without arguments to open the graphical configuration window:

```bash
./zuppo_calibrator
```

#### Setup

- Choose English or Italian with the flag buttons. The labels below refer to the English interface; terminal output and third-party errors retain their original language.
- Select a map, dataset, map resolution and starting sensor. The Hall map and dataset are preselected. Use the folder buttons or edit the paths directly. On Linux the file chooser requires `kdialog` or `zenity`.
- Paths are relative to the working directory from which the program is launched; absolute paths also work. File chooser selections are converted to relative paths where possible.
- Optionally select saved calibration parameters. Leave this field empty to use the nominal parameters from the log. The file supplies odometry and both LiDAR poses, not the map, log or hyperparameters.
- Starting directly with the slanted LiDAR still deskews horizontal scans and localizes the robot, but does not optimize the horizontal parameters.
- Choose whether to show replay visualizations, then select **Start calibration**. A progress bar reports the current log-processing phase and its percentage, not total calibration progress.

#### Replay and horizontal calibration

Select **Start replay** after the map loads. Use **Pause** and **Resume** during processing. With replay visualizations disabled, per-frame animation is skipped, but the final horizontal map still shows accumulated scans in red and the localized trajectory in green. The visualization setting can also be changed before the next replay.

The **Map and plots** tab displays maps and plots side by side:

- Drag the dividers to resize panels. Use **Expand** and **Restore** to toggle an individual panel.
- Zoom maps with the mouse wheel, pan with the right or middle mouse button, and select **Fit map** to reset the view.
- Once horizontal calibration finishes, use the slider and **Previous**/**Next** buttons in the **Localized** map to inspect the accumulated scans and trajectory frame by frame. Frame 0 is the initial map. This also works when replay animation was disabled. The latest **Test** replay replaces the inspected sequence. The viewer stores filtered scan points and poses, plus at most four intermediate map snapshots, rather than one image per frame.
- After horizontal calibration, the trajectory plot compares pre-calibration odometry in blue, localization in orange and post-calibration odometry in green. The cost is shown alongside it; `trajectories.svg` uses the same colors and labels.
- **Test** re-deskews and replays the log with the calibrated parameters. The **Test parameters** tab compares the resulting trajectories with the previous localization without changing the original plots. Drag to pan, use the mouse wheel to zoom and double-click to fit. Test is available once per horizontal calibration and becomes available again after repeating calibration.

#### Slanted calibration

The horizontal LiDAR is used internally for localization. The map panel instead shows the slanted LiDAR's floor and wall projections, and the plot panel shows the slanted calibration cost.

On the first run, inspect **Floor and walls - before** and **3D cloud**, then select **Start slanted calibration**. These previews are prepared even when replay visualizations are disabled. After calibration, **Floor and walls - after** shows the result while the before map remains available for comparison. On each **Repeat calibration**, the previous after map becomes the new before map, and the new result becomes the after map. Both maps are retained regardless of the visualization setting.

The slanted cost plot automatically fits each new result when first displayed; subsequent manual zoom and pan remain in effect until the next result. Repeated slanted calibrations start without another preview confirmation. Hyperparameter edits made while inspecting the first preview apply to the next run, not the already-prepared one.

#### 3D cloud and Polyscope

The **3D cloud** tab uses world X/Y for the map plane and Z for height. Drag with the left mouse button to orbit, drag with the right button to pan, and use the mouse wheel to zoom around the pointer. **Reset 3D view** restores the initial view. The cloud is rendered inside the GUI using OpenGL.

On Linux, **Open in Polyscope** opens the current cloud in a separate window: floor is blue, walls are red, Z points up, and the point radius is 0.003 world units. The window updates when a new cloud is generated, including after slanted calibration with replay visualizations disabled. Closing the main application leaves the last cloud visible in Polyscope. Otherwise, later 3D previews follow the visualization setting.

Both 2D and 3D views classify points after map filtering: floor uses `z_floor_min <= z < z_wall_min`, and walls use `z_wall_min <= z <= z_wall_max`. Calibration itself retains its separate thresholds: `z_floor_min <= z < z_floor_max` for floor and `z_wall_min <= z < z_wall_max` for walls.

#### Parameters, saving and monitor

- The **Hyperparameters** tab controls motion, localization, voxelization and calibration settings. Changes apply to the next calibration or test, not to an operation already in progress. Invalid settings prevent the next operation. **Reset default hyperparameters** restores the defaults for the next operation; structural constants are not editable.
- After a calibration, **Restore log parameters** discards the current calibration, restores nominal odometry and both LiDAR poses from the log, and returns to horizontal calibration. It does not reset hyperparameters or delete saved files. Select **Start replay** to begin again.
- **Save parameters** writes `../calibrated_log_params.txt` relative to the working directory and may overwrite an existing file. When finishing or switching sensors, a dialog offers to save, continue without saving, or cancel.
- The **Message monitor** starts hidden. Click **Monitor** at the bottom right to show or hide it; the button is brighter while open. The monitor stays above the other panels and preserves terminal ANSI colors. Right-click **Monitor** to enable or suppress messages in both the monitor and terminal.

#### Optional tests and command-line use

To run the saved-parameter test, configure with `-DZUPPO_BUILD_TESTS=ON`, build `saved_calibration_test`, and run `ctest --test-dir src/zuppo_calibrator/build -R '^saved_calibration_test$' --output-on-failure` from the repository root.

The optional offscreen OpenGL renderer test requires EGL development headers and an EGL OpenGL driver:

```bash
cmake -S src/zuppo_calibrator -B src/zuppo_calibrator/build -DZUPPO_BUILD_GPU_TESTS=ON
cmake --build src/zuppo_calibrator/build --target cloud_renderer_test
ctest --test-dir src/zuppo_calibrator/build -R '^cloud_renderer_test$' --output-on-failure
```

The command-line invocation remains available:

```text
./zuppo_calibrator <path_to_image: str> <resolution: float> <path_to_data:str> <plot:bool>
```

Example runs (from `/build`):

```bash
./zuppo_calibrator ../../../assets/map/Hall/hall.png 0.02 ../../../dataset/calibration/Hall/hall_log.txt true
```

## Doxygen documentation

Doxygen documentation can be found [here](https://brunoiannone.github.io/Calibration-framework-for-Zuppo-robot/).
