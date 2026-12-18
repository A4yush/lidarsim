# lidarsim - Documentation

**Version 0.4.0** | C++17 | no external dependencies | Windows (VS 2022), Linux, macOS

A small, deterministic lidar simulator for V2X (cooperative perception) research. It ray-casts a triangle
scene with a BVH, models a spinning multi-beam sensor (VLP-16 / HDL-32E / HDL-64E style), adds range noise
and dropout, and writes point clouds as PLY. A built-in V2X scenario places three lidars (ego car, oncoming
car, roadside unit) and measures what cooperation adds.

> This file is updated together with every code change. See the [Changelog](#changelog) at the bottom.

---

## 1. Build

Requirements: a C++17 compiler and CMake >= 3.16. No vcpkg packages are needed.

**Visual Studio 2022 (Windows):**

```
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
build\Release\lidarsim.exe --demo v2x
build\Release\test_basic.exe
```

**Linux / macOS:**

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/test_basic
./build/lidarsim --demo v2x
```

### Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `D8016 '/RTC1' and '/O2' command-line options are incompatible` | Fixed in 0.1.1. Make sure you use the updated `CMakeLists.txt`, then **Project > Delete Cache and Reconfigure**. |
| No Build menu, no Configure entry, empty startup list in Visual Studio | The "C++ CMake tools for Windows" component is missing. Tools > Get Tools and Features > Desktop development with C++ > tick it > Modify. Reopen the folder. |
| "error occurred in Miscellaneous Files while opening CMakeLists.txt" | Editor glitch from the missing CMake component. Install it, restart Visual Studio, reopen the folder. |
| Demo is very slow | You are running a Debug build. Use **x64-Release** for experiments. Debug is for stepping through code only. |

---

## 2. Usage

```
lidarsim --demo v2x [options]            built-in cooperative-perception scenario
lidarsim --input <folder> [options]      evaluate a recorded dataset (demo output, Unreal Engine plugin, ...)
lidarsim --obj scene.obj [options]       one scan of an OBJ scene
```

| Option | Default | Meaning |
|---|---|---|
| `--sensor` | `vlp16` | `vlp16`, `hdl32e`, `hdl64e` |
| `--range m` | preset | override max range (metres) |
| `--noise m` | preset | override range noise sigma (metres) |
| `--dropout p` | preset | override probability of a lost return (0..1) |
| `--frames N` | 20 | number of frames in the demo |
| `--speed v` | 8 | speed of the two vehicles, m/s |
| `--roi m` | 60 | radius around the ego car for the coverage metric |
| `--seed S` | 1 | random seed (noise and dropout) |
| `--threads T` | all cores | worker threads (results do not depend on this) |
| `--out dir` | `out` | output folder |
| `--local` | off | write per-sensor PLY files in the sensor frame (raw measurement) instead of the world frame |
| `--distort` | off | the sensors move during the sweep and the files contain the uncorrected ("naive") cloud, see section 5 |
| `--voxel` | 0.3 | V2X: voxel size (m) used to downsample the clouds before sending; 0 = send every point |
| `--bandwidth` | 20 | V2X: link rate in Mbit/s, per sender-to-ego link |
| `--latency` | 10 | V2X: fixed delay in ms |
| `--jitter` | 3 | V2X: random extra delay in ms (half-normal, this sigma) |
| `--loss` | 0.001 | V2X: probability that one packet is lost |
| `--deadline` | 100 | V2X: data arriving later than this (ms) is useless |
| `--bytes-per-point` | 7 | V2X: bytes per transmitted point (7 = 3 x 16-bit position + 8-bit intensity) |
| `--detect-min` | 10 | V2X: an object counts as detected with at least this many evidence units |
| `--detect-voxel` | 0.3 | V2X: evidence unit = occupied voxel of this size (m); 0 = count raw points |
| `--net-seed` | 1 | V2X: seed of the network randomness |
| `--sweep` | off | V2X: run a grid over voxel size and bandwidth instead of a single setting |
| `--bw`, `--voxels` | 2 5 10 20 50 100 / 0 0.2 0.5 1 | sweep grids (lists) |
| `--runs` | 10 | sweep: repetitions with different network seeds |
| `--input dir` | - | evaluate the dataset folder `dir` instead of running the demo (see "Dataset format") |
| `--max-frames N` | all | (`--input` mode) use only the first N frames |
| `--no-ply` | off | (`--input` mode) do not write the fused PLY files |
| `--pos x y z` | 0 0 0 | (`--obj` mode) sensor position |
| `--yaw deg` | 0 | (`--obj` mode) sensor heading |

Examples:

```
lidarsim --demo v2x --sensor hdl64e --frames 50 --out run_hdl64
lidarsim --demo v2x --range 150 --noise 0.05 --dropout 0.05
lidarsim --obj city.obj --pos 0 0 1.8 --sensor hdl32e
lidarsim --input out_demo --bandwidth 5 --out eval_5mbps        (re-evaluate a recorded run with another link)
lidarsim --input D:\MyProject\Saved\LidarSim\20261214_180000 --sweep --out ue_sweep
python tools/plot_results.py ue_sweep                            (figures into ue_sweep/plots)
```

With `--input`, the sensor options (`--sensor`, `--noise`, ...) have no effect: the points are already recorded.
All V2X options (`--voxel`, `--bandwidth`, `--detect-min`, `--sweep`, ...) work as usual.

OBJ files: `v`, `f`, `o`/`g`, `usemtl` and `mtllib` lines are read (faces are fan-triangulated). Units are metres,
z is up. Each `o` or `g` line starts a new object (instance id). `usemtl name` selects a material by name; its
reflectivity is the mean of `Kd` (r, g, b) from the `.mtl` file next to the OBJ, or 0.5 if there is none.
Triangles before any `usemtl` get the default material (reflectivity 0.5).

---

## 3. Outputs

For each demo frame `NNNN` in the output folder:

| File | Content |
|---|---|
| `frame_NNNN_ego.ply`, `_v2.ply`, `_rsu.ply` | one sensor's cloud (world frame, or sensor frame with `--local`) |
| `frame_NNNN_merged.ply` | all sensors together in the world frame; scalar field `sensor` = 0 ego, 1 v2, 2 rsu |
| `poses.csv` | sensor pose per frame: x, y, z, yaw, pitch, roll |
| `stats.csv` | per frame and source: points, raw bytes, Mbit/s, ROI voxel count |
| `gt_boxes.csv` | ground truth 3D boxes of annotated objects per frame (see below) |
| `visibility.csv` | points per annotated object and source per frame (see below) |
| `classes.csv` | label index -> class name and reflectivity |
| `run_info.txt` | version and parameters of the run, for reproducibility |
| `dataset.txt` | describes the folder (frame rate, coordinate frame, ego vehicle id) so `--input` can read it again |
| `v2x.csv` | per frame: objects, detections (ego / early / late / ideal), recall, bytes, usable messages, latency (see V2X layer) |
| `frame_NNNN_fused.ply` | what the ego car really holds after early fusion: its own cloud + the sender clouds that arrived in time |
| `sweep.csv` | (`--sweep` only) one row per voxel size and bandwidth: mean recall, bandwidth, on-time ratio |

PLY layout: binary little-endian, properties `x y z intensity` (float32), `sensor` (uint8), `label` (uint8, class) and `instance` (int32, object id, -1 = none).
Open in CloudCompare, MeshLab, or Open3D. In CloudCompare, colour by the `sensor` scalar field.

`stats.csv` columns:

- `bytes` = points x 16 (x, y, z, intensity as float32, uncompressed).
- `mbps` = bytes x 8 x frame rate / 1e6, the bandwidth needed to share the raw cloud at the sensor rate.
  Use this as input to your ns-3 / 5G model.
- `roi_voxels` = number of occupied 0.5 m voxels within `--roi` metres (horizontal) of the ego car.
  For the `merged` row this counts all three sensors. The ratio merged / ego is a simple measure of
  cooperative coverage gain.

### Ground truth files (0.2.0)

- **Per-point labels:** every point has `label` (semantic class = material index, see `classes.csv`: asphalt, building,
  vehicle, pole) and `instance` (which object it hit). In CloudCompare these appear as scalar fields.
- **`gt_boxes.csv`:** one row per annotated object per frame: `instance, name, class, cx, cy, cz, length, width, height,
  yaw_deg`. Annotated objects in the demo: parked cars, the truck, the ego car and the oncoming car. Length is along the
  heading. Use these as ground truth for detection and tracking experiments.
- **`visibility.csv`:** for every frame, source (`ego`, `v2`, `rsu`, `merged`) and annotated object, the number of lidar
  points that landed on it. This measures occlusion directly. In the default scenario the ego car has about 60 points
  on the stopped truck, while the merged cloud has about 790.
- **`instance` ids** are the same in `gt_boxes.csv`, `visibility.csv` and the PLY files, and stay the same across frames.

### Dataset format (0.4.0)

A **dataset folder** holds recorded frames from any source. lidarsim's demo writes one; the Unreal Engine plugin
(`docs/UE5_PLUGIN.md`) writes one; you can convert other data (CARLA, real recordings) into it.
`lidarsim --input <folder>` evaluates it.

| File | Required | Content |
|---|---|---|
| `poses.csv` | yes | `frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg`. One row per frame and sensor. **Sensor 0 is the receiver (ego car)**, others are senders. Ids must be 0, 1, 2, ... without gaps. |
| `frame_NNNN_<name>.ply` | yes | one cloud per frame and sensor (`<name>` from `poses.csv`), **world frame**, metres, x forward, y left, z up. Properties `x y z` are required; `intensity`, `sensor`, `label`, `instance` are used when present (any numeric type, binary little-endian or ASCII). |
| `gt_boxes.csv` | yes | `frame,instance,name,class,cx,cy,cz,...` (extra columns allowed). Objects whose `instance` matches the points' `instance` field are evaluated. |
| `dataset.txt` | no | `key value` lines: `rate_hz` (default 10), `coordinates` (`world`; `local` is refused), `ego_instance` (the receiver's own object id, excluded from the objects), `source` (free text). |

Without `dataset.txt` (folders made by lidarsim 0.3 and older) the frame rate is 10 Hz and an object named
`ego_car` is excluded. Re-evaluating the demo's own output folder with `--input` gives exactly the same `v2x.csv`
and `sweep.csv` as the original run (checked in development).

### Figures (`tools/plot_results.py`)

`python tools/plot_results.py <folder>` (needs `pip install matplotlib`) reads `sweep.csv` and/or `v2x.csv` and writes
PNG and PDF figures to `<folder>/plots/`: recall vs bandwidth (with ego / late / ideal reference lines), on-time
messages vs bandwidth, recall vs data rate per voxel size, and recall per frame. `--dark` gives a dark background for
slides. Fonts are Times-like serif to match a paper.

---

## 4. Coordinate conventions

- World and sensor frames: x forward, y left, z up (right-handed), metres.
- Angles in degrees. Rotation is `R = Rz(yaw) * Ry(pitch) * Rx(roll)`; positive yaw turns left.
- Sensor frame azimuth 0 points along sensor +x and increases counter-clockwise (seen from above).
  Elevation is positive upward.

---

## 5. Architecture

A file-by-file walkthrough of the code, with the maths, is in [`docs/CODE_GUIDE.md`](docs/CODE_GUIDE.md).

```
src/vec.h       Vec3, Mat3, Ray, AABB (header only)
src/scene.h/.cpp  Triangle, BVH, Scene (static geometry + per-frame dynamic objects), OBJ loader
src/lidar.h/.cpp  SensorModel presets, Pose, Point, scan()
src/io.h        PLY writer
src/rng.h       random number generator shared by sensor noise and network model
src/v2x.h/.cpp  V2X layer: downsampling, link model, early/late fusion, detection proxy, recall
src/dataset.h/.cpp  dataset folders: PLY reader (binary/ASCII), poses/boxes loader for --input
tools/plot_results.py  figures from sweep.csv / v2x.csv
ue5/LidarSim/   Unreal Engine 5 plugin (docs/UE5_PLUGIN.md)
src/main.cpp    CLI, V2X demo scenario, metrics
tests/test_basic.cpp  correctness tests
```

**Scene.** Static triangles go into a BVH built once. Dynamic objects (vehicles) are small triangle lists
rebuilt every frame; each has a bounding box that is tested before its triangles, so moving cars cost
almost nothing. A sensor can ignore the object that carries it (its own car), as real datasets crop their
own vehicle.

**BVH.** Median split on the longest centroid axis, leaves of up to 4 triangles, stack-based traversal.

**scan().** For every azimuth step and channel it builds the beam direction from the sensor model, rotates
it into the world, traces it, applies noise and dropout, and computes intensity. Azimuth steps are split
across threads. Each firing has its own RNG stream seeded from `(seed, frame, sensorId, step)`, so output is
bit-identical for any thread count.

### Sensor model parameters

| Parameter | Meaning | VLP-16 | HDL-32E | HDL-64E |
|---|---|---|---|---|
| channels | beams stacked vertically | 16 | 32 | 64 |
| elevation | vertical angles | -15..+15 (exact) | -30.67..+10.67 (linear approx.) | -24.9..+2 (linear approx.) |
| azimuthSteps | firings per revolution | 1800 (0.2 deg) | 1800 | 2000 (0.18 deg) |
| rateHz | revolutions per second | 10 | 10 | 10 |
| range | min .. max (m) | 0.5 .. 100 | 0.5 .. 100 | 0.5 .. 120 |
| rangeNoiseSigma | Gaussian range noise (m) | 0.03 | 0.02 | 0.02 |
| dropout | probability a return is lost | 0.01 | 0.01 | 0.01 |

The HDL elevation tables are evenly spaced approximations, not the exact datasheet tables. Noise values
are plausible defaults, not calibrated to a specific unit. Calibrate against your sensor's datasheet or
data before using absolute numbers in a paper.

### Sensor motion (`--distort`)

During one sweep (0.1 s at 10 Hz) a car at 8 m/s travels 0.8 m. `scan()` therefore gives every firing its own sensor
position (`position + velocity * t`, optionally with a yaw rate), where `t` is the firing time within the sweep.
Every point stores two positions:

- `local`: the raw measurement (range along the beam) in the sensor frame at firing time;
- `world`: the true world position of the hit.

Without `--distort`, the PLY files contain the true world positions (an ideal, motion-compensated cloud). With `--distort`
they contain what a pipeline that ignores the motion would produce: every raw point placed with the pose at the *start*
of the sweep. In a test run this made the truck's rear face (facing the direction of travel) spread from about 3 cm
to about 40 cm and shifted it by about 0.4 m. Surfaces parallel to the motion (the building facades) are not changed.
Only the sensor moves during a sweep. All other objects are frozen.

### Intensity

`intensity = reflectivity x cos(angle of incidence)`, clamped to 0..1. Reflectivity is per material:
asphalt 0.25, building 0.45, vehicle paint 0.60, pole 0.30. This is a Lambertian approximation.

---

## 6. The V2X demo scenario

A two-lane road along x with buildings, light poles and parked cars on both sides.

- **Truck:** stopped in the ego lane at x = 0 (9 x 2.5 x 3.4 m). It blocks the ego car's view of the road ahead.
- **Ego car:** lane y = -3.5, starts at x = -40, drives +x at `--speed`. Lidar 1.9 m high.
- **Oncoming car:** lane y = +3.5, starts at x = 60, drives -x. Lidar 1.9 m high.
- **RSU:** fixed at (10, 7.5), 5.5 m high on a pole.

The two cars are also solid objects, so they occlude each other's and the RSU's rays.

The console output per frame shows points per sensor and how many more ROI voxels the merged cloud covers
than the ego car alone. Cars use 4.5 x 1.8 x 1.2 m bodies with a 2.4 x 1.7 x 0.5 m cabin.

### The V2X layer (0.3.0)

After the lidars have scanned a frame, the ego car (receiver) gets help from two senders: the oncoming car and
the roadside unit (RSU). Two strategies are evaluated side by side:

- **Early fusion:** each sender downsamples its cloud (`--voxel`), sends it, and the ego car merges what arrives.
  Message size = 64 bytes header + points x `--bytes-per-point` (default 7 = quantised x, y, z as 16 bit and
  intensity as 8 bit, no entropy coding, so real codecs would be smaller).
- **Late fusion:** each sender detects objects itself and sends only the list: 64 bytes + 48 bytes per object.

**Link model** (one independent link per sender, no contention between links):

- packets = ceil(bytes / 1400)
- latency = fixed latency + |jitter| + bytes x 8 / bandwidth
- a message is delivered only if **all** its packets survive, i.e. with probability (1 - loss)^packets. There is no
  retransmission (UDP-like). Big raw clouds therefore lose far more messages than small ones.
- a delivered message is useful only if latency <= deadline (default 100 ms, one frame period). Late data is discarded.

**Detection proxy (not a real detector).** Using the ground truth object ids, an object counts as *detected* if the
receiver holds at least `--detect-min` (10) units of evidence on it. By default the unit is an occupied voxel of
`--detect-voxel` (0.3 m), so two sensors seeing the same surface are not double counted, and downsampling at the same
voxel size loses nothing. With `--detect-voxel 0` the unit is a raw lidar point.

**Metric.** For the annotated objects within `--roi` (60 m) of the ego car, ego car excluded, the fraction detected:

| Column | Meaning |
|---|---|
| `recall_ego` | the ego car alone |
| `recall_early` | ego + senders' downsampled clouds that arrived in time |
| `recall_late` | ego detections + senders' detection lists that arrived in time |
| `recall_ideal` | ego + all full clouds, no network (upper bound) |

**Running it:**

```
lidarsim --demo v2x --out out_v2x                              (one setting, v2x.csv + fused clouds)
lidarsim --demo v2x --bandwidth 10 --voxel 0.5 --loss 0.01     (another link)
lidarsim --demo v2x --sweep --out out_sweep                    (grid, sweep.csv, takes ~10 s)
lidarsim --demo v2x --sweep --detect-min 30 --runs 20          (harder detection threshold)
```

The lidar frames are scanned once and kept in memory, then every network setting is evaluated on them, so a sweep
costs little more than one run. Memory grows with the number of frames (about 4 MB per frame with a VLP-16 and
three sensors).

**Example results** (default scenario, VLP-16, 20 frames, 10 network seeds, `--detect-min 10`):

| Setting | Recall | Data to the ego car |
|---|---|---|
| ego alone | 0.850 | none |
| early fusion, raw cloud, 20 Mbps link | 0.981 | 27.9 Mbps offered, only 90% of messages on time |
| early fusion, 0.3 m voxels, 10 Mbps link | 0.982 | 10 Mbps, 98% on time |
| early fusion, 1.0 m voxels | 0.971 | 4.6 Mbps |
| late fusion | 0.961 | well below 0.1 Mbps |
| ideal (no network) | 0.983 | upper bound |

With `--detect-min 30` (a stricter detector) the numbers become: ego 0.467, early 0.601, late 0.478, ideal 0.606. Late
fusion helps less there because no single sender has enough evidence alone, while early fusion combines partial
views. These are results of one small synthetic scenario and a proxy detector, so use them to see the mechanics,
not as general conclusions.

---

## 7. Tests

`test_basic` checks:

1. Analytic range to a ground plane (2 m / sin 10 deg) and normal orientation.
2. BVH equals brute-force intersection (5000 random rays, 2000 random triangles).
3. Scan output is identical with 1 and 4 threads.
4. `ignoreObject` removes self-occlusion.
5. VLP-16 ray count (16 x 1800).
6. Ground truth: a hit reports the right instance, class and distance; scan points carry them.
7. Sensor motion: a 10 m/s sensor facing a wall 30 m away sees it about 1 m closer at the end of the sweep.
8. OBJ loader: `usemtl`/`mtllib` create materials with reflectivity from `Kd`; `o` lines start new instances.
9. Voxel downsampling keeps the first point per voxel; voxel 0 keeps everything.
10. Link model: 125 kB at 10 Mbps takes 110 ms with 10 ms fixed delay and 90 packets; loss 1 never delivers; late data is not usable.
11. Fusion: an object the ego car barely sees but a sender sees well is detected after fusion with a good link and not with a dead link; payload and fused-cloud sizes; network randomness is deterministic.
12. Evidence: 50 points in one voxel count as 1 voxel; two partial views combine to reach the threshold only with early fusion.
13. PLY reader: binary round trip with `writePLY` is exact; an ASCII file with extra and missing properties is read with defaults.
14. Dataset folder: frames, sensors and objects load, the ego vehicle is excluded, the sensor-frame position and range are recovered from the pose, and `coordinates local` is refused.

Measured on a 2-core cloud container: about 4 M rays/s for the demo (about 28.8k rays per VLP-16 frame, so
roughly 0.007 s per frame per sensor). A laptop with more cores will be faster.

---

## 8. Known limitations (v0.4)

- **Motion distortion** covers only the sensor's own motion (constant velocity and yaw rate over one sweep). Other vehicles and objects are frozen during a sweep.
- **No beam divergence, multi-return, or weather** (rain, fog, dust) effects. No retro-reflector saturation.
- **Reflectivity** is per material, with no wavelength or surface-roughness dependence. For OBJ scenes it comes from the MTL `Kd` colour (mean of r, g, b), which is only a rough stand-in for lidar reflectivity.
- **Dynamic objects** are tested by brute force inside their bounding box. Large dynamic meshes would need
  a two-level BVH.
- **Sensor tables** for HDL-32E and HDL-64E are approximate.
- **V2X detection is a proxy:** it uses the ground truth object ids and a threshold on evidence (occupied voxels or points). There are no false positives, no classification, no box accuracy. A real detector (for example PointPillars) would behave differently.
- **Network model is simple:** independent links, no channel contention, no retransmission, no handover, no mobility-dependent rate. Use ns-3 for a detailed network and feed it the traces (sizes and times) from `v2x.csv`.
- **No localisation or clock errors:** poses are exact and clocks are perfect. Late data is discarded, not extrapolated.
- **Payload model:** 7 bytes per point is simple quantisation. Real point cloud codecs (octree, Draco, learned) reach less.
- **Small experiment:** one scenario, two senders, one receiver. The sweep repeats only the network randomness; the lidar noise is fixed by `--seed`, so spread between runs underestimates the true variability.
- **Unreal Engine plugin:** written but not yet compiled by the author; all beams of a scan fire at one instant (no motion distortion); reflectivity from tags only. See `docs/UE5_PLUGIN.md`.
- **`--input` evaluation** uses only positions, object ids and poses: the detection proxy is the same oracle as for the demo.
- **Ground truth boxes** are exported only for the annotated vehicles in the demo scenario. OBJ scenes get per-point class and instance ids but no boxes.

---

## 9. Roadmap

Planned in this order; each step will bump the version and update this file.

1. ~~**v0.2**~~ done in 0.2.0: ground truth labels and boxes, visibility counts, sensor motion distortion, OBJ materials.
2. ~~**v0.3**~~ done in 0.3.0: downsampling and payload sizes, link model, early and late fusion, evidence-based detection proxy, recall, bandwidth sweep. Still open: intermediate (feature) fusion and a real detector.
3. ~~**v0.4**~~ done in 0.4.0: dataset format and `--input` evaluation, Unreal Engine 5 plugin (sensor, recorder, mover), figure script.
4. **v0.5** first Unreal scenarios (blind junction, truck occlusion, pedestrian) and their results; a CARLA converter into the dataset format.
5. **v0.6** a non-oracle detector (ground removal, clustering, box fitting, IoU matching against `gt_boxes.csv`).
6. **v0.7** network traces from ns-3 (your 5G / SDN vehicular setup) instead of the simple link model.
7. **Experiments and writing** for the thesis / paper. Weather noise and calibration against real lidar data later.

---

## 10. Publishing to GitHub

One-time setup, from the project folder (the one containing `CMakeLists.txt`):

1. On github.com click **New repository**. Name: `lidarsim`. Leave "Add a README", ".gitignore" and "license" **unchecked**
   (the project already has a README and `.gitignore`). Pick **Public** if you want it on your CV.
2. Add a licence. MIT is the common choice for research code: create a file named `LICENSE` with the MIT text
   and your name and year (GitHub's "Add file > Create new file > LICENSE" offers a template). Without a licence,
   others legally cannot reuse the code.
3. Push:

```
git init
git add .
git commit -m "lidarsim v0.1.0: C++ lidar simulator for V2X research"
git branch -M main
git remote add origin https://github.com/<your-username>/lidarsim.git
git push -u origin main
git tag v0.1.0
git push origin v0.1.0
```

4. On the repository page: add a one-line description, set topics (`lidar`, `simulation`, `v2x`, `cpp`,
   `cooperative-perception`, `autonomous-driving`), and **Pin** the repository on your profile.
5. Optional: **Releases > Draft a new release** from tag `v0.1.0` and attach the Windows build.

Do not commit: the `build/` folder, generated `out*/` folders, or `*.ply` files (they are large and are already
in `.gitignore`). Keep sample images small, in `docs/`.

**Every later change:**

```
git add .
git commit -m "v0.2.0: <what changed>"
git push
git tag v0.2.0 && git push origin v0.2.0
```

Update the version in `CMakeLists.txt`, the title of this file, and the Changelog in the same commit, so the code
and the documentation never disagree.

---

## Changelog

### 0.4.0 - 2026-12-14
- **Dataset format and `--input`:** recorded frames from any source (lidarsim demo, Unreal Engine plugin, converted data) can be evaluated with the V2X layer, as a single run or a sweep. New `src/dataset.h/.cpp` (PLY reader for binary and ASCII files, folder loader). New options `--input`, `--max-frames`, `--no-ply`.
- The demo writes `dataset.txt`, so its output folder is a dataset. Re-evaluating it with `--input` reproduces `v2x.csv` and `sweep.csv` exactly.
- The V2X runners work with any number of senders (sensor 0 = receiver, 1..N = senders) instead of exactly two.
- **Unreal Engine 5 plugin** (`ue5/LidarSim`, guide in `docs/UE5_PLUGIN.md`): LidarSim Sensor component (same sensor model and presets), LidarSim Recorder (writes the dataset format with ground-truth boxes, fixed time step), LidarSim Mover (constant-speed test traffic). Not yet compiled by the author.
- **Figures:** `tools/plot_results.py` turns `sweep.csv` / `v2x.csv` into PNG and PDF plots.
- `.gitignore` also ignores Unreal build folders, Python caches and generated plots.
- Demo output is bit-identical to 0.3.0. Tests: 28 checks (5 new).

### 0.3.0 - 2026-12-13
- New V2X layer (`src/v2x.h/.cpp`): voxel downsampling, payload size model, link model (bandwidth, latency, jitter, per-packet loss, deadline), early fusion (point clouds) and late fusion (detection lists).
- Detection proxy from ground truth: an object is detected with enough evidence (occupied voxels of `--detect-voxel`, or raw points with `--detect-voxel 0`); recall for ego alone, early, late and ideal.
- New outputs: `v2x.csv` (per frame), `frame_NNNN_fused.ply` (what the ego car really holds), `sweep.csv` (grid over voxel size and bandwidth with `--sweep`, `--bw`, `--voxels`, `--runs`).
- New options: `--voxel --bandwidth --latency --jitter --loss --deadline --bytes-per-point --detect-min --detect-voxel --net-seed`.
- The RNG moved to `src/rng.h` (shared by sensor and network). Lidar output is bit-identical to 0.2.0 for the same arguments.
- The demo now scans once and keeps the frames in memory, so many network settings can be evaluated on the same data.
- Tests: 23 checks (11 new).

### 0.2.0 - 2026-12-12
- Ground truth: every point carries `label` (class) and `instance` (object id); PLY files have the two new properties.
- New outputs: `gt_boxes.csv` (3D boxes), `visibility.csv` (points per object and source), `classes.csv`, `run_info.txt`.
- Sensor motion during the sweep (`ScanOptions::velocity`, `yawRateDegPerSec`); `--distort` writes the uncorrected cloud.
- OBJ loader: `o`/`g` (instances), `usemtl`, `mtllib` (reflectivity from `Kd`).
- Scene API: `newInstance()`, `findMaterial()`, `addDynamic(tris, id)` keeps ids stable across frames.
- Console output of the demo shows points on the truck for ego vs merged.
- Tests: 12 checks (6 new). `docs/CODE_GUIDE.md` updated.

### 0.1.1 (docs revision) - 2026-12-12
- Added `docs/CODE_GUIDE.md`: file-by-file explanation of every header and source file, the maths (ray-triangle test, BVH, slab test, noise, intensity), the demo flow and how to extend the code. No code changes.

### 0.1.1 - 2026-12-12
- Fix: MSVC Debug builds failed with D8016 (`/RTC1` incompatible with `/O2`). `CMakeLists.txt` no longer forces an optimisation flag; the build type decides (Release is optimised).
- Removed `/fp:fast` (fast-math) from the MSVC flags, which also helps reproducible results across compilers.
- Added troubleshooting table to section 1.

### 0.1.0 (docs revision) - 2026-12-09
- Added section 10 (publishing to GitHub) and `README.md`. No code changes.

### 0.1.0 - 2026-12-09
- First version: BVH ray caster, spinning lidar model with VLP-16 / HDL-32E / HDL-64E presets, noise, dropout, intensity.
- Multithreaded, deterministic scan.
- Binary PLY output; OBJ loader.
- V2X demo (ego + oncoming car + RSU, stopped truck occluder) with `stats.csv` (points, raw bandwidth, ROI voxel coverage) and `poses.csv`.
- Test suite and CMake build.
