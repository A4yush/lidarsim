# lidarsim - Documentation

**Version 0.2.0** | C++17 | no external dependencies | Windows (VS 2022), Linux, macOS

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
| `--pos x y z` | 0 0 0 | (`--obj` mode) sensor position |
| `--yaw deg` | 0 | (`--obj` mode) sensor heading |

Examples:

```
lidarsim --demo v2x --sensor hdl64e --frames 50 --out run_hdl64
lidarsim --demo v2x --range 150 --noise 0.05 --dropout 0.05
lidarsim --obj city.obj --pos 0 0 1.8 --sensor hdl32e
```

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

Measured on a 2-core cloud container: about 4 M rays/s for the demo (about 28.8k rays per VLP-16 frame, so
roughly 0.007 s per frame per sensor). A laptop with more cores will be faster.

---

## 8. Known limitations (v0.2)

- **Motion distortion** covers only the sensor's own motion (constant velocity and yaw rate over one sweep). Other vehicles and objects are frozen during a sweep.
- **No beam divergence, multi-return, or weather** (rain, fog, dust) effects. No retro-reflector saturation.
- **Reflectivity** is per material, with no wavelength or surface-roughness dependence. For OBJ scenes it comes from the MTL `Kd` colour (mean of r, g, b), which is only a rough stand-in for lidar reflectivity.
- **Dynamic objects** are tested by brute force inside their bounding box. Large dynamic meshes would need
  a two-level BVH.
- **Sensor tables** for HDL-32E and HDL-64E are approximate.
- **No time synchronisation or communication model:** only the raw data size is reported. Latency, loss and
  fusion algorithms are meant to be added on top (ns-3 or a fusion module).
- **Ground truth boxes** are exported only for the annotated vehicles in the demo scenario. OBJ scenes get per-point class and instance ids but no boxes.

---

## 9. Roadmap

Planned in this order; each step will bump the version and update this file.

1. ~~**v0.2**~~ done in 0.2.0: ground truth labels and boxes, visibility counts, sensor motion distortion, OBJ materials.
2. **v0.3** V2X layer: point cloud compression sizes, transmission latency/loss models, early / late / intermediate fusion.
3. **v0.4** weather noise model; calibration against real lidar data.
4. **Experiments and writing** for the thesis / paper (coverage gain vs. bandwidth, occlusion handling, sensor placement for RSUs).
5. **Unreal Engine 5 port:** same sensor model as a C++ actor using parallel line traces against complex collision, for photo-realistic
   city scenes. The `SensorModel`, noise and output format will be reused so results stay comparable.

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
