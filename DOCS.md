# lidarsim - Documentation

**Version 0.1.0** | C++17 | no external dependencies | Windows (VS 2022), Linux, macOS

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
| `--local` | off | write per-sensor PLY files in the sensor frame instead of the world frame |
| `--pos x y z` | 0 0 0 | (`--obj` mode) sensor position |
| `--yaw deg` | 0 | (`--obj` mode) sensor heading |

Examples:

```
lidarsim --demo v2x --sensor hdl64e --frames 50 --out run_hdl64
lidarsim --demo v2x --range 150 --noise 0.05 --dropout 0.05
lidarsim --obj city.obj --pos 0 0 1.8 --sensor hdl32e
```

OBJ files: only `v` and `f` lines are read (faces are fan-triangulated). Units are metres, z is up.
Every triangle gets one material with reflectivity 0.5.

---

## 3. Outputs

For each demo frame `NNNN` in the output folder:

| File | Content |
|---|---|
| `frame_NNNN_ego.ply`, `_v2.ply`, `_rsu.ply` | one sensor's cloud (world frame, or sensor frame with `--local`) |
| `frame_NNNN_merged.ply` | all sensors together in the world frame; scalar field `sensor` = 0 ego, 1 v2, 2 rsu |
| `poses.csv` | sensor pose per frame: x, y, z, yaw, pitch, roll |
| `stats.csv` | per frame and source: points, raw bytes, Mbit/s, ROI voxel count |

PLY layout: binary little-endian, properties `x y z intensity` (float32) and `sensor` (uint8).
Open in CloudCompare, MeshLab, or Open3D. In CloudCompare, colour by the `sensor` scalar field.

`stats.csv` columns:

- `bytes` = points x 16 (x, y, z, intensity as float32, uncompressed).
- `mbps` = bytes x 8 x frame rate / 1e6, the bandwidth needed to share the raw cloud at the sensor rate.
  Use this as input to your ns-3 / 5G model.
- `roi_voxels` = number of occupied 0.5 m voxels within `--roi` metres (horizontal) of the ego car.
  For the `merged` row this counts all three sensors. The ratio merged / ego is a simple measure of
  cooperative coverage gain.

---

## 4. Coordinate conventions

- World and sensor frames: x forward, y left, z up (right-handed), metres.
- Angles in degrees. Rotation is `R = Rz(yaw) * Ry(pitch) * Rx(roll)`; positive yaw turns left.
- Sensor frame azimuth 0 points along sensor +x and increases counter-clockwise (seen from above).
  Elevation is positive upward.

---

## 5. Architecture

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

Measured on a 2-core cloud container: about 4 M rays/s for the demo (about 28.8k rays per VLP-16 frame, so
roughly 0.007 s per frame per sensor). A laptop with more cores will be faster.

---

## 8. Known limitations (v0.1)

- **No motion distortion:** the whole sweep is traced from one pose, although `Point.time` is recorded.
- **No beam divergence, multi-return, or weather** (rain, fog, dust) effects. No retro-reflector saturation.
- **Reflectivity** is per material, with no wavelength or surface-roughness dependence. OBJ scenes use one material.
- **Dynamic objects** are tested by brute force inside their bounding box. Large dynamic meshes would need
  a two-level BVH.
- **Sensor tables** for HDL-32E and HDL-64E are approximate.
- **No time synchronisation or communication model:** only the raw data size is reported. Latency, loss and
  fusion algorithms are meant to be added on top (ns-3 or a fusion module).
- **Ground truth labels** (object ids, bounding boxes) are not exported yet.

---

## 9. Roadmap

Planned in this order; each step will bump the version and update this file.

1. **v0.2** export ground truth (per-point object id, box labels), motion distortion, per-material OBJ (MTL).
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

### 0.1.0 (docs revision) - 2026-12-09
- Added section 10 (publishing to GitHub) and `README.md`. No code changes.

### 0.1.0 - 2026-12-09
- First version: BVH ray caster, spinning lidar model with VLP-16 / HDL-32E / HDL-64E presets, noise, dropout, intensity.
- Multithreaded, deterministic scan.
- Binary PLY output; OBJ loader.
- V2X demo (ego + oncoming car + RSU, stopped truck occluder) with `stats.csv` (points, raw bandwidth, ROI voxel coverage) and `poses.csv`.
- Test suite and CMake build.
