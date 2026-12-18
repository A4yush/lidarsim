# lidarsim - Code Guide

How every file works, in the order that is easiest to read. Matches **version 0.4.0**. The Unreal Engine plugin has its own guide: `docs/UE5_PLUGIN.md` (section 6). Update this file whenever the code changes (see the changelog in `DOCS.md`).

---

## 0. The big picture

A lidar fires laser beams and measures how far each one travels before it hits something. The simulator does exactly that with maths:

```
SensorModel (beam angles)  +  Pose (where the sensor is)
              |
              v
   for every beam: build a Ray ----> Scene.trace(ray) ----> nearest Hit (distance, normal, material)
              |
              v
   add noise, drop some returns, compute intensity ----> Point
              |
              v
   list of Points  ---> writePLY()
              |
              v   (V2X layer, v2x.h/.cpp: several sensors, one receiver)
   downsample -> payload size -> link model -> usable at the receiver?
              |
              v
   early fusion (merge clouds) / late fusion (merge detection lists) -> which objects are detected? -> recall
```

Data flow between files:

```
vec.h  <--  scene.h/.cpp  <--  lidar.h/.cpp  <--  main.cpp
                                    ^                 |
                                io.h (PLY output) ----+
v2x.h/.cpp builds on lidar.h and rng.h and is used by main.cpp and the tests.
dataset.h/.cpp reads recorded folders (PLY + CSV) into the same structures; main.cpp uses it for --input.
tests/test_basic.cpp uses scene + lidar + v2x + dataset
```

**Recommended reading order:** `vec.h` -> `scene.h` -> `scene.cpp` -> `rng.h` -> `lidar.h` -> `lidar.cpp` -> `io.h` -> `v2x.h` -> `v2x.cpp` -> `dataset.h` -> `dataset.cpp` -> `main.cpp` -> `tests/test_basic.cpp`.

---

## 1. `src/vec.h` - basic maths (header only)

Everything is `float` and lives in `namespace lidarsim`.

| Item | What it is |
|---|---|
| `Vec3` | x, y, z with `+ - *`, `dot`, `cross`, `length`, `normalize`. |
| `Mat3` | 3x3 rotation matrix (row-major). `R * v` rotates a vector. |
| `rotationZYX(yaw, pitch, roll)` | Builds `R = Rz(yaw) * Ry(pitch) * Rx(roll)`, angles in degrees. |
| `Ray` | Origin `o` and **normalised** direction `d`. |
| `AABB` | Axis-aligned bounding box (`mn`, `mx`). `grow()` enlarges it; `hit()` is the ray-box test. |

**Conventions:** x forward, y left, z up. Positive yaw turns left (counter-clockwise from above). With the right-hand rule about y, **positive pitch tilts the forward axis downward** and positive roll is the right-hand rotation about x.

**`AABB::hit` (slab test):** for each axis, compute the distances `t` where the ray enters and leaves the pair of planes (`(min - origin) * 1/direction` and `(max - origin) * 1/direction`). Keep the latest entry and earliest exit across the three axes. If entry > exit, the ray misses. The caller passes `inv = 1/direction` precomputed, because division is slow and the same ray tests many boxes.

---

## 2. `src/scene.h` and `src/scene.cpp` - the world

### Types

- **`Material`**: a name and `reflectivity` (0..1). Used later for intensity.
- **`Triangle`**: stored as vertex `v0` plus two edges `e1 = v1 - v0` and `e2 = v2 - v0`, a material index (also the class label) and an `instance` id (which object it belongs to, -1 = none). That form makes the intersection test cheap.
- **`DynObject`**: a moving object (a car) as a list of triangles plus its bounding box and a unique `id`.
- **`Hit`**: result of a trace: distance `t`, surface `normal` (always facing the ray origin), `material` (the class), `object` (-1 for static geometry, otherwise the dynamic id) and `instance` (the id of the object that was hit).

### `Triangle::intersect` (Moller-Trumbore)

Solves "where does the ray cross the triangle's plane, and is that point inside the triangle?" without computing the plane explicitly.

1. `p = cross(d, e2)`, `det = dot(e1, p)`. If `|det|` is almost zero the ray is parallel to the triangle: no hit.
2. `u` and `v` are the barycentric coordinates of the hit point. The point is inside the triangle only if `u >= 0`, `v >= 0` and `u + v <= 1`.
3. `t = dot(e2, q) / det` is the distance along the ray. It must be between `1e-4` (to avoid hitting the surface it starts on) and the current best `tmax`.

It is **double sided**: a ray from inside a box hits the inner walls. That is why the sensor must be able to ignore its own car body.

### `BVH` (bounding volume hierarchy)

Testing every ray against every triangle is far too slow for big scenes. The BVH is a binary tree of boxes: if a ray misses a node's box, it skips everything below.

**Build (`build` / `buildRec`):**

1. Start with all triangle indices in `idx_`.
2. Compute the box of the triangles and the box of their centroids.
3. If 4 or fewer triangles remain (or all centroids coincide), make a **leaf**: store `first` and `count`.
4. Otherwise pick the longest axis of the centroid box, use `nth_element` to put the median triangle in the middle (a "median split", simple and balanced), and recurse into both halves.
5. Children are stored next to each other: the left child is at index `left` and the right child at `left + 1`. Only the left index is stored.

**Query (`intersect`):** a stack-based loop (stack depth 64). Pop a node; skip if the ray misses its box within the current `tmax`; if it is a leaf, test its triangles and shrink `tmax` on every closer hit; otherwise push both children. Because `tmax` shrinks, later boxes are rejected earlier.

### `Scene`

- `addMaterial`: returns the new material index. `findMaterial(name)` looks one up by name (-1 if missing).
- `newInstance()`: returns a fresh object id. Give each thing you want to tell apart in the labels its own id (`addBox`/`addQuad` take it as the last argument).
- `addQuad`: two triangles from four corners.
- `addBox(center, size, yaw, material)`: computes 8 corners (the bits of `i` pick +/- on x, y, z), rotates them by yaw about the box centre, and emits 6 quads = 12 triangles.
- `loadOBJ`: reads `v` and `f` lines, handles `v/vt/vn` face tokens and negative indices, and fan-triangulates polygons. `o`/`g` start a new instance, `usemtl` switches to the material of that name (created on first use), and `mtllib` is read by `readMtl`, which stores the mean of `Kd` as the reflectivity.
- `buildStatic`: builds the BVH over `statics`. **Call it after adding all static triangles.**
- `addDynamic(tris, id)`: sets every triangle's instance to the id, computes the object's box, stores it. With `id < 0` a new id is allocated; the demo reserves ids once with `newInstance()` and passes them every frame so the ids stay stable. `clearDynamics()` removes all objects (the demo does this every frame).
- `trace(ray, tmax, ignoreObject, hit)`:
  1. Ask the BVH for the nearest static hit.
  2. For each dynamic object (skipping `ignoreObject`): test its bounding box first, and only then its triangles.
  3. Compute the normal from `cross(e1, e2)` and flip it if it points away from the ray, so `-dot(normal, dir)` is always the cosine of the incidence angle.

---

## 3. `src/lidar.h` and `src/lidar.cpp` - the sensor

### Types

- **`SensorModel`**: elevation angle per channel, `azimuthSteps` (firings per turn), `rateHz`, `minRange`/`maxRange`, `rangeNoiseSigma`, `dropout`. Helper `raysPerFrame() = channels * azimuthSteps`.
  - Presets `vlp16()`, `hdl32e()`, `hdl64e()` and `byName()`. Elevations come from `linearElevations(lo, hi, n)`, evenly spaced.
- **`Pose`**: position plus yaw/pitch/roll; `rotation()` returns the matrix.
- **`Point`**: `world` (true position of the hit in the world frame), `local` (the raw measurement: range times beam direction, in the sensor frame at firing time), `intensity`, noisy `range`, `time` offset within the sweep, the `sensor` id, and the ground truth `label` (class) and `instance` (object id).
- **`ScanOptions`**: `seed`, `frame`, `threads` (0 = all cores), `ignoreObject` (the car carrying the sensor), `sensorId`, and the sensor motion during the sweep: `velocity` (world frame) and `yawRateDegPerSec`.

### Random numbers (`Rng`, in `rng.h`)

A tiny splitmix64 generator (`next`), `uniform()` in [0,1), and `gauss()` using the Box-Muller transform. `mixSeed(a, b)` hashes two numbers into one seed. Since 0.3.0 both live in `rng.h` because the network model uses them too.

### `scan()` step by step

1. Get the rotation matrix. Precompute `sin`/`cos` of each channel's elevation.
2. Choose the thread count (not more than the number of azimuth steps) and give each thread a contiguous range of azimuth steps `[a0, a1)`.
3. For every azimuth step `a` (one vertical column of beams):
   - Create an `Rng` seeded from `(seed, frame, sensorId, a)`. This makes the noise **independent of how work is split across threads**, so the result is identical on 1 or 16 threads.
   - Azimuth angle `az = 2*pi*a / azimuthSteps`.
   - Firing time `tFire = period * a / azimuthSteps`. The sensor has moved since the start of the sweep, so this column of beams starts from `origin = position + velocity * tFire`, and (if there is a yaw rate) uses a rotation matrix with the yaw advanced by `yawRate * tFire`.
   - For every channel `c`:
     - Beam direction in the sensor frame: `(cos e * cos az, cos e * sin az, sin e)`.
     - Rotate into the world: `dWorld = R * dLocal`.
     - `scene.trace(ray from origin, maxRange, ignoreObject)`. No hit: skip.
     - **Noise:** `range = hit.t + sigma * gauss()`. Reject if outside `[minRange, maxRange]`.
     - **Dropout:** with probability `dropout`, lose the return.
     - **Intensity:** `reflectivity(material) * cos(incidence angle)`, clamped to 1.
     - Store `local = dLocal * range` (raw measurement), `world = origin + dWorld * range` (true position), `time = tFire`, and the ground truth `label = material` and `instance` of the triangle that was hit.
4. Join the threads and concatenate their lists **in thread order** (this also keeps the output deterministic).

Not modelled yet: other objects moving during the sweep (only the sensor moves), beam width, multiple returns, weather.

---

## 4. `src/io.h` - writing point clouds

`writePLY(path, points, useLocal)` writes a **binary little-endian PLY**: a text header, then for each point 4 floats (`x y z intensity`), 1 byte (`sensor`), 1 byte (`label`) and a 32-bit integer (`instance`). `kRawBytesPerPoint = 16` is the size used for bandwidth estimates (the 4 floats; the sensor byte is not counted). The binary form is compact and loads fast in CloudCompare.

---

## 5. `src/rng.h`, `src/v2x.h`, `src/v2x.cpp` - the V2X layer

This layer answers: *if other vehicles or roadside units share their lidar data with the ego car, over a
realistic link, how much more does the ego car know?*

### `rng.h`

`Rng` (splitmix64) and `mixSeed(a, b)`. Both the lidar noise and the network randomness use them, so the same seed
always gives the same result on any machine and any number of threads.

### Types in `v2x.h`

| Type | Meaning |
|---|---|
| `LinkModel` | bandwidth, fixed latency, jitter, per-packet loss, MTU, deadline for one sender-to-ego link |
| `PayloadModel` | bytes per point (7), per message header (64), per detection (48) |
| `Transmission` | result for one message: bytes, packets, latency, `delivered`, `onTime`, `usable()` |
| `Evidence` | `map<instance id, sorted unique keys>`: what a receiver knows about each object |
| `ObjectInfo` | an annotated object (instance id, name, class, centre) |
| `V2XConfig` | voxel size, link, payload, detection threshold and voxel, ROI, network seed |
| `FrameInput` | one frame: ego cloud, sender clouds, objects, ego position (+ optional precomputed data for sweeps) |
| `V2XResult` | detections for ego / early / late / ideal, bytes, usable messages, mean latency, fused cloud |

### Functions in `v2x.cpp`

- **`voxelDownsample(points, voxel)`:** walks the points in order and keeps a point only if its voxel
  (`voxelKey(world position)`) has not been seen yet, so one point (the first) survives per voxel. The result is
  deterministic because the input order is. `voxel <= 0` returns the input unchanged.
- **`voxelKey`:** floor(position / voxel size) on each axis, packed into 21 bits each (offset so negative
  coordinates work) in one 64-bit number.
- **`simulateTransmission(bytes, link, rng)`:** `packets = ceil(bytes / mtu)`;
  `latency = fixed + |jitter x gauss| + bytes x 8 / bandwidth`; a message arrives only if all packets do, which has
  probability `(1 - loss)^packets`, drawn with one random number instead of one per packet; `onTime` is
  `latency <= deadline`. It always consumes the same random draws, so results do not shift when settings change.
- **`buildEvidence(points, detectVoxel, tag)`:** for each point with an instance id, adds a key to that object's
  list. With `detectVoxel > 0` the key is the occupied voxel, otherwise it is unique per point (`tag` is the cloud
  number, so points of different clouds never collide). Lists are sorted and deduplicated.
- **`unionSize(lists)` (internal):** merges sorted key lists with `std::set_union` and returns the count. This is
  how two sensors that see the same surface are not counted twice.

### `evaluateFrame` step by step

1. **Objects to evaluate:** annotated objects within `roi` metres of the ego car (ego car itself excluded).
2. **Evidence:** of the ego cloud and of each sender's full cloud (computed here, or taken from the optional
   precomputed pointers in `FrameInput`, which the sweep uses to avoid redoing work).
3. **`detEgo`:** an object counts if its evidence list in the ego cloud has at least `detectMin` keys.
4. **`detIdeal`:** same, using the union of ego and all senders' full evidence. No network, no downsampling.
5. **Early fusion:** for each sender: downsample (or take the precomputed one), `bytes = header + points x
   bytesPerPoint`, `simulateTransmission` with its own random stream seeded from `(seed, frame, sender, 0)`. If
   the message is usable, the sender's downsampled evidence joins the ego's (union) and, if requested, its points
   are appended to the fused cloud. `detEarly` counts objects whose union reaches the threshold.
6. **Late fusion:** each sender decides which annotated objects *it* detects from its own full cloud, sends the
   list (`bytes = header + objects x bytesPerDetection`, random stream `(seed, frame, sender, 1)`). Usable lists
   are added to the set of objects the ego car knows. `detLate` counts evaluated objects in that set.
7. The result also reports bytes sent, how many messages were usable, and the mean early-fusion latency.

**Why late fusion can be worse than early:** it combines *decisions* (each sender must reach the threshold
alone), while early fusion combines *evidence* (partial views from several sensors can add up).

**Why downsampling at the detection voxel size is free:** keeping one point per 0.3 m voxel keeps every occupied
0.3 m voxel, so the evidence is unchanged. A coarser voxel (0.5 m or more) really loses evidence.

---

## 6. `src/dataset.h` and `src/dataset.cpp` - reading recorded frames

This module is what lets data from other tools (the Unreal plugin, later CARLA) go through the same V2X analysis.

### Types

| Type | Meaning |
|---|---|
| `FrameData` | one frame: `names`, `poses` and `clouds`, one entry per sensor (index 0 = ego/receiver), plus `objects` (the ground truth objects that can be detected, ego vehicle excluded) |
| `Dataset` | `rateHz`, `egoInstance`, `source` and the list of `FrameData` |

`FrameData` used to live in `main.cpp` with exactly three sensors; since 0.4.0 it is shared and has any number.

### `readPLY(path, defaultSensor)`

1. Reads the header line by line: `format` (binary little-endian or ASCII), `element vertex N`, and every
   `property <type> <name>`. For each property it stores its type, its size in bytes and its offset inside a binary
   record (so the record size is the sum of the sizes).
2. Finds which property is `x`, `y`, `z`, `intensity`, `sensor`, `label`, `instance` (anything else, like `red`, is
   skipped; CloudCompare's `scalar_` names are accepted too).
3. Binary: reads all `N x record size` bytes in one go, then decodes each wanted property with `memcpy` (safe for
   any alignment) and converts it to a number. ASCII: reads the numbers with `>>`.
4. Fills `Point::world`, intensity, sensor, label, instance; missing ones get defaults (instance -1).

### `loadDataset(dir, maxFrames)`

1. `dataset.txt` (optional): `rate_hz`, `ego_instance`, `coordinates`, `source`. Refuses `coordinates local`, because
   clouds in each sensor's own frame cannot be merged.
2. `poses.csv`: columns are found **by name** (`CsvHeader`), so extra or reordered columns are fine. Builds a
   `std::map` frame -> `FrameData` (sorted by frame number) and stores each sensor's name and pose at its id.
3. `gt_boxes.csv`: each row becomes an `ObjectInfo` of its frame, unless it is the ego vehicle (`ego_instance`, or the
   name `ego_car` for old folders).
4. For each frame (up to `maxFrames`): checks sensor 0 exists and ids have no gaps, reads
   `frame_NNNN_<name>.ply` for every sensor, and recomputes each point's sensor-frame position
   `local = R^T (world - position)` and its range from the pose (`Mat3::transposed()` was added to `vec.h` for this).

Errors throw `std::runtime_error` with the file name and the problem, which `main` prints.

---

## 7. `src/main.cpp` - command line and the V2X demo

- **`Args`**: a minimal parser. `--key v1 v2 ...` is stored as a list; `str()`, `num()`, `integer()` read values with defaults.
- **`makeModel`**: picks the preset (`--sensor`) and applies `--range`, `--noise`, `--dropout`.
- **`buildStaticDemo`**: creates the materials (asphalt 0.25, building 0.45, vehicle 0.60, pole 0.30) and the static world: ground quad, buildings on both sides, light poles, parked cars, and the stopped truck in the ego lane. Then it calls `buildStatic()`.
- **`carTris`**: a car as two boxes (body 4.5 x 1.8 x 1.2 m and cabin 2.4 x 1.7 x 0.5 m), rotated by the car's heading.
- **`voxelKey` / `roiVoxels`**: the coverage metric. Each point is snapped to a 0.5 m voxel and packed into a 64-bit key (21 bits per axis). The function counts distinct voxels within `--roi` metres (horizontal distance) of the ego car.
- **`runDemo`**, per frame:
  1. Compute the poses: ego moves +x, the oncoming car moves -x, the RSU is fixed.
  2. Clear the dynamic objects and add the two cars and the RSU pole.
  3. Scan with three sensors, each ignoring its own carrier (`ignoreObject`).
  4. Merge the three point lists (already in the world frame).
  5. Write the per-sensor and merged PLY files, `poses.csv` rows and `stats.csv` rows (points, raw bytes, Mbit/s, voxels).
  6. Print the ego-alone versus merged coverage.
- **Ground truth outputs (0.2.0):** `Annotation` holds the 3D box and name of an object. Static ones (parked cars, truck) are created in `buildStaticDemo`, the two cars are added every frame. For each frame `runDemo` writes `gt_boxes.csv` and counts the points per `instance` for each source in `visibility.csv`. `applyNaiveWorld` implements `--distort`: it replaces each point's `world` by `startRotation * local + startPosition`, which is what a pipeline without motion compensation would do.
- **0.3.0 structure:** the old `runDemo` was split. `generateDemo` does everything described above (scan, ground truth
  files, PLY files) and keeps every frame's clouds and annotations in memory (`FrameData`). Then either `runV2X`
  (one setting: calls `evaluateFrame` for each frame, writes `v2x.csv` and the fused PLY files) or `runSweep` (the grid)
  runs on the stored frames. `makeV2X` turns the command line into a `V2XConfig`, `buildObjects` turns the
  annotations into `ObjectInfo` (ego car excluded).
- **0.4.0 structure:** `generateDemo` fills a `Dataset` (see section 6) instead of a private array, and also writes
  `dataset.txt`. `frameInput(fd)` turns a `FrameData` into the `FrameInput` of the V2X layer: sensor 0 is the ego,
  every other sensor becomes a sender, so `runV2X` and `runSweep` work for any number of senders. `runInput`
  (`--input`) calls `loadDataset`, prints a summary, writes `run_info.txt` and then runs `runV2X` or `runSweep`
  exactly as the demo does. Frames per second come from the dataset (`ds.rateHz`) for the Mbit/s figures.
- **`runSweep`:** precomputes the evidence of the full clouds once, then for each voxel size downsamples all sender
  clouds and their evidence once, and for each bandwidth and each of `--runs` network seeds calls `evaluateFrame`
  on every frame. It averages recall over frames that contain at least one object and over the runs, and writes
  `sweep.csv`. The lidar scan is not repeated.
- **`runObj`**: loads an OBJ, places one sensor (`--pos`, `--yaw`), writes `scan.ply`.
- **`main`**: with no arguments, prints usage. `--obj` runs `runObj`, `--input` runs `runInput`, anything else runs the demo.

---

## 8. `tests/test_basic.cpp`

A tiny `CHECK` macro (no framework). It tests:

1. Analytic range to a flat ground plane: height 2 m, beam at -10 degrees must give `2 / sin(10 deg)` metres.
2. BVH versus brute force on 2000 random triangles and 5000 random rays (any mismatch fails).
3. The same scan with 1 and 4 threads produces identical points.
4. `ignoreObject` removes self-occlusion (nearest range with and without the sensor's own box).
5. The VLP-16 has 16 x 1800 rays per frame.
6. Ground truth: a trace and a scan report the right instance and class.
7. Sensor motion: a 10 m/s sensor sees a wall 30 m away about 1 m closer at the end of a sweep.
8. OBJ loading: materials from `usemtl`/`mtllib`, new instances from `o`.
9. `voxelDownsample`: first point per voxel is kept; voxel 0 keeps everything.
10. Link model: exact latency and packet count for a known message, loss 1 never delivers, deadline decides usability.
11. Fusion: an object seen by a sender but barely by the ego car is detected with a good link, not with a dead one; payload and fused-cloud sizes; same seed gives the same network outcome.
12. Evidence: 50 points in one voxel count once; two partial views reach the threshold together (early fusion) but not separately (late fusion).
13. PLY reader: writes a file with `writePLY` and reads it back bit for bit; reads a hand-written ASCII PLY with an extra `red` property and no `instance`.
14. Dataset: writes a tiny dataset (2 sensors, ego rotated 90 degrees, one object plus the ego vehicle) into the temp folder and checks what `loadDataset` returns, including the recovered sensor-frame position, and that `coordinates local` is refused.

---

## 9. `CMakeLists.txt`

- `lidarcore`: static library from `scene.cpp`, `lidar.cpp`, `v2x.cpp` and `dataset.cpp`.
- `lidarsim`: the executable (`main.cpp`) linked to `lidarcore`.
- `test_basic`: the tests, also linked to `lidarcore`.
- No optimisation flag is forced; the build type decides (use Release for experiments).

---

## 10. `tools/plot_results.py`

A standalone Python script (only `matplotlib` needed). `read_csv` turns each CSV row into a dict of numbers.
`plot_sweep` groups `sweep.csv` rows by voxel size and draws one line per voxel size (fixed colour order plus a
different marker shape each, so the figures also work in black-and-white print), with ego / late / ideal as grey
reference lines labelled at the right edge (they do not depend on the voxel size). It also draws the on-time share and
one recall-vs-data-rate point per voxel size at the highest bandwidth. `plot_frames` draws `v2x.csv` over time.
`save` writes each figure as PNG (viewing) and PDF (LaTeX papers).

---

## 11. How to extend it

**Add a sensor preset:** in `lidar.cpp` add a function like `hdl64e()` with your elevations, steps, range and noise; add its name to `byName()`; add the declaration in `lidar.h`; list it in the `--sensor` help text.

**Add or change a scenario:** edit `buildStaticDemo` (static things) or `runDemo` (moving things and sensor poses). For a new scenario, copy `runDemo` into a new function and add a branch in `main`.

**Add a material:** `scene.addMaterial("grass", 0.2f)` returns the index to pass into `addBox` or `loadOBJ`.

**Add a new sensor to the demo:** add another `Pose`, another entry in the `ignore[]` and `cloud[]` arrays, and extend the merge and the CSV rows.

**Typical next changes (see the roadmap in `DOCS.md`):** a more realistic detector instead of the evidence proxy (replace the `unionSize(...) >= need` checks in `evaluateFrame`), intermediate (feature) fusion, retransmission or a channel-sharing model in `simulateTransmission`, localisation and clock errors, moving targets during a sweep, a two-level BVH for large moving meshes.

**Add a new fusion method:** write another block in `evaluateFrame` next to the early and late ones, add its detection count to `V2XResult`, then add the column to `v2x.csv` and `sweep.csv` in `main.cpp`.

**Add another sender to the demo:** add its name, pose and scan in `generateDemo` (`fd.names`, `fd.poses`, `fd.clouds`). The V2X runners pick up every sensor after index 0 automatically. In Unreal, just add another LidarSim Sensor with the next id.

**Bring in data from another tool:** write the dataset folder files (section "Dataset format" in `DOCS.md`) and run `lidarsim --input`. Nothing in C++ needs to change.
