# lidarsim - Code Guide

How every file works, in the order that is easiest to read. Matches **version 0.2.0**. Update this file whenever the code changes (see the changelog in `DOCS.md`).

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
   list of Points  ---> writePLY()  (and, for V2X, merge the lists of several sensors)
```

Data flow between files:

```
vec.h  <--  scene.h/.cpp  <--  lidar.h/.cpp  <--  main.cpp
                                    ^                 |
                                io.h (PLY output) ----+
tests/test_basic.cpp uses scene + lidar
```

**Recommended reading order:** `vec.h` -> `scene.h` -> `scene.cpp` -> `lidar.h` -> `lidar.cpp` -> `io.h` -> `main.cpp` -> `tests/test_basic.cpp`.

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

### Random numbers (`Rng`, anonymous namespace)

A tiny splitmix64 generator (`next`), `uniform()` in [0,1), and `gauss()` using the Box-Muller transform. `mix(a, b)` hashes two numbers into one seed.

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

## 5. `src/main.cpp` - command line and the V2X demo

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
- **`runObj`**: loads an OBJ, places one sensor (`--pos`, `--yaw`), writes `scan.ply`.
- **`main`**: with no arguments, prints usage. If `--obj` is present, runs `runObj`; otherwise any other arguments run the demo.

---

## 6. `tests/test_basic.cpp`

A tiny `CHECK` macro (no framework). It tests:

1. Analytic range to a flat ground plane: height 2 m, beam at -10 degrees must give `2 / sin(10 deg)` metres.
2. BVH versus brute force on 2000 random triangles and 5000 random rays (any mismatch fails).
3. The same scan with 1 and 4 threads produces identical points.
4. `ignoreObject` removes self-occlusion (nearest range with and without the sensor's own box).
5. The VLP-16 has 16 x 1800 rays per frame.
6. Ground truth: a trace and a scan report the right instance and class.
7. Sensor motion: a 10 m/s sensor sees a wall 30 m away about 1 m closer at the end of a sweep.
8. OBJ loading: materials from `usemtl`/`mtllib`, new instances from `o`.

---

## 7. `CMakeLists.txt`

- `lidarcore`: static library from `scene.cpp` and `lidar.cpp`.
- `lidarsim`: the executable (`main.cpp`) linked to `lidarcore`.
- `test_basic`: the tests, also linked to `lidarcore`.
- No optimisation flag is forced; the build type decides (use Release for experiments).

---

## 8. How to extend it

**Add a sensor preset:** in `lidar.cpp` add a function like `hdl64e()` with your elevations, steps, range and noise; add its name to `byName()`; add the declaration in `lidar.h`; list it in the `--sensor` help text.

**Add or change a scenario:** edit `buildStaticDemo` (static things) or `runDemo` (moving things and sensor poses). For a new scenario, copy `runDemo` into a new function and add a branch in `main`.

**Add a material:** `scene.addMaterial("grass", 0.2f)` returns the index to pass into `addBox` or `loadOBJ`.

**Add a new sensor to the demo:** add another `Pose`, another entry in the `ignore[]` and `cloud[]` arrays, and extend the merge and the CSV rows.

**Typical next changes (see the roadmap in `DOCS.md`):** moving targets during a sweep (give dynamic objects a velocity and move them per azimuth step), a two-level BVH for large moving meshes, a V2X layer (compression, latency, loss, fusion).
