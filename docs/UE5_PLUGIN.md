# LidarSim - Unreal Engine 5 plugin

Matches **lidarsim 0.4.0**. The plugin lives in `ue5/LidarSim/`. It puts lidarsim's sensor model inside Unreal Engine 5,
so you can build realistic 3D scenes (city blocks, blind intersections, traffic) and record them. The recordings
are written in the **lidarsim dataset format**, so the V2X analysis you already have runs on them unchanged:

```
Unreal Engine 5 level  --(LidarSim plugin records)-->  dataset folder  --(lidarsim --input)-->  v2x.csv / sweep.csv  --(plot_results.py)-->  figures
```

> **Status:** written for Unreal Engine 5.3 to 5.6 but **not yet compiled** by the author (the plugin was written
> without access to Unreal). Expect the first build to possibly need small fixes; if it fails, copy the first
> error from the Output window (or `Saved/Logs`) and fix it before anything else.

---

## 1. What is in the plugin

| Piece | What it is | Where you find it in the editor |
|---|---|---|
| **LidarSim Sensor** (component) | a spinning lidar (VLP-16 / HDL-32E / HDL-64E / custom). Attach it to any actor. | Details panel -> **Add** -> "LidarSim Sensor" |
| **LidarSim Recorder** (actor) | scans all sensors every frame and writes the dataset folder | Place Actors panel -> search "LidarSim Recorder" |
| **LidarSim Mover** (component) | moves its actor straight ahead at constant speed; for test scenes without vehicle physics | Details panel -> **Add** -> "LidarSim Mover" |
| **Actor tags** | mark ground-truth objects and give them a class | Details panel -> Actor -> **Tags** |

Actor tags (type them exactly; one tag per line):

| Tag | Meaning |
|---|---|
| `LidarSimObject` | this actor is a ground-truth object: it gets an object id and a 3D box in `gt_boxes.csv`, and recall is measured on it |
| `class:car` | class name (`car`, `truck`, `pedestrian`, `cyclist`, ...). Default `object` for tagged actors, `static` for everything else |
| `refl:0.6` | reflectivity 0..1 for the intensity (default: the sensor's *Default Reflectivity*, 0.5) |
| `name:truck_1` | the name written to `gt_boxes.csv` (default: the actor's name in the Outliner) |

Tag **every vehicle, including the ego car**, with `LidarSimObject`. The recorder finds the ego car (the actor that
carries sensor 0) and excludes it from the objects to detect, but other sensors can still see it.

---

## 2. Install (once per project)

The plugin is C++, so your project must be a **C++ project**. If it is a Blueprint-only project, open it and use
**Tools -> New C++ Class -> None -> Create Class** once; Unreal converts it to a C++ project.

1. Close the Unreal Editor.
2. Copy the folder `lidarsim/ue5/LidarSim` into your project as `<YourProject>/Plugins/LidarSim`
   (create the `Plugins` folder if it does not exist). You should now have
   `<YourProject>/Plugins/LidarSim/LidarSim.uplugin`.
3. Right-click `<YourProject>.uproject` -> **Generate Visual Studio project files**
   (on Windows 11 it can be under *Show more options*).
4. Double-click `<YourProject>.uproject`. When it asks *"The following modules are missing or built with a different
   engine version... Would you like to rebuild them now?"* answer **Yes**. The first build takes a few minutes.
   - If it says the build failed, open `<YourProject>.sln` in Visual Studio 2022, pick **Development Editor** and
     **Win64**, then **Build -> Build Solution**. The *Error List* shows what went wrong.
5. In the editor: **Edit -> Plugins**, search "LidarSim", make sure it is ticked. Restart if asked.

You need Visual Studio 2022 with the **Game development with C++** workload (you already have this for your other
UE5 C++ projects).

---

## 3. First scene: a blind T-junction (about 20 minutes)

The idea: the ego car drives towards a junction. A car comes from the side street, hidden behind a building. A
roadside unit (RSU) on the corner can see it. Does sharing the RSU's data let the ego car detect it in time?

All sizes below are in **metres**; Unreal shows centimetres, so 4.5 m = 450 cm. A basic **Cube** is 1 m, so its
*Scale* equals its size in metres.

1. **New level:** File -> New Level -> **Basic**. Select the *Floor* and set Scale to (20, 20, 1) so it is 100 m.
2. **Buildings** (they create the occlusion): Place Actors -> Shapes -> **Cube**. Make four, Scale (30, 30, 12),
   one in each corner around the junction, leaving roads about 10 m wide between them.
3. **Ego car:** a Cube with Scale (4.5, 1.8, 1.5), about 40 m before the junction, Z = 75 cm (half its height),
   facing the junction (its red X arrow points along the road).
   - Details -> Transform -> **Mobility: Movable**.
   - Details -> Actor -> **Tags**: add `LidarSimObject`, `class:car`, `name:ego_car`.
   - **Add -> LidarSim Sensor.** Relative location (0, 0, 70). *Sensor Name* `ego`, *Sensor Id* `0`.
   - **Add -> LidarSim Mover.** *Speed* 8 m/s.

   > The cube is scaled by 1.5 in Z, and a child's offset is scaled with it, so 70 becomes 105 cm above the cube's
   > centre: the sensor sits at about 1.8 m, just above the roof. The car's own body never blocks its lidar (the
   > traces ignore the actor carrying the sensor), so a sensor slightly inside the cube still works.
4. **Hidden car:** another car-sized Cube in the side street, behind a building, facing the junction. Mobility Movable,
   tags `LidarSimObject`, `class:car`, `name:hidden_car`, **LidarSim Mover** 6 m/s. No sensor.
5. **RSU:** a **Cylinder** with Scale (0.3, 0.3, 5.5) on the junction corner. **LidarSim Sensor** at its top
   (*Sensor Name* `rsu`, *Sensor Id* `1`). A pole that does not move can stay Static.
6. **Pedestrian (optional):** a Cylinder with Scale (0.5, 0.5, 1.8), tags `LidarSimObject`, `class:pedestrian`,
   **LidarSim Mover** 1.4 m/s with *Start Delay* 3 s, so it steps out later.
7. **Recorder:** Place Actors -> search **LidarSim Recorder** -> drag it anywhere. Defaults: 10 Hz, 200 frames, fixed
   time step, records as soon as you press Play.
8. **Check the beams:** select the ego car's sensor and tick *Draw Debug Points*. Press **Play**. You should see
   coloured dots on the walls (red = points on tagged objects). Untick it afterwards (drawing is slow).
9. **Record:** press **Play** and wait until the Output Log (Window -> Output Log) says
   `LidarSim: recorded 200 frames to ...`. The folder is `<YourProject>/Saved/LidarSim/<date_time>/`.

Sensor ids must be `0, 1, 2, ...` without gaps; `0` is always the receiver (ego car). For a second connected car, add
another sensor with *Sensor Id* `2` and a different *Sensor Name*.

---

## 4. Analyse the recording

In the lidarsim folder (or wherever `lidarsim.exe` is):

```
lidarsim --input "D:\MyProject\Saved\LidarSim\20261214_180000" --out out_ue
lidarsim --input "D:\MyProject\Saved\LidarSim\20261214_180000" --sweep --detect-min 30 --out out_ue_sweep
python tools/plot_results.py out_ue_sweep
```

Open `frame_0100_ego.ply`, `frame_0100_rsu.ply` and `out_ue/frame_0100_fused.ply` in CloudCompare (set RGB to *None*
and colour by the `instance` or `sensor` scalar field) to see what each sensor saw.

---

## 5. Settings reference

**LidarSim Sensor**

| Setting | Default | Meaning |
|---|---|---|
| Sensor Name | `ego` | used in file names: `frame_0000_<name>.ply`. Letters, digits, `_` only |
| Sensor Id | 0 | 0 = receiver (ego car); senders 1, 2, 3, ... |
| Preset | VLP-16 | VLP16, HDL32E, HDL64E or Custom (same tables as lidarsim) |
| Channels, Lower/Upper Fov, Azimuth Steps | 16, -15, 15, 1800 | Custom preset only |
| Min / Max Range | 0.5 / 100 m | |
| Range Noise Sigma | 0.03 m | Gaussian noise on each range |
| Dropout | 0.01 | probability a return is lost |
| Default Reflectivity | 0.5 | for actors without a `refl:` tag |
| Seed | 1 | noise and dropout seed |
| Trace Channel | Visibility | collision channel the beams use. Objects must **block** it (most presets do; *NoCollision* actors are invisible to the lidar) |
| Trace Complex | on | hit the real triangles rather than simplified collision boxes |
| Parallel Traces | on | use all CPU cores. Turn off if a crash ever points into a scan |
| Draw Debug Points | off | show the points in the viewport |

**LidarSim Recorder**

| Setting | Default | Meaning |
|---|---|---|
| Output Folder | empty | empty = `<Project>/Saved/LidarSim/<date_time>` |
| Frame Rate Hz | 10 | frames per second in the dataset |
| Fixed Time Step | on | every game frame advances exactly 1/10 s while recording, so the result does not depend on your PC's speed |
| Record On Begin Play | on | start when you press Play (otherwise call *Start Recording* from Blueprint) |
| Warmup Frames | 5 | frames skipped at the start |
| Max Frames | 200 | stop after this many (0 = until you stop Play) |
| Sensors | empty | empty = every LidarSim Sensor in the level |

---

## 6. How the code works

```
ue5/LidarSim/
  LidarSim.uplugin                    plugin description (name, version, one Runtime module)
  Source/LidarSim/LidarSim.Build.cs   module build rules: depends on Core, CoreUObject, Engine
  Public/LidarSimCore.h               conversions, point record, random numbers, tag registry (plain C++)
  Public/LidarSimSensorComponent.h    the sensor component (settings + Scan)
  Public/LidarSimRecorder.h           the recorder actor
  Public/LidarSimMoverComponent.h     constant-speed mover
  Private/*.cpp                       the implementations
```

**Reading order:** `LidarSimCore.h` -> `LidarSimSensorComponent` -> `LidarSimRecorder` -> `LidarSimMoverComponent`.

### `LidarSimCore.h`

- **Coordinates.** Unreal uses centimetres and a *left-handed* frame with **Y to the right**; lidarsim uses metres and
  a right-handed frame with **y to the left**. `ToLidarSimPosition` turns `(X, Y, Z)` cm into `(X, -Y, Z) / 100` m.
  `ToLidarSimDirection` does the same without the /100.
- **`ToLidarSimPose`** converts a transform into lidarsim's yaw/pitch/roll *through the axis vectors*: forward F,
  left L (= minus Unreal's right axis) and up U, all converted. Then yaw = atan2(F.y, F.x), pitch = -asin(F.z)
  (lidarsim: positive pitch = nose down), roll = atan2(L.z, U.z). Going through vectors avoids every Euler-angle sign
  trap between the two engines.
- **`FPoint`**: what one lidar return becomes in the file: world position (m, lidarsim frame), intensity, sensor id,
  class label, object id.
- **`FRng` / `MixSeed`**: the same splitmix64 generator as `src/rng.h`, so noise and dropout come from a seed.
- **`FRegistry`**: turns a hit actor into (class label, object id). Classes come from `class:` tags (index 0 is
  always `static`); object ids are handed out 1, 2, 3, ... to actors tagged `LidarSimObject`. It uses a `TMap` keyed by
  a weak pointer, so it is used only on the game thread.

### `ULidarSimSensorComponent::Scan(Frame, Registry)`

1. Resolve the beam elevations from the preset (`GetElevationsDeg`, same linear tables as lidarsim) and the azimuth
   steps (1800 or 2000).
2. Take the component's world transform (origin + rotation). The owner actor is ignored by the traces, so the car
   body does not block its own lidar.
3. For every azimuth step `A` (in parallel with `ParallelFor`) and every channel `C`:
   - beam direction in the sensor frame: `(cos E cos A, cos E sin A, sin E)` in lidarsim axes, written as
     `(cos E cos A, -cos E sin A, sin E)` in Unreal axes, then rotated into the world;
   - `LineTraceSingleByChannel` from the origin to `MaxRange`;
   - on a hit: range = hit distance + Gaussian noise; drop it if outside [MinRange, MaxRange] or by `Dropout`;
     the point is origin + direction x noisy range (exactly what `src/lidar.cpp` does); keep cos(incidence) and the
     hit actor.
   Each ray writes into its own slot of an array, and the random stream depends only on (seed, frame, sensor,
   azimuth step), so the result is the same however the work is split across threads.
4. Back on the game thread, walk the slots in order, look up each hit actor once in the registry (class, id,
   reflectivity), set intensity = min(1, reflectivity x cos(incidence)), and store the `FPoint`. Optionally draw it.

All rays of one scan are fired at the same instant: there is **no motion distortion** inside a sweep (lidarsim's
`--distort` has no counterpart here yet).

### `ALidarSimRecorder`

- **`StartRecording`** (at Begin Play): collects the sensors (or uses the list you gave), sorts them by *Sensor Id* and
  checks the ids are 0..N-1; creates the folder; registers every `LidarSimObject` actor so ids are fixed from the start;
  finds the ego car's id; writes `dataset.txt` and the CSV headers; switches the engine to a fixed time step
  (`FApp::SetUseFixedTimeStep`) and remembers the old setting.
- **`Tick`** runs in `TG_PostUpdateWork` (after physics and animation, so poses are final). After the warm-up it calls
  `RecordFrame` once per frame (or once per 1/FrameRate of game time without a fixed step), and stops at *Max Frames*.
- **`RecordFrame`**: for each sensor: `Scan`, write `frame_NNNN_<name>.ply`, add a `poses.csv` row (converted pose).
  Then one `gt_boxes.csv` row per tagged actor: `CalculateComponentsBoundingBoxInLocalSpace` gives the box in the actor's
  own axes, so the box follows the actor's heading; centre and size are converted to metres, yaw to lidarsim's sign.
- **`WritePly`**: builds the file in memory: the same ASCII header and the same 22-byte binary record as lidarsim's
  `writePLY` (x, y, z, intensity as float32; sensor and label as uint8; instance as int32), then saves it in one call.
- **`StopRecording`** (at *Max Frames* or End Play): restores the time-step setting and writes `classes.csv`.

### `ULidarSimMoverComponent`

Every tick (before physics, so before the recorder scans): after *Start Delay*, move the owner along its forward
arrow by speed x delta time, until *Stop After Meters*. With the recorder's fixed time step that is exactly
speed / 10 metres per recorded frame.

---

## 7. Known limitations of the plugin

- Not yet compiled by the author (see the status note at the top).
- All beams fire at one instant (no motion distortion); no beam divergence, multi-return or weather.
- Reflectivity comes from tags, not from materials or textures.
- Boxes are the bounds of all the actor's components; for skeletal meshes (animated people) the box can be a bit loose.
- Sensors that are not recorded still cost nothing (they only scan when the recorder or Blueprint asks them).
- Performance: each VLP-16 scan is 28,800 line traces. Three sensors at 10 Hz are fine on a modern CPU; HDL-64E
  (128,000 traces per scan) on several cars will slow the editor, but the fixed time step keeps the data correct.
