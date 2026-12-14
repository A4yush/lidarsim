# lidarsim

A small, deterministic C++17 lidar simulator for V2X (cooperative perception) research.
It ray-casts a triangle scene with a BVH, models spinning multi-beam sensors (VLP-16 / HDL-32E / HDL-64E style)
with range noise, dropout and intensity, and writes PLY point clouds. A built-in scenario places an ego car,
an oncoming car and a roadside unit around a stopped truck and measures what cooperation adds.

![Merged V2X point cloud, top view](docs/demo_topview.png)

- No dependencies (CMake + a C++17 compiler)
- Multithreaded; output is bit-identical for any thread count
- Ground truth: per-point class and object id, 3D boxes, and per-object visibility counts
- Sensor motion during the sweep (motion distortion)
- V2X layer: downsampling, link model (bandwidth, latency, loss), early and late fusion, detection recall, bandwidth sweep
- Tests: analytic ground range, BVH vs brute force, determinism

```
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/test_basic
./build/lidarsim --demo v2x
```

Full documentation, sensor parameters, limitations and roadmap: [DOCS.md](DOCS.md).

Status: v0.3.0, early research code. Sensor tables for the HDL models are approximate and the simulator is not yet
validated against real lidar data.
