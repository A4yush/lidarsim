// lidarsim - command line front end.
//   lidarsim --demo v2x [options]       built-in cooperative perception scenario (ego + oncoming car + RSU)
//   lidarsim --obj scene.obj [options]  single scan of an OBJ scene
// See DOCS.md for all options.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <unordered_set>

#include "io.h"
#include "lidar.h"
#include "scene.h"

using namespace lidarsim;
namespace fs = std::filesystem;

// ---------------------------------------------------------------- tiny CLI parser
struct Args {
    std::map<std::string, std::vector<std::string>> kv;
    explicit Args(int argc, char** argv) {
        for (int i = 1; i < argc;) {
            std::string a = argv[i++];
            if (a.rfind("--", 0) != 0) continue;
            std::vector<std::string> vals;
            while (i < argc && std::string(argv[i]).rfind("--", 0) != 0) vals.push_back(argv[i++]);
            kv[a.substr(2)] = vals;
        }
    }
    bool has(const std::string& k) const { return kv.count(k) > 0; }
    std::string str(const std::string& k, const std::string& d) const {
        auto it = kv.find(k);
        return (it != kv.end() && !it->second.empty()) ? it->second[0] : d;
    }
    float num(const std::string& k, float d) const {
        auto it = kv.find(k);
        return (it != kv.end() && !it->second.empty()) ? std::strtof(it->second[0].c_str(), nullptr) : d;
    }
    int integer(const std::string& k, int d) const { return static_cast<int>(num(k, static_cast<float>(d))); }
};

static void usage() {
    std::puts(
        "lidarsim 0.1.0\n"
        "  --demo v2x | --obj file.obj [--pos x y z] [--yaw deg]\n"
        "  --sensor vlp16|hdl32e|hdl64e   --range m   --noise m   --dropout p\n"
        "  --frames N   --speed m/s   --seed S   --threads T   --roi m   --out dir   --local\n");
}

static SensorModel makeModel(const Args& a) {
    SensorModel m = SensorModel::vlp16();
    std::string name = a.str("sensor", "vlp16");
    if (!SensorModel::byName(name, m)) {
        std::fprintf(stderr, "unknown sensor '%s'\n", name.c_str());
        std::exit(2);
    }
    if (a.has("range")) m.maxRange = a.num("range", m.maxRange);
    if (a.has("noise")) m.rangeNoiseSigma = a.num("noise", m.rangeNoiseSigma);
    if (a.has("dropout")) m.dropout = a.num("dropout", m.dropout);
    return m;
}

// ---------------------------------------------------------------- V2X demo scene
namespace {

struct DemoMaterials { int ground, building, vehicle, pole; };

DemoMaterials buildStaticDemo(Scene& s) {
    DemoMaterials m;
    m.ground = s.addMaterial("asphalt", 0.25f);
    m.building = s.addMaterial("building", 0.45f);
    m.vehicle = s.addMaterial("vehicle", 0.60f);
    m.pole = s.addMaterial("pole", 0.30f);

    Scene::addQuad(s.statics, {-160, -80, 0}, {160, -80, 0}, {160, 80, 0}, {-160, 80, 0}, m.ground);
    // Buildings on both sides of a 2-lane road (road centre line is y = 0).
    for (int x = -120; x <= 120; x += 24) {
        float h = 8.0f + static_cast<float>((std::abs(x) * 37) % 17);
        Scene::addBox(s.statics, {static_cast<float>(x), 17, h / 2}, {20, 12, h}, 0, m.building);
        Scene::addBox(s.statics, {static_cast<float>(x) + 6, -17, (h - 2) / 2}, {20, 12, h - 2}, 0, m.building);
    }
    // Light poles.
    for (int x = -100; x <= 100; x += 25) {
        Scene::addBox(s.statics, {static_cast<float>(x), 8, 3}, {0.3f, 0.3f, 6}, 0, m.pole);
        Scene::addBox(s.statics, {static_cast<float>(x), -8, 3}, {0.3f, 0.3f, 6}, 0, m.pole);
    }
    // Parked cars along both kerbs.
    for (int i = -9; i <= 9; ++i) {
        if ((i * 7) % 3 == 0) continue;
        float x = i * 9.5f, y = (i % 2 == 0) ? 6.0f : -6.0f;
        Scene::addBox(s.statics, {x, y, 0.6f}, {4.5f, 1.8f, 1.2f}, 0, m.vehicle);
        Scene::addBox(s.statics, {x - 0.3f, y, 1.45f}, {2.4f, 1.7f, 0.5f}, 0, m.vehicle);
    }
    // A stopped truck in the ego lane: it hides the road ahead from the ego vehicle.
    Scene::addBox(s.statics, {0, -3.5f, 1.7f}, {9, 2.5f, 3.4f}, 0, m.vehicle);
    s.buildStatic();
    return m;
}

std::vector<Triangle> carTris(Vec3 pos, float yawDeg, int material) {
    std::vector<Triangle> t;
    Scene::addBox(t, {pos.x, pos.y, 0.6f}, {4.5f, 1.8f, 1.2f}, yawDeg, material);
    float c = std::cos(deg2rad(yawDeg)), s = std::sin(deg2rad(yawDeg));
    Scene::addBox(t, {pos.x - 0.3f * c, pos.y - 0.3f * s, 1.45f}, {2.4f, 1.7f, 0.5f}, yawDeg, material);
    return t;
}

uint64_t voxelKey(Vec3 p, float size) {
    auto q = [&](float v) { return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v / size)) + (1 << 20)) & 0x1FFFFF; };
    return (q(p.x) << 42) | (q(p.y) << 21) | q(p.z);
}

size_t roiVoxels(const std::vector<const std::vector<Point>*>& clouds, Vec3 centre, float roi, float vox) {
    std::unordered_set<uint64_t> set;
    for (auto* c : clouds)
        for (const Point& p : *c) {
            float dx = p.world.x - centre.x, dy = p.world.y - centre.y;
            if (dx * dx + dy * dy <= roi * roi) set.insert(voxelKey(p.world, vox));
        }
    return set.size();
}

}  // namespace

static int runDemo(const Args& a) {
    SensorModel model = makeModel(a);
    const int frames = a.integer("frames", 20);
    const float speed = a.num("speed", 8.0f);
    const float roi = a.num("roi", 60.0f);
    const float vox = 0.5f;
    const bool local = a.has("local");
    ScanOptions opt;
    opt.seed = static_cast<uint64_t>(a.integer("seed", 1));
    opt.threads = a.integer("threads", 0);
    fs::path out = a.str("out", "out");
    fs::create_directories(out);

    Scene scene;
    DemoMaterials mat = buildStaticDemo(scene);

    FILE* stats = std::fopen((out / "stats.csv").string().c_str(), "w");
    FILE* poses = std::fopen((out / "poses.csv").string().c_str(), "w");
    if (!stats || !poses) { std::fprintf(stderr, "cannot write to %s\n", out.string().c_str()); return 1; }
    std::fprintf(stats, "frame,time_s,source,points,bytes,mbps,roi_voxels\n");
    std::fprintf(poses, "frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg\n");

    const float dt = 1.0f / model.rateHz;
    const char* names[3] = {"ego", "v2", "rsu"};
    double totalRays = 0, totalScanSec = 0;

    for (int f = 0; f < frames; ++f) {
        float t = f * dt;
        Pose ego{{-40.0f + speed * t, -3.5f, 1.9f}, 0, 0, 0};
        Pose v2{{60.0f - speed * t, 3.5f, 1.9f}, 180, 0, 0};
        Pose rsu{{10.0f, 7.5f, 5.5f}, 0, 0, 0};

        scene.clearDynamics();
        int egoObj = scene.addDynamic(carTris({ego.position.x, ego.position.y, 0}, ego.yawDeg, mat.vehicle));
        int v2Obj = scene.addDynamic(carTris({v2.position.x, v2.position.y, 0}, v2.yawDeg, mat.vehicle));
        // RSU pole (static, but added here so it is part of the same dynamic list; no ignore id)
        std::vector<Triangle> pole;
        Scene::addBox(pole, {rsu.position.x, rsu.position.y, 2.75f}, {0.3f, 0.3f, 5.5f}, 0, mat.pole);
        int rsuObj = scene.addDynamic(std::move(pole));

        Pose sensorPoses[3] = {ego, v2, rsu};
        int ignore[3] = {egoObj, v2Obj, rsuObj};
        std::vector<Point> cloud[3];

        auto t0 = std::chrono::steady_clock::now();
        for (int s = 0; s < 3; ++s) {
            opt.frame = f;
            opt.sensorId = s;
            opt.ignoreObject = ignore[s];
            cloud[s] = scan(scene, model, sensorPoses[s], opt);
        }
        auto t1 = std::chrono::steady_clock::now();
        totalScanSec += std::chrono::duration<double>(t1 - t0).count();
        totalRays += 3.0 * model.raysPerFrame();

        // Merge into the world frame (what a cooperative receiver would hold after fusion).
        std::vector<Point> merged;
        for (int s = 0; s < 3; ++s) merged.insert(merged.end(), cloud[s].begin(), cloud[s].end());

        char fn[64];
        for (int s = 0; s < 3; ++s) {
            std::snprintf(fn, sizeof fn, "frame_%04d_%s.ply", f, names[s]);
            writePLY((out / fn).string(), cloud[s], local);
            const Pose& p = sensorPoses[s];
            std::fprintf(poses, "%d,%d,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n", f, s, names[s], p.position.x,
                         p.position.y, p.position.z, p.yawDeg, p.pitchDeg, p.rollDeg);
        }
        std::snprintf(fn, sizeof fn, "frame_%04d_merged.ply", f);
        writePLY((out / fn).string(), merged, false);

        Vec3 centre = ego.position;
        auto row = [&](const char* src, size_t n, size_t vx) {
            size_t bytes = n * kRawBytesPerPoint;
            double mbps = bytes * 8.0 * model.rateHz / 1e6;
            std::fprintf(stats, "%d,%.3f,%s,%zu,%zu,%.3f,%zu\n", f, t, src, n, bytes, mbps, vx);
        };
        for (int s = 0; s < 3; ++s) row(names[s], cloud[s].size(), roiVoxels({&cloud[s]}, centre, roi, vox));
        size_t egoVox = roiVoxels({&cloud[0]}, centre, roi, vox);
        size_t mergedVox = roiVoxels({&cloud[0], &cloud[1], &cloud[2]}, centre, roi, vox);
        row("merged", merged.size(), mergedVox);

        std::printf("frame %3d  ego %6zu pts  v2 %6zu  rsu %6zu  | ROI voxels ego %zu -> merged %zu (%+.1f%%)\n", f,
                    cloud[0].size(), cloud[1].size(), cloud[2].size(), egoVox, mergedVox,
                    100.0 * (static_cast<double>(mergedVox) / std::max<size_t>(egoVox, 1) - 1.0));
    }
    std::fclose(stats);
    std::fclose(poses);
    std::printf("\nsensor: %s (%d rays/frame)  scan time %.2f s  = %.2f M rays/s\nwrote %s\n", model.name.c_str(),
                model.raysPerFrame(), totalScanSec, totalRays / totalScanSec / 1e6, out.string().c_str());
    return 0;
}

static int runObj(const Args& a) {
    SensorModel model = makeModel(a);
    Scene scene;
    int m = scene.addMaterial("obj", 0.5f);
    size_t n = scene.loadOBJ(a.str("obj", ""), m);
    scene.buildStatic();
    Pose pose;
    auto it = a.kv.find("pos");
    if (it != a.kv.end() && it->second.size() == 3)
        pose.position = {std::strtof(it->second[0].c_str(), nullptr), std::strtof(it->second[1].c_str(), nullptr),
                         std::strtof(it->second[2].c_str(), nullptr)};
    pose.yawDeg = a.num("yaw", 0);
    ScanOptions opt;
    opt.seed = static_cast<uint64_t>(a.integer("seed", 1));
    opt.threads = a.integer("threads", 0);
    auto pts = scan(scene, model, pose, opt);
    fs::path out = a.str("out", "out");
    fs::create_directories(out);
    writePLY((out / "scan.ply").string(), pts, a.has("local"));
    std::printf("%zu triangles, %zu points -> %s\n", n, pts.size(), (out / "scan.ply").string().c_str());
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { usage(); return 0; }
    Args a(argc, argv);
    try {
        if (a.has("obj")) return runObj(a);
        if (a.has("demo") || argc >= 2) return runDemo(a);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    usage();
    return 0;
}
