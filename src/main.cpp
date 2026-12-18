// lidarsim - command line front end.
//   lidarsim --demo v2x [options]       built-in cooperative perception scenario (ego + oncoming car + RSU)
//   lidarsim --demo v2x --sweep         same, plus a bandwidth x voxel-size sweep (sweep.csv)
//   lidarsim --obj scene.obj [options]  single scan of an OBJ scene
// See DOCS.md for all options.
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <map>
#include <unordered_set>

#include "dataset.h"
#include "io.h"
#include "lidar.h"
#include "scene.h"
#include "v2x.h"

using namespace lidarsim;
namespace fs = std::filesystem;

static const char* kVersion = "0.4.0";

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
    std::vector<float> list(const std::string& k, std::vector<float> d) const {
        auto it = kv.find(k);
        if (it == kv.end() || it->second.empty()) return d;
        std::vector<float> v;
        for (auto& s : it->second) v.push_back(std::strtof(s.c_str(), nullptr));
        return v;
    }
};

static void usage() {
    std::printf(
        "lidarsim %s\n"
        "  --demo v2x | --input dataset_dir [--max-frames N] | --obj file.obj [--pos x y z] [--yaw deg]\n"
        "  --sensor vlp16|hdl32e|hdl64e   --range m   --noise m   --dropout p\n"
        "  --frames N   --speed m/s   --seed S   --threads T   --roi m   --out dir\n"
        "  --local      write per-sensor files in the sensor frame\n"
        "  --distort    sensor moves during the sweep; write the uncorrected (naive) cloud\n"
        "  V2X layer:\n"
        "  --voxel m (0.3)  --bandwidth Mbps (20)  --latency ms (10)  --jitter ms (3)  --loss p (0.001)\n"
        "  --deadline ms (100)  --bytes-per-point B (7)  --net-seed S (1)\n"
        "  --detect-min N (10)  --detect-voxel m (0.3; 0 = count raw points)\n"
        "  --sweep [--bw 2 5 10 ...] [--voxels 0 0.2 0.5 ...] [--runs N (10)]\n",
        kVersion);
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

static V2XConfig makeV2X(const Args& a) {
    V2XConfig c;
    c.voxel = a.num("voxel", 0.3f);
    c.link.bandwidthMbps = a.num("bandwidth", 20.0f);
    c.link.latencyMs = a.num("latency", 10.0f);
    c.link.jitterMs = a.num("jitter", 3.0f);
    c.link.lossPerPacket = a.num("loss", 0.001f);
    c.link.deadlineMs = a.num("deadline", 100.0f);
    c.payload.bytesPerPoint = a.integer("bytes-per-point", 7);
    c.detectMin = a.integer("detect-min", 10);
    c.detectVoxel = a.num("detect-voxel", 0.3f);
    c.roi = a.num("roi", 60.0f);
    c.seed = static_cast<uint64_t>(a.integer("net-seed", 1));
    return c;
}

// ---------------------------------------------------------------- V2X demo scene
namespace {

struct DemoMaterials { int ground, building, vehicle, pole; };

// Ground-truth description of an object (3D box, heading) for gt_boxes.csv.
struct Annotation {
    int instance;
    std::string name, cls;
    Vec3 center, size;
    float yawDeg;
};

struct DemoWorld {
    DemoMaterials mat{};
    std::vector<Annotation> statics;  // parked cars and the truck
    int truckInstance = -1;
    int egoId = -1, v2Id = -1, rsuId = -1;
};


void buildStaticDemo(Scene& s, DemoWorld& w) {
    DemoMaterials& m = w.mat;
    m.ground = s.addMaterial("asphalt", 0.25f);
    m.building = s.addMaterial("building", 0.45f);
    m.vehicle = s.addMaterial("vehicle", 0.60f);
    m.pole = s.addMaterial("pole", 0.30f);

    Scene::addQuad(s.statics, {-160, -80, 0}, {160, -80, 0}, {160, 80, 0}, {-160, 80, 0}, m.ground,
                   s.newInstance());
    // Buildings on both sides of a 2-lane road (road centre line is y = 0).
    for (int x = -120; x <= 120; x += 24) {
        float h = 8.0f + static_cast<float>((std::abs(x) * 37) % 17);
        Scene::addBox(s.statics, {static_cast<float>(x), 17, h / 2}, {20, 12, h}, 0, m.building, s.newInstance());
        Scene::addBox(s.statics, {static_cast<float>(x) + 6, -17, (h - 2) / 2}, {20, 12, h - 2}, 0, m.building,
                      s.newInstance());
    }
    // Light poles.
    for (int x = -100; x <= 100; x += 25) {
        Scene::addBox(s.statics, {static_cast<float>(x), 8, 3}, {0.3f, 0.3f, 6}, 0, m.pole, s.newInstance());
        Scene::addBox(s.statics, {static_cast<float>(x), -8, 3}, {0.3f, 0.3f, 6}, 0, m.pole, s.newInstance());
    }
    // Parked cars along both kerbs.
    for (int i = -9; i <= 9; ++i) {
        if ((i * 7) % 3 == 0) continue;
        float x = i * 9.5f, y = (i % 2 == 0) ? 6.0f : -6.0f;
        int inst = s.newInstance();
        Scene::addBox(s.statics, {x, y, 0.6f}, {4.5f, 1.8f, 1.2f}, 0, m.vehicle, inst);
        Scene::addBox(s.statics, {x - 0.3f, y, 1.45f}, {2.4f, 1.7f, 0.5f}, 0, m.vehicle, inst);
        w.statics.push_back({inst, "parked_car_" + std::to_string(i + 9), "car", {x, y, 0.85f}, {4.5f, 1.8f, 1.7f}, 0});
    }
    // A stopped truck in the ego lane: it hides the road ahead from the ego vehicle.
    int truck = s.newInstance();
    Scene::addBox(s.statics, {0, -3.5f, 1.7f}, {9, 2.5f, 3.4f}, 0, m.vehicle, truck);
    w.statics.push_back({truck, "truck", "truck", {0, -3.5f, 1.7f}, {9, 2.5f, 3.4f}, 0});
    w.truckInstance = truck;
    s.buildStatic();
}

std::vector<Triangle> carTris(Vec3 pos, float yawDeg, int material) {
    std::vector<Triangle> t;
    Scene::addBox(t, {pos.x, pos.y, 0.6f}, {4.5f, 1.8f, 1.2f}, yawDeg, material);
    float c = std::cos(deg2rad(yawDeg)), s = std::sin(deg2rad(yawDeg));
    Scene::addBox(t, {pos.x - 0.3f * c, pos.y - 0.3f * s, 1.45f}, {2.4f, 1.7f, 0.5f}, yawDeg, material);
    return t;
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

// What a pipeline that ignores the sensor's own motion would produce: every raw point is placed
// with the pose at the START of the sweep. For a moving sensor this smears the scene.
void applyNaiveWorld(std::vector<Point>& pts, const Pose& startPose) {
    Mat3 R = startPose.rotation();
    for (Point& p : pts) p.world = startPose.position + R * p.local;
}

std::vector<ObjectInfo> buildObjects(const std::vector<Annotation>& ann, int egoInstance) {
    std::vector<ObjectInfo> objs;
    for (const Annotation& an : ann)
        if (an.instance != egoInstance) objs.push_back({an.instance, an.name, an.cls, an.center});
    return objs;
}

}  // namespace

// Scans the demo scenario frame by frame, writes the ground truth files and (optionally) the PLY clouds.
static int generateDemo(const Args& a, const SensorModel& model, const fs::path& out, bool writePly,
                        DemoWorld& world, Dataset& ds) {
    const int nFrames = a.integer("frames", 20);
    const float speed = a.num("speed", 8.0f);
    const float roi = a.num("roi", 60.0f);
    const float vox = 0.5f;
    const bool local = a.has("local");
    const bool distort = a.has("distort");
    ScanOptions opt;
    opt.seed = static_cast<uint64_t>(a.integer("seed", 1));
    opt.threads = a.integer("threads", 0);
    fs::create_directories(out);

    Scene scene;
    buildStaticDemo(scene, world);
    const DemoMaterials& mat = world.mat;
    world.egoId = scene.newInstance();
    world.v2Id = scene.newInstance();
    world.rsuId = scene.newInstance();
    const int egoId = world.egoId, v2Id = world.v2Id, rsuId = world.rsuId;

    FILE* stats = std::fopen((out / "stats.csv").string().c_str(), "w");
    FILE* poses = std::fopen((out / "poses.csv").string().c_str(), "w");
    FILE* gt = std::fopen((out / "gt_boxes.csv").string().c_str(), "w");
    FILE* vis = std::fopen((out / "visibility.csv").string().c_str(), "w");
    FILE* cls = std::fopen((out / "classes.csv").string().c_str(), "w");
    FILE* info = std::fopen((out / "run_info.txt").string().c_str(), "w");
    if (!stats || !poses || !gt || !vis || !cls || !info) {
        std::fprintf(stderr, "cannot write to %s\n", out.string().c_str());
        return 1;
    }
    std::fprintf(stats, "frame,time_s,source,points,bytes,mbps,roi_voxels\n");
    std::fprintf(poses, "frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg\n");
    std::fprintf(gt, "frame,instance,name,class,cx,cy,cz,length,width,height,yaw_deg\n");
    std::fprintf(vis, "frame,source,instance,name,class,points\n");
    std::fprintf(cls, "label,name,reflectivity\n");
    for (size_t i = 0; i < scene.materials.size(); ++i)
        std::fprintf(cls, "%zu,%s,%.2f\n", i, scene.materials[i].name.c_str(), scene.materials[i].reflectivity);
    std::fclose(cls);
    std::fprintf(info,
                 "lidarsim %s\nscenario v2x\nsensor %s\nrays_per_frame %d\nframes %d\nspeed_mps %.2f\n"
                 "seed %llu\ndistort %d\nroi_m %.1f\nvoxel_m %.2f\n",
                 kVersion, model.name.c_str(), model.raysPerFrame(), nFrames, speed,
                 static_cast<unsigned long long>(opt.seed), distort ? 1 : 0, roi, vox);
    std::fclose(info);
    // Describes the folder so that "lidarsim --input <folder>" can evaluate it again later.
    FILE* meta = std::fopen((out / "dataset.txt").string().c_str(), "w");
    if (meta) {
        std::fprintf(meta, "format lidarsim-dataset\nversion 1\nsource lidarsim %s demo v2x\nrate_hz %.3f\n"
                           "coordinates %s\nego_instance %d\n",
                     kVersion, model.rateHz, local ? "local" : "world", egoId);
        std::fclose(meta);
    }

    const float dt = 1.0f / model.rateHz;
    const char* names[3] = {"ego", "v2", "rsu"};
    const char* srcNames[4] = {"ego", "v2", "rsu", "merged"};
    double totalRays = 0, totalScanSec = 0;
    ds = Dataset{};
    ds.rateHz = model.rateHz;
    ds.egoInstance = egoId;
    ds.source = "lidarsim demo v2x";
    ds.frames.reserve(static_cast<size_t>(nFrames));

    for (int f = 0; f < nFrames; ++f) {
        FrameData fd;
        fd.frame = f;
        fd.time = f * dt;
        fd.names = {"ego", "v2", "rsu"};
        fd.poses.resize(3);
        fd.clouds.resize(3);
        float t = fd.time;
        Pose ego{{-40.0f + speed * t, -3.5f, 1.9f}, 0, 0, 0};
        Pose v2{{60.0f - speed * t, 3.5f, 1.9f}, 180, 0, 0};
        Pose rsu{{10.0f, 7.5f, 5.5f}, 0, 0, 0};
        Vec3 vel[3] = {{speed, 0, 0}, {-speed, 0, 0}, {0, 0, 0}};

        scene.clearDynamics();
        scene.addDynamic(carTris({ego.position.x, ego.position.y, 0}, ego.yawDeg, mat.vehicle), egoId);
        scene.addDynamic(carTris({v2.position.x, v2.position.y, 0}, v2.yawDeg, mat.vehicle), v2Id);
        std::vector<Triangle> pole;
        Scene::addBox(pole, {rsu.position.x, rsu.position.y, 2.75f}, {0.3f, 0.3f, 5.5f}, 0, mat.pole);
        scene.addDynamic(std::move(pole), rsuId);

        fd.poses[0] = ego;
        fd.poses[1] = v2;
        fd.poses[2] = rsu;
        int ignore[3] = {egoId, v2Id, rsuId};

        auto t0 = std::chrono::steady_clock::now();
        for (int s = 0; s < 3; ++s) {
            opt.frame = f;
            opt.sensorId = s;
            opt.ignoreObject = ignore[s];
            opt.velocity = vel[s];
            fd.clouds[s] = scan(scene, model, fd.poses[s], opt);
            if (distort) applyNaiveWorld(fd.clouds[s], fd.poses[s]);
        }
        auto t1 = std::chrono::steady_clock::now();
        totalScanSec += std::chrono::duration<double>(t1 - t0).count();
        totalRays += 3.0 * model.raysPerFrame();

        // Ideal merge in the world frame (no network): the upper bound a cooperative receiver could reach.
        std::vector<Point> merged;
        for (int s = 0; s < 3; ++s) merged.insert(merged.end(), fd.clouds[s].begin(), fd.clouds[s].end());

        char fn[64];
        for (int s = 0; s < 3; ++s) {
            if (writePly) {
                std::snprintf(fn, sizeof fn, "frame_%04d_%s.ply", f, names[s]);
                writePLY((out / fn).string(), fd.clouds[s], local);
            }
            const Pose& p = fd.poses[s];
            std::fprintf(poses, "%d,%d,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n", f, s, names[s], p.position.x,
                         p.position.y, p.position.z, p.yawDeg, p.pitchDeg, p.rollDeg);
        }
        if (writePly) {
            std::snprintf(fn, sizeof fn, "frame_%04d_merged.ply", f);
            writePLY((out / fn).string(), merged, false);
        }

        // ---- ground truth: boxes of annotated objects and how many points each source got on them
        std::vector<Annotation> ann = world.statics;
        ann.push_back({egoId, "ego_car", "car", {ego.position.x, ego.position.y, 0.85f}, {4.5f, 1.8f, 1.7f}, ego.yawDeg});
        ann.push_back({v2Id, "oncoming_car", "car", {v2.position.x, v2.position.y, 0.85f}, {4.5f, 1.8f, 1.7f}, v2.yawDeg});
        std::map<int, size_t> cnt[4];
        for (int s = 0; s < 3; ++s)
            for (const Point& p : fd.clouds[s]) {
                cnt[s][p.instance]++;
                cnt[3][p.instance]++;
            }
        for (const Annotation& an : ann) {
            std::fprintf(gt, "%d,%d,%s,%s,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.1f\n", f, an.instance, an.name.c_str(),
                         an.cls.c_str(), an.center.x, an.center.y, an.center.z, an.size.x, an.size.y, an.size.z,
                         an.yawDeg);
            for (int src = 0; src < 4; ++src) {
                auto it = cnt[src].find(an.instance);
                std::fprintf(vis, "%d,%s,%d,%s,%s,%zu\n", f, srcNames[src], an.instance, an.name.c_str(),
                             an.cls.c_str(), it == cnt[src].end() ? size_t(0) : it->second);
            }
        }

        // ---- per-source statistics
        Vec3 centre = ego.position;
        auto row = [&](const char* src, size_t n, size_t vx) {
            size_t bytes = n * kRawBytesPerPoint;
            double mbps = bytes * 8.0 * model.rateHz / 1e6;
            std::fprintf(stats, "%d,%.3f,%s,%zu,%zu,%.3f,%zu\n", f, t, src, n, bytes, mbps, vx);
        };
        for (int s = 0; s < 3; ++s) row(names[s], fd.clouds[s].size(), roiVoxels({&fd.clouds[s]}, centre, roi, vox));
        size_t egoVox = roiVoxels({&fd.clouds[0]}, centre, roi, vox);
        size_t mergedVox = roiVoxels({&fd.clouds[0], &fd.clouds[1], &fd.clouds[2]}, centre, roi, vox);
        row("merged", merged.size(), mergedVox);

        std::printf("frame %3d  pts ego %5zu v2 %5zu rsu %5zu | ROI voxels ego %zu -> merged %zu (%+.1f%%) | truck pts ego %zu -> merged %zu\n",
                    f, fd.clouds[0].size(), fd.clouds[1].size(), fd.clouds[2].size(), egoVox, mergedVox,
                    100.0 * (static_cast<double>(mergedVox) / std::max<size_t>(egoVox, 1) - 1.0),
                    cnt[0][world.truckInstance], cnt[3][world.truckInstance]);
        fd.objects = buildObjects(ann, egoId);
        ds.frames.push_back(std::move(fd));
    }
    std::fclose(stats);
    std::fclose(poses);
    std::fclose(gt);
    std::fclose(vis);
    std::printf("\nsensor: %s (%d rays/frame)  distort: %s  scan time %.2f s  = %.2f M rays/s\n",
                model.name.c_str(), model.raysPerFrame(), distort ? "on" : "off", totalScanSec,
                totalRays / totalScanSec / 1e6);
    return 0;
}

static void appendRunInfo(const fs::path& out, const V2XConfig& c) {
    FILE* info = std::fopen((out / "run_info.txt").string().c_str(), "a");
    if (!info) return;
    std::fprintf(info,
                 "v2x_voxel_m %.2f\nv2x_bandwidth_mbps %.1f\nv2x_latency_ms %.1f\nv2x_jitter_ms %.1f\n"
                 "v2x_loss_per_packet %.4f\nv2x_deadline_ms %.1f\nv2x_bytes_per_point %d\nv2x_detect_min %d\nv2x_detect_voxel_m %.2f\n"
                 "v2x_net_seed %llu\n",
                 c.voxel, c.link.bandwidthMbps, c.link.latencyMs, c.link.jitterMs, c.link.lossPerPacket,
                 c.link.deadlineMs, c.payload.bytesPerPoint, c.detectMin, c.detectVoxel, static_cast<unsigned long long>(c.seed));
    std::fclose(info);
}

// Builds the V2X input of one frame: sensor 0 is the receiver (ego), every other sensor is a sender.
static FrameInput frameInput(const FrameData& fd) {
    FrameInput in;
    in.frame = fd.frame;
    in.egoPos = fd.poses[0].position;
    in.ego = &fd.clouds[0];
    for (size_t s = 1; s < fd.clouds.size(); ++s) in.senders.push_back(&fd.clouds[s]);
    in.objects = fd.objects;
    return in;
}

// Evaluates the V2X layer for every frame with one configuration and writes v2x.csv + fused clouds.
static int runV2X(const Dataset& ds, const V2XConfig& cfg, const fs::path& out, bool writePly) {
    FILE* f = std::fopen((out / "v2x.csv").string().c_str(), "w");
    if (!f) return 1;
    std::fprintf(f,
                 "frame,objects,det_ego,det_early,det_late,det_ideal,recall_ego,recall_early,recall_late,"
                 "recall_ideal,early_bytes,early_mbps,early_usable,late_bytes,late_kbps,late_usable,mean_latency_ms\n");
    std::printf("\nV2X layer: voxel %.2f m, link %.0f Mbps, latency %.0f+%.0f ms, loss %.4f/packet, deadline %.0f ms\n"
                "detection proxy: >= %d %s\n",
                cfg.voxel, cfg.link.bandwidthMbps, cfg.link.latencyMs, cfg.link.jitterMs, cfg.link.lossPerPacket,
                cfg.link.deadlineMs, cfg.detectMin,
                cfg.detectVoxel > 0 ? "occupied detection voxels per object" : "lidar points per object");
    for (const FrameData& fd : ds.frames) {
        FrameInput in = frameInput(fd);
        V2XResult r = evaluateFrame(in, cfg, writePly);
        if (writePly) {
            char fn[64];
            std::snprintf(fn, sizeof fn, "frame_%04d_fused.ply", fd.frame);
            writePLY((out / fn).string(), r.fused, false);
        }
        auto rec = [&](int d) { return r.objects ? static_cast<double>(d) / r.objects : 0.0; };
        double earlyMbps = r.earlyBytes * 8.0 * ds.rateHz / 1e6;
        double lateKbps = r.lateBytes * 8.0 * ds.rateHz / 1e3;
        std::fprintf(f, "%d,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%zu,%.3f,%d,%zu,%.2f,%d,%.1f\n", fd.frame, r.objects,
                     r.detEgo, r.detEarly, r.detLate, r.detIdeal, rec(r.detEgo), rec(r.detEarly), rec(r.detLate),
                     rec(r.detIdeal), r.earlyBytes, earlyMbps, r.earlyUsable, r.lateBytes, lateKbps, r.lateUsable,
                     r.meanLatencyMs);
        std::printf("frame %3d  objects %2d | detected ego %2d early %2d late %2d ideal %2d | early %.1f Mbps (%d/%d on time) late %.0f kbps\n",
                    fd.frame, r.objects, r.detEgo, r.detEarly, r.detLate, r.detIdeal, earlyMbps, r.earlyUsable,
                    r.earlySent, lateKbps);
    }
    std::fclose(f);
    appendRunInfo(out, cfg);
    return 0;
}

// Grid over voxel size x bandwidth, repeated with different network seeds. The lidar frames are generated once.
static int runSweep(const Dataset& ds, const Args& a, const fs::path& out) {
    const std::vector<FrameData>& frames = ds.frames;
    std::vector<float> bws = a.list("bw", {2, 5, 10, 20, 50, 100});
    std::vector<float> voxels = a.list("voxels", {0, 0.2f, 0.5f, 1.0f});
    const int runs = std::max(1, a.integer("runs", 10));
    V2XConfig base = makeV2X(a);
    using EvList = std::vector<Evidence>;  // one per sender

    // Evidence of the full-resolution clouds does not depend on the sweep parameters: compute it once.
    std::vector<Evidence> egoEv(frames.size());
    std::vector<EvList> sendEv(frames.size());
    for (size_t i = 0; i < frames.size(); ++i) {
        egoEv[i] = buildEvidence(frames[i].clouds[0], base.detectVoxel, 0);
        for (size_t s = 1; s < frames[i].clouds.size(); ++s)
            sendEv[i].push_back(buildEvidence(frames[i].clouds[s], base.detectVoxel, s));
    }

    FILE* sw = std::fopen((out / "sweep.csv").string().c_str(), "w");
    if (!sw) return 1;
    std::fprintf(sw,
                 "voxel_m,bandwidth_mbps,runs,frames,recall_ego,recall_early,recall_late,recall_ideal,"
                 "early_mbps,early_usable,late_usable,mean_latency_ms\n");
    std::printf("\nSweep: %zu voxel sizes x %zu bandwidths x %d runs x %zu frames (loss %.4f/packet, deadline %.0f ms)\n",
                voxels.size(), bws.size(), runs, frames.size(), base.link.lossPerPacket, base.link.deadlineMs);
    std::printf("%7s %8s | %6s %6s %6s %6s | %9s %8s\n", "voxel", "bw Mbps", "ego", "early", "late", "ideal",
                "early Mbps", "on time");

    for (float v : voxels) {
        std::vector<std::vector<std::vector<Point>>> down(frames.size());
        std::vector<EvList> downEv(frames.size());
        for (size_t i = 0; i < frames.size(); ++i)
            for (size_t s = 1; s < frames[i].clouds.size(); ++s) {
                down[i].push_back(voxelDownsample(frames[i].clouds[s], v));
                downEv[i].push_back(buildEvidence(down[i].back(), base.detectVoxel, s));
            }
        for (float bw : bws) {
            double sEgo = 0, sEarly = 0, sLate = 0, sIdeal = 0, sBytes = 0, sLat = 0;
            double usableE = 0, sentE = 0, usableL = 0, sentL = 0;
            long nRec = 0, nAll = 0;
            for (int r = 0; r < runs; ++r) {
                V2XConfig cfg = base;
                cfg.voxel = v;
                cfg.link.bandwidthMbps = bw;
                cfg.seed = base.seed + static_cast<uint64_t>(r);
                for (size_t i = 0; i < frames.size(); ++i) {
                    FrameInput in = frameInput(frames[i]);
                    in.egoEvidence = &egoEv[i];
                    for (size_t k = 0; k < in.senders.size(); ++k) {
                        in.sendersDown.push_back(&down[i][k]);
                        in.sendersEvidence.push_back(&sendEv[i][k]);
                        in.sendersDownEvidence.push_back(&downEv[i][k]);
                    }
                    V2XResult res = evaluateFrame(in, cfg, false);
                    ++nAll;
                    sBytes += static_cast<double>(res.earlyBytes);
                    sLat += res.meanLatencyMs;
                    usableE += res.earlyUsable;
                    sentE += res.earlySent;
                    usableL += res.lateUsable;
                    sentL += res.lateSent;
                    if (res.objects > 0) {
                        ++nRec;
                        sEgo += static_cast<double>(res.detEgo) / res.objects;
                        sEarly += static_cast<double>(res.detEarly) / res.objects;
                        sLate += static_cast<double>(res.detLate) / res.objects;
                        sIdeal += static_cast<double>(res.detIdeal) / res.objects;
                    }
                }
            }
            double d = std::max<long>(nRec, 1);
            double earlyMbps = sBytes / std::max<long>(nAll, 1) * 8.0 * ds.rateHz / 1e6;
            std::fprintf(sw, "%.2f,%.1f,%d,%zu,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f\n", v, bw, runs, frames.size(),
                         sEgo / d, sEarly / d, sLate / d, sIdeal / d, earlyMbps, usableE / std::max(sentE, 1.0),
                         usableL / std::max(sentL, 1.0), sLat / std::max<long>(nAll, 1));
            std::printf("%7.2f %8.1f | %6.3f %6.3f %6.3f %6.3f | %9.2f %7.0f%%\n", v, bw, sEgo / d, sEarly / d,
                        sLate / d, sIdeal / d, earlyMbps, 100.0 * usableE / std::max(sentE, 1.0));
        }
    }
    std::fclose(sw);
    appendRunInfo(out, base);
    FILE* info = std::fopen((out / "run_info.txt").string().c_str(), "a");
    if (info) {
        std::fprintf(info, "sweep_runs %d\n", runs);
        std::fclose(info);
    }
    return 0;
}

static int runDemo(const Args& a) {
    SensorModel model = makeModel(a);
    fs::path out = a.str("out", "out");
    const bool sweep = a.has("sweep");
    DemoWorld world;
    Dataset ds;
    int rc = generateDemo(a, model, out, /*writePly=*/!sweep, world, ds);
    if (rc != 0) return rc;
    if (sweep) rc = runSweep(ds, a, out);
    else rc = runV2X(ds, makeV2X(a), out, true);
    if (rc == 0) std::printf("\nwrote %s\n", out.string().c_str());
    return rc;
}

// Evaluates a recorded dataset folder (lidarsim demo output, Unreal Engine plugin recording, ...).
static int runInput(const Args& a) {
    const std::string dir = a.str("input", "");
    Dataset ds = loadDataset(dir, a.integer("max-frames", 0));
    fs::path out = a.str("out", "out_eval");
    fs::create_directories(out);
    size_t pts = 0, objs = 0;
    for (const FrameData& fd : ds.frames) {
        objs += fd.objects.size();
        for (const auto& c : fd.clouds) pts += c.size();
    }
    std::printf("dataset %s: %zu frames, %zu sensors (ego = %s), %.0f Hz, %.0f points and %.1f objects per frame%s%s\n",
                dir.c_str(), ds.frames.size(), ds.frames.empty() ? size_t(0) : ds.frames[0].clouds.size(),
                ds.frames.empty() ? "-" : ds.frames[0].names[0].c_str(), ds.rateHz,
                ds.frames.empty() ? 0.0 : static_cast<double>(pts) / ds.frames.size(),
                ds.frames.empty() ? 0.0 : static_cast<double>(objs) / ds.frames.size(),
                ds.source.empty() ? "" : ", source: ", ds.source.c_str());
    FILE* info = std::fopen((out / "run_info.txt").string().c_str(), "w");
    if (info) {
        std::fprintf(info, "lidarsim %s\ninput %s\nsource %s\nframes %zu\nrate_hz %.3f\n", kVersion, dir.c_str(),
                     ds.source.c_str(), ds.frames.size(), ds.rateHz);
        std::fclose(info);
    }
    int rc = a.has("sweep") ? runSweep(ds, a, out) : runV2X(ds, makeV2X(a), out, !a.has("no-ply"));
    if (rc == 0) std::printf("\nwrote %s\n", out.string().c_str());
    return rc;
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
    FILE* cls = std::fopen((out / "classes.csv").string().c_str(), "w");
    if (cls) {
        std::fprintf(cls, "label,name,reflectivity\n");
        for (size_t i = 0; i < scene.materials.size(); ++i)
            std::fprintf(cls, "%zu,%s,%.2f\n", i, scene.materials[i].name.c_str(), scene.materials[i].reflectivity);
        std::fclose(cls);
    }
    std::printf("%zu triangles, %zu points -> %s\n", n, pts.size(), (out / "scan.ply").string().c_str());
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 2) { usage(); return 0; }
    Args a(argc, argv);
    try {
        if (a.has("obj")) return runObj(a);
        if (a.has("input")) return runInput(a);
        return runDemo(a);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
