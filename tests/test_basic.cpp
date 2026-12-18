// Basic correctness tests (no framework). Exit code 0 = all passed.
#include <cstdio>
#include <cstdlib>
#include <fstream>

#include "../src/lidar.h"
#include "../src/scene.h"
#include "../src/v2x.h"
#include "../src/dataset.h"
#include "../src/io.h"
#include <filesystem>

using namespace lidarsim;

static int failures = 0;
#define CHECK(cond, msg)                                                  \
    do {                                                                  \
        if (!(cond)) { std::printf("FAIL: %s (%s)\n", msg, #cond); ++failures; } \
        else std::printf("ok:   %s\n", msg);                              \
    } while (0)

static float frand(unsigned& s) { s = s * 1664525u + 1013904223u; return (s >> 8) * (1.0f / 16777216.0f); }

int main() {
    // 1. Analytic range to a flat ground plane: sensor 2 m up, ray at -10 deg hits at 2 / sin(10 deg).
    {
        Scene s;
        int g = s.addMaterial("ground", 0.3f);
        Scene::addQuad(s.statics, {-500, -500, 0}, {500, -500, 0}, {500, 500, 0}, {-500, 500, 0}, g);
        s.buildStatic();
        float e = deg2rad(-10.0f);
        Ray r{{0, 0, 2}, {std::cos(e), 0, std::sin(e)}};
        Hit h;
        bool ok = s.trace(r, 100, -1, h);
        float expect = 2.0f / std::sin(deg2rad(10.0f));
        CHECK(ok && std::fabs(h.t - expect) < 1e-3f, "ground plane analytic range");
        CHECK(h.normal.z > 0.99f, "ground normal faces the ray origin");
    }
    // 2. BVH result equals brute force on random triangles / rays.
    {
        Scene s;
        int m = s.addMaterial("m", 0.5f);
        unsigned seed = 7;
        for (int i = 0; i < 2000; ++i) {
            Vec3 c{frand(seed) * 100 - 50, frand(seed) * 100 - 50, frand(seed) * 20};
            Vec3 a{frand(seed) * 4 - 2, frand(seed) * 4 - 2, frand(seed) * 4 - 2};
            Vec3 b{frand(seed) * 4 - 2, frand(seed) * 4 - 2, frand(seed) * 4 - 2};
            s.statics.push_back({c, a, b, m});
        }
        s.buildStatic();
        int mismatches = 0;
        for (int i = 0; i < 5000; ++i) {
            Vec3 o{frand(seed) * 100 - 50, frand(seed) * 100 - 50, frand(seed) * 20};
            Vec3 d = normalize({frand(seed) - 0.5f, frand(seed) - 0.5f, frand(seed) - 0.5f});
            Ray r{o, d};
            float best = 1e9f;
            bool any = false;
            for (const Triangle& t : s.statics) {
                float tt;
                if (t.intersect(r, best, tt)) { best = tt; any = true; }
            }
            Hit h;
            bool got = s.trace(r, 1e9f, -1, h);
            if (got != any || (got && std::fabs(h.t - best) > 1e-4f)) ++mismatches;
        }
        CHECK(mismatches == 0, "BVH matches brute force (5000 rays, 2000 triangles)");
    }
    // 3. Determinism independent of thread count; ignoring own object works.
    {
        Scene s;
        int m = s.addMaterial("m", 0.5f);
        Scene::addQuad(s.statics, {-100, -100, 0}, {100, -100, 0}, {100, 100, 0}, {-100, 100, 0}, m);
        Scene::addBox(s.statics, {10, 0, 2}, {4, 4, 4}, 30, m);
        s.buildStatic();
        SensorModel model = SensorModel::vlp16();
        Pose pose{{0, 0, 1.8f}, 15, 0, 0};
        ScanOptions o1; o1.threads = 1; o1.frame = 3; o1.sensorId = 2; o1.seed = 5;
        ScanOptions o4 = o1; o4.threads = 4;
        auto a = scan(s, model, pose, o1);
        auto b = scan(s, model, pose, o4);
        bool same = a.size() == b.size();
        for (size_t i = 0; same && i < a.size(); ++i)
            same = a[i].world.x == b[i].world.x && a[i].world.y == b[i].world.y && a[i].world.z == b[i].world.z;
        CHECK(same && !a.empty(), "scan is deterministic across thread counts");

        // A box around the sensor is invisible when its id is ignored.
        std::vector<Triangle> body;
        Scene::addBox(body, {0, 0, 1.8f}, {3, 3, 3}, 0, m);
        int id = s.addDynamic(body);
        ScanOptions oi = o1; oi.ignoreObject = id;
        ScanOptions on = o1; on.ignoreObject = -1;
        auto minRange = [](const std::vector<Point>& v) {
            float r = 1e9f;
            for (const Point& p : v) r = std::min(r, p.range);
            return r;
        };
        float minIgnored = minRange(scan(s, model, pose, oi));
        float minSolid = minRange(scan(s, model, pose, on));
        // Inside a 3 m box every ray hits a wall at <= ~2.6 m; ignoring the box leaves only the world.
        CHECK(minSolid < 2.7f && minIgnored > 3.0f, "ignoreObject removes self-occlusion");
    }
    // 4. Range stays within [minRange, maxRange] and VLP-16 ray count is right.
    {
        SensorModel model = SensorModel::vlp16();
        CHECK(model.raysPerFrame() == 16 * 1800, "VLP-16: 16 channels x 1800 firings");
    }
    // 5. Ground truth labels: points on a box carry its instance id and class (material index).
    {
        Scene s;
        int ground = s.addMaterial("ground", 0.3f);
        int wallMat = s.addMaterial("wall", 0.6f);
        Scene::addQuad(s.statics, {-500, -500, 0}, {500, -500, 0}, {500, 500, 0}, {-500, 500, 0}, ground, 3);
        Scene::addBox(s.statics, {20, 0, 2}, {2, 10, 4}, 0, wallMat, 9);
        s.buildStatic();
        Ray r{{0, 0, 2}, {1, 0, 0}};
        Hit h;
        bool ok = s.trace(r, 100, -1, h);
        CHECK(ok && h.instance == 9 && h.material == wallMat && std::fabs(h.t - 19.0f) < 1e-3f,
              "hit reports instance, class and distance of the box");
        SensorModel model;
        model.name = "one";
        model.elevationDeg = {0.0f};
        model.azimuthSteps = 360;
        model.rangeNoiseSigma = 0; model.dropout = 0;
        ScanOptions o; o.threads = 2;
        auto pts = scan(s, model, Pose{{0, 0, 2}, 0, 0, 0}, o);
        bool allWall = !pts.empty();
        for (const Point& p : pts) allWall = allWall && p.instance == 9 && p.label == wallMat;
        CHECK(allWall, "scan() points carry the ground truth instance and label");
    }
    // 6. Sensor motion during the sweep: a 10 m/s sensor facing a wall 30 m away sees it ~1 m closer at the end.
    {
        Scene s;
        int m = s.addMaterial("wall", 0.5f);
        Scene::addQuad(s.statics, {30, -500, -500}, {30, 500, -500}, {30, 500, 500}, {30, -500, 500}, m, 1);
        s.buildStatic();
        SensorModel model;
        model.name = "one";
        model.elevationDeg = {0.0f};
        model.azimuthSteps = 1800;
        model.rateHz = 10.0f;
        model.rangeNoiseSigma = 0; model.dropout = 0;
        ScanOptions o; o.threads = 1; o.velocity = {10, 0, 0};
        auto moving = scan(s, model, Pose{{0, 0, 0}, 0, 0, 0}, o);
        o.velocity = {0, 0, 0};
        auto still = scan(s, model, Pose{{0, 0, 0}, 0, 0, 0}, o);
        bool ok = !moving.empty() && !still.empty();
        // first firing (t = 0): both see 30 m. last firing (t ~ 0.0999 s): moving sensor is ~1 m closer.
        float first = moving.front().range, lastMoving = moving.back().range, lastStill = still.back().range;
        CHECK(ok && std::fabs(first - 30.0f) < 1e-3f, "motion: first firing range is unchanged");
        CHECK(ok && std::fabs((lastStill - lastMoving) - 0.9994f) < 0.01f, "motion: last firing is ~1 m closer");
    }
    // 7. OBJ loader: usemtl + mtllib set material and reflectivity, 'o' starts a new instance.
    {
        {
            std::ofstream mtl("test_scene.mtl");
            mtl << "newmtl red\nKd 0.9 0.3 0.3\nnewmtl dark\nKd 0.1 0.1 0.1\n";
            std::ofstream obj("test_scene.obj");
            obj << "mtllib test_scene.mtl\n"
                   "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\n"
                   "o first\nusemtl red\nf 1 2 3\n"
                   "o second\nusemtl dark\nf 1 2 4\nf 1 3 4\n";
        }
        Scene s;
        int def = s.addMaterial("default", 0.5f);
        size_t n = s.loadOBJ("test_scene.obj", def);
        int red = s.findMaterial("red"), dark = s.findMaterial("dark");
        bool ok = n == 3 && red >= 0 && dark >= 0 && std::fabs(s.materials[red].reflectivity - 0.5f) < 1e-3f &&
                  std::fabs(s.materials[dark].reflectivity - 0.1f) < 1e-3f;
        CHECK(ok, "OBJ: usemtl/mtllib create materials with reflectivity = mean Kd");
        CHECK(s.statics.size() == 3 && s.statics[0].instance != s.statics[1].instance &&
                  s.statics[1].instance == s.statics[2].instance && s.statics[0].material == red,
              "OBJ: 'o' lines start new instances; faces keep their material");
        std::remove("test_scene.obj");
        std::remove("test_scene.mtl");
    }
    // 8. Voxel downsampling keeps one point per voxel (the first), and voxel 0 keeps everything.
    {
        auto mk = [](float x, float y, float z, int inst) {
            Point p{};
            p.world = {x, y, z};
            p.local = p.world;
            p.intensity = 1.0f;
            p.range = 1.0f;
            p.instance = inst;
            return p;
        };
        std::vector<Point> pts = {mk(0.1f, 0.1f, 0.1f, 1), mk(0.2f, 0.2f, 0.2f, 2), mk(0.3f, 0.3f, 0.3f, 3),
                                  mk(2.0f, 2.0f, 2.0f, 4)};
        auto d = voxelDownsample(pts, 0.5f);
        CHECK(d.size() == 2 && d[0].instance == 1 && d[1].instance == 4, "voxelDownsample keeps the first point per voxel");
        CHECK(voxelDownsample(pts, 0.0f).size() == 4, "voxelDownsample with voxel 0 keeps every point");
    }
    // 9. Link model: latency = fixed + bytes / bandwidth; loss 1 never delivers; deadline decides usability.
    {
        LinkModel link;
        link.bandwidthMbps = 10.0f; link.latencyMs = 10.0f; link.jitterMs = 0.0f; link.lossPerPacket = 0.0f;
        link.mtuBytes = 1400; link.deadlineMs = 200.0f;
        Rng rng(1);
        Transmission t = simulateTransmission(125000, link, rng);  // 1 Mbit at 10 Mbit/s = 100 ms
        CHECK(t.packets == 90 && std::fabs(t.latencyMs - 110.0f) < 0.01f && t.delivered && t.usable(),
              "link: 125 kB at 10 Mbps takes 100 ms + 10 ms, 90 packets");
        link.deadlineMs = 100.0f;
        Transmission late = simulateTransmission(125000, link, rng);
        CHECK(late.delivered && !late.onTime && !late.usable(), "link: arriving after the deadline is not usable");
        link.deadlineMs = 200.0f; link.lossPerPacket = 1.0f;
        Transmission lost = simulateTransmission(125000, link, rng);
        CHECK(!lost.delivered, "link: loss probability 1 never delivers");
    }
    // 10. Fusion: an object the ego cannot see (3 points) but a sender sees well (50 points).
    {
        auto mk = [](float x, float y, float z, int inst) {
            Point p{};
            p.world = {x, y, z};
            p.local = p.world;
            p.intensity = 1.0f;
            p.range = 1.0f;
            p.instance = inst;
            return p;
        };
        std::vector<Point> ego, sender;
        for (int i = 0; i < 3; ++i) ego.push_back(mk(30.0f + i, 0, 0, 5));
        for (int i = 0; i < 50; ++i) sender.push_back(mk(30.0f + 0.1f * i, 1.0f, 0, 5));
        FrameInput in;
        in.egoPos = {0, 0, 0};
        in.ego = &ego;
        in.senders.push_back(&sender);
        in.objects.push_back({5, "target", "car", {30, 0, 0}});
        V2XConfig cfg;
        cfg.voxel = 0.0f; cfg.roi = 100.0f; cfg.detectMin = 10; cfg.detectVoxel = 0.0f;  // plain point counts
        cfg.link.bandwidthMbps = 1000.0f; cfg.link.latencyMs = 5.0f; cfg.link.jitterMs = 0.0f;
        cfg.link.lossPerPacket = 0.0f; cfg.link.deadlineMs = 100.0f;
        V2XResult good = evaluateFrame(in, cfg, true);
        CHECK(good.objects == 1 && good.detEgo == 0 && good.detEarly == 1 && good.detLate == 1 && good.detIdeal == 1,
              "fusion: a good link lets the ego detect what it cannot see alone");
        CHECK(good.earlyBytes == 64 + 50 * 7 && good.fused.size() == 53, "fusion: payload size and fused cloud size");
        cfg.link.lossPerPacket = 1.0f;
        V2XResult bad = evaluateFrame(in, cfg, false);
        CHECK(bad.detEarly == 0 && bad.detLate == 0 && bad.detIdeal == 1, "fusion: a dead link gives no gain");
        cfg.link.lossPerPacket = 0.01f; cfg.link.jitterMs = 4.0f;
        V2XResult r1 = evaluateFrame(in, cfg, false), r2 = evaluateFrame(in, cfg, false);
        CHECK(r1.meanLatencyMs == r2.meanLatencyMs && r1.earlyUsable == r2.earlyUsable,
              "fusion: network randomness is deterministic for a given seed");
    }
    // 11. Voxel evidence: repeated points in one voxel count once, overlap between sensors is not double counted.
    {
        auto mk = [](float x, int inst) {
            Point p{};
            p.world = {x, 0, 0};
            p.local = p.world;
            p.intensity = 1.0f;
            p.range = 1.0f;
            p.instance = inst;
            return p;
        };
        std::vector<Point> ego, sender, dense;
        for (int k = 0; k < 6; ++k) ego.push_back(mk(30.0f + 0.3f * k + 0.05f, 5));     // voxels 0..5
        for (int k = 3; k < 10; ++k) sender.push_back(mk(30.0f + 0.3f * k + 0.05f, 5)); // voxels 3..9
        for (int k = 0; k < 50; ++k) dense.push_back(mk(30.01f + 0.001f * k, 5));       // 50 points, 1 voxel
        Evidence evDense = buildEvidence(dense, 0.3f, 0);
        Evidence evDensePts = buildEvidence(dense, 0.0f, 0);
        CHECK(evDense[5].size() == 1 && evDensePts[5].size() == 50,
              "evidence: 50 points in one voxel = 1 voxel, but 50 points");
        FrameInput in;
        in.egoPos = {0, 0, 0};
        in.ego = &ego;
        in.senders.push_back(&sender);
        in.objects.push_back({5, "target", "car", {31, 0, 0}});
        V2XConfig cfg;
        cfg.voxel = 0.3f; cfg.roi = 100.0f; cfg.detectMin = 10; cfg.detectVoxel = 0.3f;
        cfg.link.bandwidthMbps = 1000.0f; cfg.link.latencyMs = 5.0f; cfg.link.jitterMs = 0.0f;
        cfg.link.lossPerPacket = 0.0f; cfg.link.deadlineMs = 100.0f;
        V2XResult res = evaluateFrame(in, cfg, false);
        // ego alone: 6 voxels, sender alone: 7 voxels, union of voxels 0..9 = 10 -> only early fusion detects it
        CHECK(res.detEgo == 0 && res.detLate == 0 && res.detEarly == 1 && res.detIdeal == 1,
              "evidence: two partial views together reach the threshold (early fusion), late fusion cannot");
    }
    // 13. PLY round trip: what writePLY writes, readPLY reads back exactly.
    {
        namespace fs = std::filesystem;
        fs::path dir = fs::temp_directory_path() / "lidarsim_test_ply";
        fs::create_directories(dir);
        std::vector<Point> pts(3);
        for (int i = 0; i < 3; ++i) {
            pts[i] = Point{};
            pts[i].world = {1.5f * i, -2.25f, 0.125f * i};
            pts[i].intensity = 0.25f * i;
            pts[i].sensor = 2;
            pts[i].label = static_cast<uint8_t>(i);
            pts[i].instance = i == 1 ? -1 : 40 + i;
        }
        writePLY((dir / "a.ply").string(), pts, false);
        auto back = readPLY((dir / "a.ply").string());
        bool same = back.size() == 3;
        for (size_t i = 0; same && i < 3; ++i)
            same = back[i].world.x == pts[i].world.x && back[i].world.y == pts[i].world.y &&
                   back[i].world.z == pts[i].world.z && back[i].intensity == pts[i].intensity &&
                   back[i].sensor == 2 && back[i].label == pts[i].label && back[i].instance == pts[i].instance;
        CHECK(same, "PLY: binary write/read round trip is exact");
        FILE* f = std::fopen((dir / "b.ply").string().c_str(), "w");
        std::fprintf(f, "ply\nformat ascii 1.0\nelement vertex 2\nproperty double x\nproperty double y\n"
                        "property double z\nproperty uchar red\nend_header\n1 2 3 255\n4 5 6 0\n");
        std::fclose(f);
        auto asc = readPLY((dir / "b.ply").string(), 7);
        CHECK(asc.size() == 2 && asc[1].world.z == 6.0f && asc[1].instance == -1 && asc[0].sensor == 7,
              "PLY: ASCII file with extra and missing properties");
    }
    // 14. Dataset folder: two sensors, one object, ego vehicle excluded, sensor frame recovered from the pose.
    {
        namespace fs = std::filesystem;
        fs::path dir = fs::temp_directory_path() / "lidarsim_test_dataset";
        fs::remove_all(dir);
        fs::create_directories(dir);
        auto put = [&](const char* name, const char* text) {
            FILE* f = std::fopen((dir / name).string().c_str(), "w");
            std::fputs(text, f);
            std::fclose(f);
        };
        put("dataset.txt", "format lidarsim-dataset\nversion 1\nsource test\nrate_hz 20\ncoordinates world\nego_instance 7\n");
        put("poses.csv", "frame,sensor_id,name,x,y,z,yaw_deg,pitch_deg,roll_deg\n"
                         "0,0,car,10,0,2,90,0,0\n0,1,rsu,0,5,6,0,0,0\n");
        put("gt_boxes.csv", "frame,instance,name,class,cx,cy,cz,length,width,height,yaw_deg\n"
                            "0,7,me,car,10,0,1,4,2,1.5,90\n0,9,bike,cyclist,10,8,1,2,1,1.6,0\n");
        std::vector<Point> a(1), b(2);
        a[0] = Point{}; a[0].world = {10, 3, 2}; a[0].instance = 9;
        b[0] = Point{}; b[0].world = {10, 8, 1}; b[0].instance = 9;
        b[1] = Point{}; b[1].world = {1, 5, 0}; b[1].instance = -1;
        writePLY((dir / "frame_0000_car.ply").string(), a, false);
        writePLY((dir / "frame_0000_rsu.ply").string(), b, false);
        Dataset ds = loadDataset(dir.string());
        bool ok = ds.frames.size() == 1 && ds.rateHz == 20.0f && ds.frames[0].clouds.size() == 2 &&
                  ds.frames[0].objects.size() == 1 && ds.frames[0].objects[0].instance == 9 &&
                  ds.frames[0].clouds[1].size() == 2;
        CHECK(ok, "dataset: frames, sensors and objects (ego vehicle excluded) are loaded");
        // Ego at (10,0,2) facing +y (yaw 90): the point (10,3,2) is 3 m straight ahead in the sensor frame.
        const Point& p = ds.frames[0].clouds[0][0];
        CHECK(ok && std::fabs(p.local.x - 3.0f) < 1e-4f && std::fabs(p.local.y) < 1e-4f && std::fabs(p.range - 3.0f) < 1e-4f,
              "dataset: sensor-frame position and range recovered from the pose");
        bool threw = false;
        put("dataset.txt", "coordinates local\n");
        try { loadDataset(dir.string()); } catch (const std::exception&) { threw = true; }
        CHECK(threw, "dataset: sensor-frame (local) recordings are rejected");
    }
    std::printf("%s\n", failures ? "SOME TESTS FAILED" : "ALL TESTS PASSED");
    return failures ? 1 : 0;
}
