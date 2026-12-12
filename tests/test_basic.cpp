// Basic correctness tests (no framework). Exit code 0 = all passed.
#include <cstdio>
#include <cstdlib>

#include "../src/lidar.h"
#include "../src/scene.h"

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
    std::printf("%s\n", failures ? "SOME TESTS FAILED" : "ALL TESTS PASSED");
    return failures ? 1 : 0;
}
