#include "lidar.h"

#include <algorithm>
#include <thread>

namespace lidarsim {

// ---------------------------------------------------------------- presets
static std::vector<float> linearElevations(float lo, float hi, int n) {
    std::vector<float> e(n);
    for (int i = 0; i < n; ++i) e[i] = lo + (hi - lo) * i / (n - 1);
    return e;
}

SensorModel SensorModel::vlp16() {
    SensorModel m;
    m.name = "vlp16";
    m.elevationDeg = linearElevations(-15.0f, 15.0f, 16);
    m.azimuthSteps = 1800;
    m.maxRange = 100.0f;
    m.rangeNoiseSigma = 0.03f;
    return m;
}

SensorModel SensorModel::hdl32e() {
    SensorModel m;
    m.name = "hdl32e";
    m.elevationDeg = linearElevations(-30.67f, 10.67f, 32);
    m.azimuthSteps = 1800;
    m.maxRange = 100.0f;
    m.rangeNoiseSigma = 0.02f;
    return m;
}

SensorModel SensorModel::hdl64e() {
    SensorModel m;
    m.name = "hdl64e";
    m.elevationDeg = linearElevations(-24.9f, 2.0f, 64);
    m.azimuthSteps = 2000;
    m.maxRange = 120.0f;
    m.rangeNoiseSigma = 0.02f;
    return m;
}

bool SensorModel::byName(const std::string& name, SensorModel& out) {
    if (name == "vlp16") out = vlp16();
    else if (name == "hdl32e") out = hdl32e();
    else if (name == "hdl64e") out = hdl64e();
    else return false;
    return true;
}

// ---------------------------------------------------------------- RNG (splitmix64)
namespace {
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next() {
        uint64_t z = (s += 0x9E3779B97F4A7C15ULL);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    float uniform() { return (next() >> 40) * (1.0f / 16777216.0f); }  // [0,1)
    float gauss() {
        float u1 = std::max(uniform(), 1e-7f), u2 = uniform();
        return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * kPi * u2);
    }
};

uint64_t mix(uint64_t a, uint64_t b) {
    Rng r(a * 0x9E3779B97F4A7C15ULL ^ (b + 0x632BE59BD9B4E019ULL));
    return r.next();
}
}  // namespace

// ---------------------------------------------------------------- scan
std::vector<Point> scan(const Scene& scene, const SensorModel& model, const Pose& pose,
                        const ScanOptions& opt) {
    const Mat3 R = pose.rotation();
    const int nCh = model.channels();
    const int nAz = model.azimuthSteps;
    const float period = 1.0f / model.rateHz;

    // Precompute per-channel sin/cos of elevation.
    std::vector<float> sinE(nCh), cosE(nCh);
    for (int c = 0; c < nCh; ++c) {
        sinE[c] = std::sin(deg2rad(model.elevationDeg[c]));
        cosE[c] = std::cos(deg2rad(model.elevationDeg[c]));
    }

    int nThreads = opt.threads > 0 ? opt.threads
                                   : static_cast<int>(std::max(1u, std::thread::hardware_concurrency()));
    nThreads = std::min(nThreads, nAz);
    std::vector<std::vector<Point>> parts(nThreads);

    auto worker = [&](int tid) {
        int a0 = static_cast<int>(static_cast<int64_t>(nAz) * tid / nThreads);
        int a1 = static_cast<int>(static_cast<int64_t>(nAz) * (tid + 1) / nThreads);
        std::vector<Point>& out = parts[tid];
        out.reserve(static_cast<size_t>(a1 - a0) * nCh);
        for (int a = a0; a < a1; ++a) {
            // Per-firing RNG => result independent of how steps are split among threads.
            Rng rng(mix(mix(opt.seed, static_cast<uint64_t>(opt.frame) * 256 + opt.sensorId),
                        static_cast<uint64_t>(a)));
            float az = 2.0f * kPi * a / nAz;
            float ca = std::cos(az), sa = std::sin(az);
            // The sensor keeps moving while the head spins: each firing has its own origin / heading.
            float tFire = period * a / nAz;
            Vec3 origin = pose.position + opt.velocity * tFire;
            Mat3 Ra = (opt.yawRateDegPerSec != 0.0f)
                          ? rotationZYX(pose.yawDeg + opt.yawRateDegPerSec * tFire, pose.pitchDeg, pose.rollDeg)
                          : R;
            for (int c = 0; c < nCh; ++c) {
                Vec3 dLocal{cosE[c] * ca, cosE[c] * sa, sinE[c]};
                Vec3 dWorld = Ra * dLocal;
                Ray ray{origin, dWorld};
                Hit hit;
                if (!scene.trace(ray, model.maxRange, opt.ignoreObject, hit)) continue;
                float range = hit.t + model.rangeNoiseSigma * rng.gauss();
                if (range < model.minRange || range > model.maxRange) continue;
                if (rng.uniform() < model.dropout) continue;
                float cosInc = std::max(0.0f, -dot(hit.normal, dWorld));
                float refl = scene.materials[hit.material].reflectivity;
                Point p;
                p.local = dLocal * range;
                p.world = origin + dWorld * range;
                p.intensity = std::min(1.0f, refl * cosInc);
                p.range = range;
                p.time = tFire;
                p.sensor = static_cast<uint8_t>(opt.sensorId);
                p.label = static_cast<uint8_t>(std::min(hit.material, 255));
                p.instance = hit.instance;
                out.push_back(p);
            }
        }
    };

    if (nThreads == 1) {
        worker(0);
    } else {
        std::vector<std::thread> pool;
        for (int t = 0; t < nThreads; ++t) pool.emplace_back(worker, t);
        for (auto& th : pool) th.join();
    }

    std::vector<Point> all;
    size_t total = 0;
    for (auto& p : parts) total += p.size();
    all.reserve(total);
    for (auto& p : parts) all.insert(all.end(), p.begin(), p.end());
    return all;
}

}  // namespace lidarsim
