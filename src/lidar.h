// lidar.h - spinning lidar sensor models and the scan routine
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "scene.h"
#include "vec.h"

namespace lidarsim {

// Describes a mechanically spinning multi-beam lidar.
struct SensorModel {
    std::string name;
    std::vector<float> elevationDeg;  // one entry per channel (beam), degrees, + = up
    int azimuthSteps = 1800;          // firings per revolution (horizontal resolution = 360/steps)
    float rateHz = 10.0f;             // revolutions per second (= frames per second)
    float minRange = 0.5f;            // metres
    float maxRange = 100.0f;          // metres
    float rangeNoiseSigma = 0.03f;    // Gaussian range noise, metres (1 sigma)
    float dropout = 0.01f;            // probability a valid return is lost

    int channels() const { return static_cast<int>(elevationDeg.size()); }
    int raysPerFrame() const { return channels() * azimuthSteps; }

    // Presets. Elevation tables are linear approximations of the datasheet values
    // (VLP-16 is exact: -15..+15 deg in 2 deg steps).
    static SensorModel vlp16();
    static SensorModel hdl32e();
    static SensorModel hdl64e();
    static bool byName(const std::string& name, SensorModel& out);
};

struct Pose {
    Vec3 position;
    float yawDeg = 0, pitchDeg = 0, rollDeg = 0;
    Mat3 rotation() const { return rotationZYX(yawDeg, pitchDeg, rollDeg); }
};

struct Point {
    Vec3 world;       // true position of the hit in the world frame
    Vec3 local;       // raw measurement: range x beam direction in the sensor frame AT FIRING TIME
    float intensity;  // 0..1
    float range;      // metres (noisy)
    float time;       // seconds since the start of the sweep
    uint8_t sensor;   // sensor id
    uint8_t label;    // ground truth semantic class (= material index)
    int32_t instance; // ground truth object id (-1 = unlabelled)
};

struct ScanOptions {
    uint64_t seed = 1;
    int frame = 0;
    int threads = 0;          // 0 = hardware concurrency
    int ignoreObject = -1;    // dynamic object id carrying the sensor (its own body is not hit)
    int sensorId = 0;
    // Sensor motion during the sweep (world frame, constant over one sweep). Firing k happens at
    // t = k / (steps * rate), when the sensor is at position + velocity * t, heading yaw + yawRate * t.
    // Other objects are frozen during a sweep.
    Vec3 velocity;
    float yawRateDegPerSec = 0.0f;
};

// One full 360 degree sweep. Deterministic for a given (seed, frame, sensorId), independent of thread count.
std::vector<Point> scan(const Scene& scene, const SensorModel& model, const Pose& pose,
                        const ScanOptions& opt);

}  // namespace lidarsim
