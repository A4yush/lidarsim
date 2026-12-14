// v2x.h - the V2X (cooperative perception) layer: what is sent, over which link, and what the receiver gains.
//
// Pipeline for one frame (receiver = ego vehicle, senders = other vehicles / roadside units):
//   sender cloud --voxelDownsample--> payload size --simulateTransmission--> usable at the receiver?
//   early fusion: usable clouds are merged with the ego cloud, then objects are detected
//   late fusion : each sender detects objects itself and sends only the detections
// Detection is a simple evidence proxy computed from the ground truth instance ids (it is NOT a real
// detector): an object counts as detected if the receiver holds at least detectMin pieces of evidence on it.
// Evidence = occupied voxels of size detectVoxel (default), so two sensors looking at the same surface are
// not double counted; with detectVoxel = 0 it is the plain number of lidar points.
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "lidar.h"
#include "rng.h"

namespace lidarsim {

// Packs the 0.5 m (or any size) voxel that contains p into one 64-bit key (21 bits per axis).
inline uint64_t voxelKey(Vec3 p, float size) {
    auto q = [&](float v) {
        return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v / size)) + (1 << 20)) & 0x1FFFFF;
    };
    return (q(p.x) << 42) | (q(p.y) << 21) | q(p.z);
}

// Keeps the first point of every occupied voxel (by world position). voxel <= 0 returns the cloud unchanged.
std::vector<Point> voxelDownsample(const std::vector<Point>& pts, float voxel);

// Number of points per ground truth instance id (points with instance < 0 are ignored).
std::map<int, size_t> countByInstance(const std::vector<Point>& pts);

// Evidence per object: instance id -> sorted unique keys. With detectVoxel > 0 a key is the occupied voxel
// that contains a point (so repeated or overlapping measurements of a surface count once); with
// detectVoxel <= 0 every point is its own key (sourceTag keeps keys of different clouds apart).
using Evidence = std::map<int, std::vector<uint64_t>>;
Evidence buildEvidence(const std::vector<Point>& pts, float detectVoxel, uint64_t sourceTag);

// ------------------------------------------------------------------ communication model
struct LinkModel {
    float bandwidthMbps = 20.0f;  // usable link rate for ONE sender -> receiver link (links are independent)
    float latencyMs = 10.0f;      // fixed delay (propagation + processing)
    float jitterMs = 3.0f;        // extra random delay, |Gaussian| with this sigma
    float lossPerPacket = 0.001f; // probability that one packet is lost
    int mtuBytes = 1400;          // payload per packet
    float deadlineMs = 100.0f;    // data arriving later than this is useless (one frame period)
};

struct PayloadModel {
    int bytesPerPoint = 7;       // quantised point: 3 x 16-bit position + 8-bit intensity (no entropy coding)
    int headerBytes = 64;        // per message: pose, timestamp, ids
    int bytesPerDetection = 48;  // per detected object: id, class, box centre, size, yaw
};

struct Transmission {
    size_t bytes = 0;
    int packets = 0;
    float latencyMs = 0;
    bool delivered = false;  // every packet arrived (no retransmission)
    bool onTime = false;     // latency <= deadline
    bool usable() const { return delivered && onTime; }
};

// Latency = fixed + |jitter| + bytes / bandwidth. A message is delivered only if ALL its packets survive:
// P(delivered) = (1 - loss)^packets (UDP-like, no retransmission). Always consumes the same random draws.
Transmission simulateTransmission(size_t bytes, const LinkModel& link, Rng& rng);

// ------------------------------------------------------------------ evaluation
struct ObjectInfo {
    int instance;
    std::string name, cls;
    Vec3 center;
};

struct V2XConfig {
    float voxel = 0.3f;     // downsampling voxel (m); 0 = send every point
    LinkModel link;
    PayloadModel payload;
    int detectMin = 10;        // detection proxy: object detected with at least this much evidence
    float detectVoxel = 0.3f;  // evidence unit: occupied voxels of this size (0 = count raw points)
    float roi = 60.0f;      // objects within this horizontal distance of the ego car are evaluated
    uint64_t seed = 1;      // network randomness
};

struct FrameInput {
    int frame = 0;
    Vec3 egoPos;
    const std::vector<Point>* ego = nullptr;
    std::vector<const std::vector<Point>*> senders;      // full-resolution clouds of the senders
    std::vector<const std::vector<Point>*> sendersDown;  // optional: already downsampled (same order); speeds up sweeps
    // Optional precomputed evidence (speeds up sweeps). Same order as senders; null / missing = compute here.
    const Evidence* egoEvidence = nullptr;
    std::vector<const Evidence*> sendersEvidence;      // of the full-resolution clouds
    std::vector<const Evidence*> sendersDownEvidence;  // of the downsampled clouds
    std::vector<ObjectInfo> objects;                     // annotated objects, ego car excluded
};

struct V2XResult {
    int objects = 0;  // evaluated objects (inside the ROI)
    int detEgo = 0, detEarly = 0, detLate = 0, detIdeal = 0;
    size_t earlyBytes = 0, lateBytes = 0;
    int earlySent = 0, earlyUsable = 0, lateSent = 0, lateUsable = 0;
    float meanLatencyMs = 0;     // mean latency of the early-fusion messages
    std::vector<Point> fused;    // ego + usable downsampled sender clouds (only if keepFused)
};

// detEgo   : ego alone
// detEarly : ego + usable downsampled sender clouds
// detLate  : ego detections + usable sender detection lists
// detIdeal : ego + full sender clouds, no network (upper bound)
V2XResult evaluateFrame(const FrameInput& in, const V2XConfig& cfg, bool keepFused);

}  // namespace lidarsim
