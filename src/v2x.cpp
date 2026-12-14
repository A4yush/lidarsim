#include "v2x.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>
#include <unordered_set>

namespace lidarsim {

std::vector<Point> voxelDownsample(const std::vector<Point>& pts, float voxel) {
    if (voxel <= 0.0f) return pts;
    std::unordered_set<uint64_t> seen;
    seen.reserve(pts.size() / 2 + 16);
    std::vector<Point> out;
    out.reserve(pts.size() / 2 + 16);
    for (const Point& p : pts)
        if (seen.insert(voxelKey(p.world, voxel)).second) out.push_back(p);
    return out;
}

std::map<int, size_t> countByInstance(const std::vector<Point>& pts) {
    std::map<int, size_t> c;
    for (const Point& p : pts)
        if (p.instance >= 0) c[p.instance]++;
    return c;
}

Transmission simulateTransmission(size_t bytes, const LinkModel& link, Rng& rng) {
    Transmission t;
    t.bytes = bytes;
    size_t mtu = static_cast<size_t>(std::max(1, link.mtuBytes));
    t.packets = static_cast<int>(std::max<size_t>(1, (bytes + mtu - 1) / mtu));
    float txMs = link.bandwidthMbps > 0 ? static_cast<float>(bytes) * 8.0f / (link.bandwidthMbps * 1e6f) * 1000.0f
                                        : 1e9f;
    float jitter = std::fabs(link.jitterMs * rng.gauss());
    float u = rng.uniform();
    t.latencyMs = link.latencyMs + jitter + txMs;
    float keep = std::min(1.0f, std::max(0.0f, 1.0f - link.lossPerPacket));
    t.delivered = u < std::pow(keep, static_cast<float>(t.packets));
    t.onTime = t.latencyMs <= link.deadlineMs;
    return t;
}

Evidence buildEvidence(const std::vector<Point>& pts, float detectVoxel, uint64_t sourceTag) {
    Evidence ev;
    for (size_t i = 0; i < pts.size(); ++i) {
        const Point& p = pts[i];
        if (p.instance < 0) continue;
        uint64_t key = detectVoxel > 0.0f ? voxelKey(p.world, detectVoxel) : (((sourceTag + 1) << 40) | i);
        ev[p.instance].push_back(key);
    }
    for (auto& kv : ev) {
        auto& v = kv.second;
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    }
    return ev;
}

namespace {
using KeyList = std::vector<uint64_t>;

const KeyList* findEvidence(const Evidence& e, int inst) {
    auto it = e.find(inst);
    return it == e.end() ? nullptr : &it->second;
}

// Number of distinct keys in the union of several sorted key lists.
size_t unionSize(const std::vector<const KeyList*>& lists) {
    KeyList acc, tmp;
    for (const KeyList* l : lists) {
        if (!l) continue;
        tmp.clear();
        std::set_union(acc.begin(), acc.end(), l->begin(), l->end(), std::back_inserter(tmp));
        acc.swap(tmp);
    }
    return acc.size();
}
}  // namespace

V2XResult evaluateFrame(const FrameInput& in, const V2XConfig& cfg, bool keepFused) {
    V2XResult r;
    const size_t need = static_cast<size_t>(std::max(1, cfg.detectMin));
    const size_t nSend = in.senders.size();

    // Objects that are evaluated: those within the ROI of the ego car.
    std::vector<int> roiObjs;
    for (const ObjectInfo& o : in.objects) {
        float dx = o.center.x - in.egoPos.x, dy = o.center.y - in.egoPos.y;
        if (dx * dx + dy * dy <= cfg.roi * cfg.roi) roiObjs.push_back(o.instance);
    }
    r.objects = static_cast<int>(roiObjs.size());

    // Evidence of the ego cloud and of every sender's full cloud (use the precomputed ones when given).
    Evidence egoLocal;
    const Evidence* egoEv = in.egoEvidence;
    if (!egoEv) {
        egoLocal = buildEvidence(*in.ego, cfg.detectVoxel, 0);
        egoEv = &egoLocal;
    }
    std::vector<Evidence> sendLocal(nSend);
    std::vector<const Evidence*> sendEv(nSend);
    for (size_t si = 0; si < nSend; ++si) {
        if (si < in.sendersEvidence.size() && in.sendersEvidence[si]) {
            sendEv[si] = in.sendersEvidence[si];
        } else {
            sendLocal[si] = buildEvidence(*in.senders[si], cfg.detectVoxel, si + 1);
            sendEv[si] = &sendLocal[si];
        }
    }

    for (int inst : roiObjs) r.detEgo += unionSize({findEvidence(*egoEv, inst)}) >= need ? 1 : 0;

    // Ideal: everything shared instantly and completely.
    for (int inst : roiObjs) {
        std::vector<const KeyList*> lists = {findEvidence(*egoEv, inst)};
        for (size_t si = 0; si < nSend; ++si) lists.push_back(findEvidence(*sendEv[si], inst));
        r.detIdeal += unionSize(lists) >= need ? 1 : 0;
    }

    // Early fusion: senders transmit downsampled point clouds.
    {
        if (keepFused) r.fused = *in.ego;
        float latSum = 0;
        const bool haveDown = in.sendersDown.size() == nSend;
        std::vector<std::vector<Point>> downLocal(nSend);
        std::vector<Evidence> downEvLocal(nSend);
        std::vector<const Evidence*> usableEv;
        for (size_t si = 0; si < nSend; ++si) {
            const std::vector<Point>* down;
            if (haveDown) {
                down = in.sendersDown[si];
            } else {
                downLocal[si] = voxelDownsample(*in.senders[si], cfg.voxel);
                down = &downLocal[si];
            }
            size_t bytes = static_cast<size_t>(cfg.payload.headerBytes) +
                           down->size() * static_cast<size_t>(cfg.payload.bytesPerPoint);
            Rng rng(mixSeed(mixSeed(cfg.seed, static_cast<uint64_t>(in.frame) * 16 + si), 0));
            Transmission tx = simulateTransmission(bytes, cfg.link, rng);
            r.earlyBytes += bytes;
            r.earlySent++;
            latSum += tx.latencyMs;
            if (tx.usable()) {
                r.earlyUsable++;
                if (si < in.sendersDownEvidence.size() && in.sendersDownEvidence[si]) {
                    usableEv.push_back(in.sendersDownEvidence[si]);
                } else {
                    downEvLocal[si] = buildEvidence(*down, cfg.detectVoxel, si + 1);
                    usableEv.push_back(&downEvLocal[si]);
                }
                if (keepFused) r.fused.insert(r.fused.end(), down->begin(), down->end());
            }
        }
        r.meanLatencyMs = nSend == 0 ? 0.0f : latSum / static_cast<float>(nSend);
        for (int inst : roiObjs) {
            std::vector<const KeyList*> lists = {findEvidence(*egoEv, inst)};
            for (const Evidence* e : usableEv) lists.push_back(findEvidence(*e, inst));
            r.detEarly += unionSize(lists) >= need ? 1 : 0;
        }
    }

    // Late fusion: senders detect objects themselves and send only the detection list.
    {
        std::set<int> known;
        for (const ObjectInfo& o : in.objects)
            if (unionSize({findEvidence(*egoEv, o.instance)}) >= need) known.insert(o.instance);
        for (size_t si = 0; si < nSend; ++si) {
            std::vector<int> list;
            for (const ObjectInfo& o : in.objects)
                if (unionSize({findEvidence(*sendEv[si], o.instance)}) >= need) list.push_back(o.instance);
            size_t bytes = static_cast<size_t>(cfg.payload.headerBytes) +
                           list.size() * static_cast<size_t>(cfg.payload.bytesPerDetection);
            Rng rng(mixSeed(mixSeed(cfg.seed, static_cast<uint64_t>(in.frame) * 16 + si), 1));
            Transmission tx = simulateTransmission(bytes, cfg.link, rng);
            r.lateBytes += bytes;
            r.lateSent++;
            if (tx.usable()) {
                r.lateUsable++;
                known.insert(list.begin(), list.end());
            }
        }
        for (int inst : roiObjs) r.detLate += known.count(inst) ? 1 : 0;
    }
    return r;
}

}  // namespace lidarsim
