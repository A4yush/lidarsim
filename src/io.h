// io.h - point cloud output (binary little-endian PLY)
#pragma once
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "lidar.h"

namespace lidarsim {

// Bytes per point if a point were transmitted raw: x,y,z,intensity as float32.
constexpr size_t kRawBytesPerPoint = 16;

// Writes x y z (float), intensity (float), sensor (uchar), label (uchar), instance (int).
// useLocal selects the sensor frame (raw measurement) instead of the world frame.
inline void writePLY(const std::string& path, const std::vector<Point>& pts, bool useLocal) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) throw std::runtime_error("cannot write " + path);
    std::fprintf(f,
                 "ply\nformat binary_little_endian 1.0\nelement vertex %zu\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 "property float intensity\nproperty uchar sensor\nproperty uchar label\nproperty int instance\nend_header\n",
                 pts.size());
    for (const Point& p : pts) {
        const Vec3& v = useLocal ? p.local : p.world;
        float rec[4] = {v.x, v.y, v.z, p.intensity};
        std::fwrite(rec, sizeof(float), 4, f);
        std::fwrite(&p.sensor, 1, 1, f);
        std::fwrite(&p.label, 1, 1, f);
        std::fwrite(&p.instance, sizeof(int32_t), 1, f);
    }
    std::fclose(f);
}

}  // namespace lidarsim
