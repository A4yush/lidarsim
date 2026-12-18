// dataset.cpp - PLY reader and dataset folder loader
#include "dataset.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>

namespace lidarsim {

namespace fs = std::filesystem;

namespace {

enum class PType { I8, U8, I16, U16, I32, U32, F32, F64 };

bool parseType(const std::string& t, PType& out, size_t& size) {
    static const std::map<std::string, std::pair<PType, size_t>> table = {
        {"char", {PType::I8, 1}},    {"int8", {PType::I8, 1}},     {"uchar", {PType::U8, 1}},
        {"uint8", {PType::U8, 1}},   {"short", {PType::I16, 2}},   {"int16", {PType::I16, 2}},
        {"ushort", {PType::U16, 2}}, {"uint16", {PType::U16, 2}},  {"int", {PType::I32, 4}},
        {"int32", {PType::I32, 4}},  {"uint", {PType::U32, 4}},    {"uint32", {PType::U32, 4}},
        {"float", {PType::F32, 4}},  {"float32", {PType::F32, 4}}, {"double", {PType::F64, 8}},
        {"float64", {PType::F64, 8}}};
    auto it = table.find(t);
    if (it == table.end()) return false;
    out = it->second.first;
    size = it->second.second;
    return true;
}

double readBinary(const unsigned char* p, PType t) {
    switch (t) {
        case PType::I8: { int8_t v; std::memcpy(&v, p, 1); return v; }
        case PType::U8: return p[0];
        case PType::I16: { int16_t v; std::memcpy(&v, p, 2); return v; }
        case PType::U16: { uint16_t v; std::memcpy(&v, p, 2); return v; }
        case PType::I32: { int32_t v; std::memcpy(&v, p, 4); return v; }
        case PType::U32: { uint32_t v; std::memcpy(&v, p, 4); return v; }
        case PType::F32: { float v; std::memcpy(&v, p, 4); return v; }
        case PType::F64: { double v; std::memcpy(&v, p, 8); return v; }
    }
    return 0;
}

struct Prop {
    std::string name;
    PType type;
    size_t size;
    size_t offset;
};

// Column index by header name; throws if a required column is missing.
struct CsvHeader {
    std::map<std::string, size_t> col;
    void parse(const std::string& line) {
        std::stringstream ss(line);
        std::string c;
        size_t i = 0;
        while (std::getline(ss, c, ',')) {
            while (!c.empty() && (c.back() == '\r' || c.back() == ' ')) c.pop_back();
            col[c] = i++;
        }
    }
    size_t at(const std::string& name, const std::string& file) const {
        auto it = col.find(name);
        if (it == col.end()) throw std::runtime_error(file + ": missing column '" + name + "'");
        return it->second;
    }
};

std::vector<std::string> splitCsv(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string c;
    while (std::getline(ss, c, ',')) {
        while (!c.empty() && (c.back() == '\r' || c.back() == ' ')) c.pop_back();
        out.push_back(c);
    }
    return out;
}

float toF(const std::string& s) { return std::strtof(s.c_str(), nullptr); }
int toI(const std::string& s) { return static_cast<int>(std::strtol(s.c_str(), nullptr, 10)); }

}  // namespace

std::vector<Point> readPLY(const std::string& path, int defaultSensor) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot open " + path);

    // ---- header
    std::string line;
    std::getline(in, line);
    if (line.rfind("ply", 0) != 0) throw std::runtime_error(path + ": not a PLY file");
    bool binary = false, ascii = false, inVertex = false, vertexSeen = false;
    size_t count = 0, stride = 0;
    std::vector<Prop> props;
    while (std::getline(in, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        std::stringstream ss(line);
        std::string kw;
        ss >> kw;
        if (kw == "format") {
            std::string f;
            ss >> f;
            binary = f == "binary_little_endian";
            ascii = f == "ascii";
            if (!binary && !ascii) throw std::runtime_error(path + ": unsupported PLY format '" + f + "'");
        } else if (kw == "element") {
            std::string name;
            size_t n = 0;
            ss >> name >> n;
            if (vertexSeen && name != "vertex") break;  // later elements (faces...) are ignored
            inVertex = name == "vertex";
            if (inVertex) {
                if (!props.empty()) throw std::runtime_error(path + ": vertex must be the first element");
                count = n;
                vertexSeen = true;
            } else if (!vertexSeen && n > 0) {
                throw std::runtime_error(path + ": vertex must be the first element");
            }
        } else if (kw == "property" && inVertex) {
            std::string type, name;
            ss >> type >> name;
            if (type == "list") throw std::runtime_error(path + ": list properties in vertex are not supported");
            Prop p;
            if (!parseType(type, p.type, p.size)) throw std::runtime_error(path + ": unknown type '" + type + "'");
            p.name = name;
            p.offset = stride;
            stride += p.size;
            props.push_back(p);
        } else if (kw == "end_header") {
            break;
        }
    }
    if (!vertexSeen) throw std::runtime_error(path + ": no vertex element");

    int ix = -1, iy = -1, iz = -1, ii = -1, is = -1, il = -1, iins = -1;
    for (size_t k = 0; k < props.size(); ++k) {
        const std::string& n = props[k].name;
        int kk = static_cast<int>(k);
        if (n == "x") ix = kk;
        else if (n == "y") iy = kk;
        else if (n == "z") iz = kk;
        else if (n == "intensity" || n == "scalar_intensity") ii = kk;
        else if (n == "sensor") is = kk;
        else if (n == "label" || n == "scalar_label") il = kk;
        else if (n == "instance" || n == "scalar_instance") iins = kk;
    }
    if (ix < 0 || iy < 0 || iz < 0) throw std::runtime_error(path + ": x, y, z properties required");

    std::vector<Point> pts(count);
    std::vector<double> vals(props.size());
    std::vector<unsigned char> buf;
    if (binary) {
        buf.resize(count * stride);
        in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
        if (static_cast<size_t>(in.gcount()) != buf.size()) throw std::runtime_error(path + ": file is truncated");
    }
    for (size_t i = 0; i < count; ++i) {
        if (binary) {
            const unsigned char* rec = buf.data() + i * stride;
            for (size_t k = 0; k < props.size(); ++k) vals[k] = readBinary(rec + props[k].offset, props[k].type);
        } else {
            for (size_t k = 0; k < props.size(); ++k)
                if (!(in >> vals[k])) throw std::runtime_error(path + ": file is truncated");
        }
        Point& p = pts[i];
        p = Point{};
        p.world = {static_cast<float>(vals[ix]), static_cast<float>(vals[iy]), static_cast<float>(vals[iz])};
        p.intensity = ii >= 0 ? static_cast<float>(vals[ii]) : 0.0f;
        p.sensor = static_cast<uint8_t>(is >= 0 ? vals[is] : defaultSensor);
        p.label = static_cast<uint8_t>(il >= 0 ? vals[il] : 0);
        p.instance = iins >= 0 ? static_cast<int32_t>(vals[iins]) : -1;
    }
    return pts;
}

Dataset loadDataset(const std::string& dirStr, int maxFrames) {
    const fs::path dir(dirStr);
    if (!fs::is_directory(dir)) throw std::runtime_error("dataset folder not found: " + dirStr);
    Dataset ds;

    // ---- dataset.txt (optional: older lidarsim output folders do not have it)
    std::string coords = "world";
    {
        std::ifstream meta(dir / "dataset.txt");
        std::string line;
        while (std::getline(meta, line)) {
            if (!line.empty() && line.back() == '\r') line.pop_back();
            std::stringstream ss(line);
            std::string key, value;
            ss >> key;
            std::getline(ss >> std::ws, value);
            if (key == "rate_hz") ds.rateHz = toF(value);
            else if (key == "ego_instance") ds.egoInstance = toI(value);
            else if (key == "coordinates") coords = value;
            else if (key == "source") ds.source = value;
        }
    }
    if (coords != "world")
        throw std::runtime_error("dataset.txt says 'coordinates " + coords +
                                 "': only world-frame clouds can be fused (do not record with --local)");
    if (ds.rateHz <= 0) ds.rateHz = 10.0f;

    // ---- poses.csv: defines frames and sensors
    std::map<int, FrameData> byFrame;
    {
        const std::string file = (dir / "poses.csv").string();
        std::ifstream in(file);
        if (!in) throw std::runtime_error("missing " + file);
        std::string line;
        std::getline(in, line);
        CsvHeader h;
        h.parse(line);
        size_t cF = h.at("frame", file), cS = h.at("sensor_id", file), cN = h.at("name", file), cX = h.at("x", file),
               cY = h.at("y", file), cZ = h.at("z", file), cYaw = h.at("yaw_deg", file),
               cP = h.at("pitch_deg", file), cR = h.at("roll_deg", file);
        while (std::getline(in, line)) {
            if (line.empty() || line == "\r") continue;
            auto c = splitCsv(line);
            if (c.size() <= std::max({cF, cS, cN, cX, cY, cZ, cYaw, cP, cR}))
                throw std::runtime_error(file + ": short line '" + line + "'");
            int f = toI(c[cF]), s = toI(c[cS]);
            if (s < 0 || s > 254) throw std::runtime_error(file + ": sensor_id must be 0..254");
            FrameData& fd = byFrame[f];
            fd.frame = f;
            fd.time = static_cast<float>(f) / ds.rateHz;
            size_t si = static_cast<size_t>(s);
            if (fd.names.size() <= si) {
                fd.names.resize(si + 1);
                fd.poses.resize(si + 1);
            }
            fd.names[si] = c[cN];
            fd.poses[si] = Pose{{toF(c[cX]), toF(c[cY]), toF(c[cZ])}, toF(c[cYaw]), toF(c[cP]), toF(c[cR])};
        }
    }
    if (byFrame.empty()) throw std::runtime_error("poses.csv has no frames");

    // ---- gt_boxes.csv: objects per frame
    {
        const std::string file = (dir / "gt_boxes.csv").string();
        std::ifstream in(file);
        if (!in) throw std::runtime_error("missing " + file);
        std::string line;
        std::getline(in, line);
        CsvHeader h;
        h.parse(line);
        size_t cF = h.at("frame", file), cI = h.at("instance", file), cN = h.at("name", file),
               cC = h.at("class", file), cX = h.at("cx", file), cY = h.at("cy", file), cZ = h.at("cz", file);
        while (std::getline(in, line)) {
            if (line.empty() || line == "\r") continue;
            auto c = splitCsv(line);
            if (c.size() <= std::max({cF, cI, cN, cC, cX, cY, cZ}))
                throw std::runtime_error(file + ": short line '" + line + "'");
            auto it = byFrame.find(toI(c[cF]));
            if (it == byFrame.end()) continue;
            int inst = toI(c[cI]);
            if (inst == ds.egoInstance || c[cN] == "ego_car") continue;  // the receiver does not detect itself
            it->second.objects.push_back({inst, c[cN], c[cC], {toF(c[cX]), toF(c[cY]), toF(c[cZ])}});
        }
    }

    // ---- clouds
    for (auto& kv : byFrame) {
        if (maxFrames > 0 && static_cast<int>(ds.frames.size()) >= maxFrames) break;
        FrameData& fd = kv.second;
        if (fd.names.empty() || fd.names[0].empty())
            throw std::runtime_error("frame " + std::to_string(fd.frame) + ": no sensor with sensor_id 0 (ego)");
        fd.clouds.resize(fd.names.size());
        for (size_t s = 0; s < fd.names.size(); ++s) {
            if (fd.names[s].empty())
                throw std::runtime_error("frame " + std::to_string(fd.frame) + ": sensor ids must be 0,1,2,... without gaps");
            char fn[512];
            std::snprintf(fn, sizeof fn, "frame_%04d_%s.ply", fd.frame, fd.names[s].c_str());
            fd.clouds[s] = readPLY((dir / fn).string(), static_cast<int>(s));
            // Recover the sensor-frame measurement from the pose (needed only for range statistics).
            const Pose& pose = fd.poses[s];
            Mat3 R = pose.rotation();
            for (Point& p : fd.clouds[s]) {
                Vec3 d = p.world - pose.position;
                p.local = R.transposed() * d;
                p.range = length(d);
            }
        }
        ds.frames.push_back(std::move(fd));
    }
    return ds;
}

}  // namespace lidarsim
