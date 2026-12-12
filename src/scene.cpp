#include "scene.h"

#include <fstream>
#include <map>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace lidarsim {

// ---------------------------------------------------------------- BVH
static constexpr int kLeafSize = 4;

static AABB triBox(const Triangle& t) {
    AABB b;
    b.grow(t.v0);
    b.grow(t.v1());
    b.grow(t.v2());
    return b;
}

void BVH::build(const std::vector<Triangle>& tris) {
    nodes_.clear();
    idx_.resize(tris.size());
    std::iota(idx_.begin(), idx_.end(), 0);
    if (tris.empty()) return;
    nodes_.reserve(tris.size() / 2 + 8);
    nodes_.emplace_back();
    buildRec(0, 0, static_cast<int>(tris.size()), tris);
}

void BVH::buildRec(int node, int begin, int end, const std::vector<Triangle>& tris) {
    AABB box, cbox;
    for (int i = begin; i < end; ++i) {
        const Triangle& t = tris[idx_[i]];
        box.grow(triBox(t));
        cbox.grow((t.v0 + t.v1() + t.v2()) * (1.0f / 3.0f));
    }
    nodes_[node].box = box;
    int count = end - begin;
    Vec3 ext = cbox.mx - cbox.mn;
    if (count <= kLeafSize || (ext.x <= 0 && ext.y <= 0 && ext.z <= 0)) {
        nodes_[node].first = begin;
        nodes_[node].count = count;
        return;
    }
    int axis = (ext.x >= ext.y && ext.x >= ext.z) ? 0 : (ext.y >= ext.z ? 1 : 2);
    auto key = [&](int ti) {
        const Triangle& t = tris[ti];
        Vec3 c = (t.v0 + t.v1() + t.v2()) * (1.0f / 3.0f);
        return axis == 0 ? c.x : (axis == 1 ? c.y : c.z);
    };
    int mid = (begin + end) / 2;
    std::nth_element(idx_.begin() + begin, idx_.begin() + mid, idx_.begin() + end,
                     [&](int a, int b) { return key(a) < key(b); });
    int l = static_cast<int>(nodes_.size());
    nodes_.emplace_back();
    nodes_.emplace_back();
    nodes_[node].left = l;
    nodes_[node].count = 0;
    buildRec(l, begin, mid, tris);
    buildRec(l + 1, mid, end, tris);
}

bool BVH::intersect(const Ray& r, const std::vector<Triangle>& tris, float& tmax, int& hitTri) const {
    if (nodes_.empty()) return false;
    Vec3 inv{1.0f / r.d.x, 1.0f / r.d.y, 1.0f / r.d.z};
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;
    bool found = false;
    while (sp > 0) {
        const Node& n = nodes_[stack[--sp]];
        if (!n.box.hit(r.o, inv, tmax)) continue;
        if (n.count > 0) {
            for (int i = n.first; i < n.first + n.count; ++i) {
                float t;
                if (tris[idx_[i]].intersect(r, tmax, t)) {
                    tmax = t;
                    hitTri = idx_[i];
                    found = true;
                }
            }
        } else {
            stack[sp++] = n.left;
            stack[sp++] = n.left + 1;
        }
    }
    return found;
}

// ---------------------------------------------------------------- Scene
int Scene::addMaterial(const std::string& name, float reflectivity) {
    materials.push_back({name, reflectivity});
    return static_cast<int>(materials.size()) - 1;
}

int Scene::findMaterial(const std::string& name) const {
    for (size_t i = 0; i < materials.size(); ++i)
        if (materials[i].name == name) return static_cast<int>(i);
    return -1;
}

void Scene::addQuad(std::vector<Triangle>& out, Vec3 a, Vec3 b, Vec3 c, Vec3 d, int material, int instance) {
    out.push_back({a, b - a, c - a, material, instance});
    out.push_back({a, c - a, d - a, material, instance});
}

void Scene::addBox(std::vector<Triangle>& out, Vec3 center, Vec3 size, float yawDeg, int material,
                   int instance) {
    Mat3 R = rotationZYX(yawDeg, 0, 0);
    Vec3 h = size * 0.5f;
    Vec3 c[8];
    for (int i = 0; i < 8; ++i) {
        Vec3 p{(i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z};
        c[i] = center + R * p;
    }
    // faces as quads (corner indices follow the bit pattern x=1,y=2,z=4)
    static const int faces[6][4] = {{0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1},
                                    {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}};
    for (auto& f : faces) addQuad(out, c[f[0]], c[f[1]], c[f[2]], c[f[3]], material, instance);
}

// Reads 'newmtl' / 'Kd' lines of an MTL file: name -> mean of the diffuse colour (0..1).
static void readMtl(const std::string& path, std::map<std::string, float>& refl) {
    std::ifstream in(path);
    if (!in) return;  // a missing MTL is not fatal: unknown materials get reflectivity 0.5
    std::string line, current;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "newmtl") {
            ss >> current;
        } else if (tag == "Kd" && !current.empty()) {
            float r = 0.5f, g = 0.5f, b = 0.5f;
            ss >> r >> g >> b;
            refl[current] = std::min(1.0f, std::max(0.0f, (r + g + b) / 3.0f));
        }
    }
}

size_t Scene::loadOBJ(const std::string& path, int defaultMaterial, float scale, Vec3 offset) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("cannot open OBJ: " + path);
    size_t slash = path.find_last_of("/\\");
    std::string dir = (slash == std::string::npos) ? "" : path.substr(0, slash + 1);
    std::map<std::string, float> mtlRefl;
    std::vector<Vec3> verts;
    size_t before = statics.size();
    int material = defaultMaterial;
    int instance = newInstance();
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "v") {
            Vec3 v;
            ss >> v.x >> v.y >> v.z;
            verts.push_back(v * scale + offset);
        } else if (tag == "mtllib") {
            std::string file;
            ss >> file;
            readMtl(dir + file, mtlRefl);
        } else if (tag == "usemtl") {
            std::string name;
            ss >> name;
            int idx = findMaterial(name);
            if (idx < 0) {
                auto it = mtlRefl.find(name);
                idx = addMaterial(name, it != mtlRefl.end() ? it->second : 0.5f);
            }
            material = idx;
        } else if (tag == "o" || tag == "g") {
            instance = newInstance();
        } else if (tag == "f") {
            std::vector<int> ids;
            std::string tok;
            while (ss >> tok) {
                int i = std::stoi(tok.substr(0, tok.find('/')));
                ids.push_back(i > 0 ? i - 1 : static_cast<int>(verts.size()) + i);
            }
            for (size_t k = 2; k < ids.size(); ++k) {
                const Vec3& a = verts.at(ids[0]);
                const Vec3& b = verts.at(ids[k - 1]);
                const Vec3& c = verts.at(ids[k]);
                statics.push_back({a, b - a, c - a, material, instance});
            }
        }
    }
    return statics.size() - before;
}

void Scene::buildStatic() { bvh_.build(statics); }

int Scene::addDynamic(std::vector<Triangle> tris, int id) {
    DynObject o;
    o.id = (id >= 0) ? id : newInstance();
    for (auto& t : tris) {
        t.instance = o.id;
        o.box.grow(triBox(t));
    }
    o.tris = std::move(tris);
    dynamics.push_back(std::move(o));
    return dynamics.back().id;
}

bool Scene::trace(const Ray& r, float tmax, int ignoreObject, Hit& hit) const {
    const Triangle* best = nullptr;
    int bestObj = -1;
    int tri = -1;
    if (bvh_.intersect(r, statics, tmax, tri)) best = &statics[tri];

    Vec3 inv{1.0f / r.d.x, 1.0f / r.d.y, 1.0f / r.d.z};
    for (const DynObject& o : dynamics) {
        if (o.id == ignoreObject || !o.box.hit(r.o, inv, tmax)) continue;
        for (const Triangle& t : o.tris) {
            float tt;
            if (t.intersect(r, tmax, tt)) {
                tmax = tt;
                best = &t;
                bestObj = o.id;
            }
        }
    }
    if (!best) return false;
    Vec3 n = normalize(cross(best->e1, best->e2));
    if (dot(n, r.d) > 0) n = -n;
    hit.t = tmax;
    hit.normal = n;
    hit.material = best->material;
    hit.object = bestObj;
    hit.instance = best->instance;
    return true;
}

}  // namespace lidarsim
