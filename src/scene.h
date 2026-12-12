// scene.h - triangle scene: static geometry (BVH) + dynamic objects (per-frame)
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "vec.h"

namespace lidarsim {

struct Material {
    std::string name;
    float reflectivity;  // 0..1, diffuse (Lambertian) reflectance at the lidar wavelength
};

struct Triangle {
    Vec3 v0, e1, e2;  // vertex 0 and two edges
    int material = 0;

    Vec3 v1() const { return v0 + e1; }
    Vec3 v2() const { return v0 + e2; }

    // Moller-Trumbore, double sided. Returns true and t if 1e-4 < t < tmax.
    bool intersect(const Ray& r, float tmax, float& t) const {
        Vec3 p = cross(r.d, e2);
        float det = dot(e1, p);
        if (std::fabs(det) < 1e-9f) return false;
        float inv = 1.0f / det;
        Vec3 s = r.o - v0;
        float u = dot(s, p) * inv;
        if (u < 0.0f || u > 1.0f) return false;
        Vec3 q = cross(s, e1);
        float v = dot(r.d, q) * inv;
        if (v < 0.0f || u + v > 1.0f) return false;
        float tt = dot(e2, q) * inv;
        if (tt < 1e-4f || tt >= tmax) return false;
        t = tt;
        return true;
    }
};

// Bounding volume hierarchy over a triangle list (median split on longest centroid axis).
class BVH {
public:
    void build(const std::vector<Triangle>& tris);
    // Closest hit with t < tmax. On success updates tmax and hitTri (index into tris).
    bool intersect(const Ray& r, const std::vector<Triangle>& tris, float& tmax, int& hitTri) const;
    size_t nodeCount() const { return nodes_.size(); }

private:
    struct Node {
        AABB box;
        int left = 0;   // internal: index of left child (right = left + 1)
        int first = 0;  // leaf: first index into idx_
        int count = 0;  // leaf if > 0
    };
    void buildRec(int node, int begin, int end, const std::vector<Triangle>& tris);
    std::vector<Node> nodes_;
    std::vector<int> idx_;
};

struct DynObject {
    int id = 0;  // unique id so a sensor can ignore the vehicle that carries it
    std::vector<Triangle> tris;
    AABB box;
};

struct Hit {
    float t = 0;
    Vec3 normal;     // unit, facing the ray origin
    int material = 0;
    int object = -1;  // -1 = static geometry, otherwise DynObject::id
};

class Scene {
public:
    std::vector<Material> materials;
    std::vector<Triangle> statics;
    std::vector<DynObject> dynamics;

    int addMaterial(const std::string& name, float reflectivity);

    // Geometry helpers (append to a triangle list).
    static void addBox(std::vector<Triangle>& out, Vec3 center, Vec3 size, float yawDeg, int material);
    static void addQuad(std::vector<Triangle>& out, Vec3 a, Vec3 b, Vec3 c, Vec3 d, int material);
    // Wavefront OBJ: 'v' and 'f' lines only (faces are fan-triangulated). Returns triangle count.
    size_t loadOBJ(const std::string& path, int material, float scale = 1.0f, Vec3 offset = {});

    void buildStatic();  // call after the static triangles are final
    void clearDynamics() { dynamics.clear(); }
    int addDynamic(std::vector<Triangle> tris);  // returns the new object id

    // Closest intersection over static + dynamic geometry. ignoreObject: dynamic id to skip (or -1).
    bool trace(const Ray& r, float tmax, int ignoreObject, Hit& hit) const;

private:
    BVH bvh_;
    int nextObjectId_ = 0;
};

}  // namespace lidarsim
