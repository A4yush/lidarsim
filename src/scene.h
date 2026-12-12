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
    int material = 0;  // index into Scene::materials; also used as the semantic class label
    int instance = -1; // which object this triangle belongs to (-1 = unlabelled)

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
    int id = 0;  // instance id; also used so a sensor can ignore the vehicle that carries it
    std::vector<Triangle> tris;
    AABB box;
};

struct Hit {
    float t = 0;
    Vec3 normal;       // unit, facing the ray origin
    int material = 0;  // semantic class
    int object = -1;   // -1 = static geometry, otherwise DynObject::id
    int instance = -1; // instance id of the triangle that was hit (-1 = unlabelled)
};

class Scene {
public:
    std::vector<Material> materials;
    std::vector<Triangle> statics;
    std::vector<DynObject> dynamics;

    int addMaterial(const std::string& name, float reflectivity);
    int findMaterial(const std::string& name) const;  // -1 if not found

    // Allocates a new unique instance id (objects that should be told apart in the labels).
    int newInstance() { return nextInstance_++; }

    // Geometry helpers (append to a triangle list). instance = -1 means unlabelled.
    static void addBox(std::vector<Triangle>& out, Vec3 center, Vec3 size, float yawDeg, int material,
                       int instance = -1);
    static void addQuad(std::vector<Triangle>& out, Vec3 a, Vec3 b, Vec3 c, Vec3 d, int material,
                        int instance = -1);

    // Wavefront OBJ. Reads v, f, o/g (each starts a new instance), usemtl (material by name) and
    // mtllib (reflectivity = mean of Kd). Faces are fan-triangulated. Returns the triangle count.
    size_t loadOBJ(const std::string& path, int defaultMaterial, float scale = 1.0f, Vec3 offset = {});

    void buildStatic();  // call after the static triangles are final
    void clearDynamics() { dynamics.clear(); }
    // Adds a moving object. id < 0 allocates a new instance id; pass a fixed id (from newInstance())
    // to keep the same id from frame to frame. All its triangles get this instance id.
    int addDynamic(std::vector<Triangle> tris, int id = -1);

    // Closest intersection over static + dynamic geometry. ignoreObject: dynamic id to skip (or -1).
    bool trace(const Ray& r, float tmax, int ignoreObject, Hit& hit) const;

private:
    BVH bvh_;
    int nextInstance_ = 0;
};

}  // namespace lidarsim
