// vec.h - minimal float vector / matrix math for lidarsim
#pragma once
#include <algorithm>
#include <cmath>

namespace lidarsim {

constexpr float kPi = 3.14159265358979323846f;
inline float deg2rad(float d) { return d * kPi / 180.0f; }

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(float s, Vec3 a) { return a * s; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec3 a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(Vec3 a) {
    float l = length(a);
    return l > 0 ? a * (1.0f / l) : a;
}

// Row-major 3x3 rotation matrix.
struct Mat3 {
    float m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    Vec3 operator*(Vec3 v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
                m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    // For a rotation matrix the transpose is the inverse.
    Mat3 transposed() const {
        Mat3 t;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) t.m[i][j] = m[j][i];
        return t;
    }
};

inline Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            r.m[i][j] = 0;
            for (int k = 0; k < 3; ++k) r.m[i][j] += a.m[i][k] * b.m[k][j];
        }
    return r;
}

// R = Rz(yaw) * Ry(pitch) * Rx(roll); angles in degrees.
// Convention: x forward, y left, z up. Positive yaw turns left (CCW seen from above).
inline Mat3 rotationZYX(float yawDeg, float pitchDeg, float rollDeg) {
    float cy = std::cos(deg2rad(yawDeg)), sy = std::sin(deg2rad(yawDeg));
    float cp = std::cos(deg2rad(pitchDeg)), sp = std::sin(deg2rad(pitchDeg));
    float cr = std::cos(deg2rad(rollDeg)), sr = std::sin(deg2rad(rollDeg));
    Mat3 rz, ry, rx;
    rz.m[0][0] = cy; rz.m[0][1] = -sy; rz.m[1][0] = sy; rz.m[1][1] = cy;
    ry.m[0][0] = cp; ry.m[0][2] = sp;  ry.m[2][0] = -sp; ry.m[2][2] = cp;
    rx.m[1][1] = cr; rx.m[1][2] = -sr; rx.m[2][1] = sr; rx.m[2][2] = cr;
    return rz * ry * rx;
}

struct Ray {
    Vec3 o, d;  // d must be normalized
};

struct AABB {
    Vec3 mn{1e30f, 1e30f, 1e30f}, mx{-1e30f, -1e30f, -1e30f};
    void grow(Vec3 p) {
        mn = {std::min(mn.x, p.x), std::min(mn.y, p.y), std::min(mn.z, p.z)};
        mx = {std::max(mx.x, p.x), std::max(mx.y, p.y), std::max(mx.z, p.z)};
    }
    void grow(const AABB& b) { grow(b.mn); grow(b.mx); }
    // Slab test. inv = 1/direction. Returns true if the ray enters the box within (0, tmax).
    bool hit(Vec3 o, Vec3 inv, float tmax) const {
        float t0 = 0, t1 = tmax;
        float a = (mn.x - o.x) * inv.x, b = (mx.x - o.x) * inv.x;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
        if (t0 > t1) return false;
        a = (mn.y - o.y) * inv.y; b = (mx.y - o.y) * inv.y;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
        if (t0 > t1) return false;
        a = (mn.z - o.z) * inv.z; b = (mx.z - o.z) * inv.z;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a); t1 = std::min(t1, b);
        return t0 <= t1;
    }
};

}  // namespace lidarsim
