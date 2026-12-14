// rng.h - small deterministic random number generator shared by the sensor and the network model
#pragma once
#include <cmath>
#include <cstdint>

#include "vec.h"

namespace lidarsim {

// splitmix64: tiny, fast, good enough for noise, dropout and packet loss; identical on every platform.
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
    float gauss() {                                                       // Box-Muller
        float u1 = std::max(uniform(), 1e-7f), u2 = uniform();
        return std::sqrt(-2.0f * std::log(u1)) * std::cos(2.0f * kPi * u2);
    }
};

// Hashes two numbers into one seed, so every (seed, frame, sensor, step) gets its own stream.
inline uint64_t mixSeed(uint64_t a, uint64_t b) {
    Rng r(a * 0x9E3779B97F4A7C15ULL ^ (b + 0x632BE59BD9B4E019ULL));
    return r.next();
}

}  // namespace lidarsim
