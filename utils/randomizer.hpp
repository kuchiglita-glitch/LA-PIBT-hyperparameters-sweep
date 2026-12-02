#pragma once

#include <cstdint>
#include <random>

namespace lamapf {

// Deterministic RNG; the same seed reproduces a run exactly.
class Randomizer {
public:
    Randomizer();
    explicit Randomizer(uint64_t seed);

    uint64_t get();
    int64_t get(int64_t left, int64_t right);// [left, right]
    double get_d();                         // [0, 1]
    double get_d(double left, double right);

    std::mt19937_64 generator;
};
}// namespace lamapf
