#include <utils/randomizer.hpp>

#include <utils/assert.hpp>

namespace lamapf {
Randomizer::Randomizer() : generator(42) {}

Randomizer::Randomizer(uint64_t seed) : generator(seed) {}

uint64_t Randomizer::get() {
    std::uniform_int_distribution<uint64_t> d;
    return d(generator);
}

int64_t Randomizer::get(int64_t left, int64_t right) {
    ASSERT(left <= right, "invalid segment");
    std::uniform_int_distribution<int64_t> d(left, right);
    return d(generator);
}

double Randomizer::get_d() {
    std::uniform_real_distribution<double> d(0.0, 1.0);
    return d(generator);
}

double Randomizer::get_d(double left, double right) {
    ASSERT(left <= right, "invalid segment");
    std::uniform_real_distribution<double> d(left, right);
    return d(generator);
}
}// namespace lamapf
