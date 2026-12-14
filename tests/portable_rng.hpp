#ifndef AERO_TESTS_PORTABLE_RNG_HPP
#define AERO_TESTS_PORTABLE_RNG_HPP
// std:: distributions differ between MSVC and libstdc++, so the same seed would
// give different test cases. mt19937 itself is standard; only the mapping is here.
#include <cmath>
#include <random>

struct PortableRng {
    std::mt19937 engine;
    explicit PortableRng(unsigned seed) : engine(seed) {}
    unsigned next() { return static_cast<unsigned>(engine()); }
    double uniform(double a, double b) { return a + (b - a) * (next() + 0.5) / 4294967296.0; }
    double normal() {  // Box-Muller
        const double r = std::sqrt(-2.0 * std::log(uniform(0.0, 1.0)));
        return r * std::cos(6.283185307179586 * uniform(0.0, 1.0));
    }
};
#endif
