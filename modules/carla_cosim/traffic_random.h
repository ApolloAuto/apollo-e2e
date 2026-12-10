#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <vector>

namespace apollo::carla_cosim {

// The same seed must select the same spawn points and blueprints as
// random.Random(uint32_seed). std::shuffle and std::seed_seq differ from Python.
class TrafficRandom {
public:
    explicit TrafficRandom(uint32_t seed) {
        PythonSeed sequence{seed};
        engine_.seed(sequence);
    }

    uint32_t Index(uint32_t count) {
        const int bits = 32 - __builtin_clz(count);
        uint32_t index;
        do {
            index = engine_() >> (32 - bits);
        } while (index >= count);
        return index;
    }

    template <class T>
    void Shuffle(std::vector<T>* items) {
        for (auto n = items->size(); n > 1; --n)
            std::swap((*items)[n - 1], (*items)[Index(n)]);
    }

private:
    struct PythonSeed {
        using result_type = uint32_t;
        uint32_t value;

        template <class It>
        void generate(It begin, It end) {
            // MT19937 init_by_array with the single unsigned word used by this proto.
            const auto size = end - begin;
            begin[0] = 19650218u;
            auto mix = [](uint32_t word) { return word ^ (word >> 30); };
            for (int i = 1; i < size; ++i)
                begin[i] = 1812433253u * mix(begin[i - 1]) + i;
            int i = 1;
            auto advance = [&] {
                if (++i == size) {
                    begin[0] = begin[size - 1];
                    i = 1;
                }
            };
            for (int k = 0; k < size; ++k, advance())
                begin[i] = (begin[i] ^ (mix(begin[i - 1]) * 1664525u)) + value;
            for (int k = 1; k < size; ++k, advance())
                begin[i] = (begin[i] ^ (mix(begin[i - 1]) * 1566083941u)) - i;
            begin[0] = 0x80000000u;
        }
    };
    std::mt19937 engine_;
};

}  // namespace apollo::carla_cosim
