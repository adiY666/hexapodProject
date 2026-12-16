#pragma once

#include <array>
#include <cstddef>
#include "PolicyRunner.h"

namespace hexapod::weights {

    constexpr float DEFAULT_OBSERVATION_STD = 1.0f;

    /**
     * Generates an array filled with a uniform floating-point constant at compile time.
     *
     * @param fillValue constant value assigned to every element
     * @return populated fixed-size array
     */
    template <size_t SIZE>
    constexpr std::array<float, SIZE> makeFilledArray(float fillValue) {
        std::array<float, SIZE> result{};
        for (size_t i = 0; i < SIZE; ++i) {
            result[i] = fillValue;
        }
        return result;
    }

    inline constexpr std::array<float, OBSERVATION_DIM> OBSERVATION_MEAN = {};
    inline constexpr std::array<float, OBSERVATION_DIM> OBSERVATION_STD =
        makeFilledArray<OBSERVATION_DIM>(DEFAULT_OBSERVATION_STD);
    inline constexpr std::array<float, HIDDEN_DIM * OBSERVATION_DIM> LAYER0_WEIGHTS = {};
    inline constexpr std::array<float, HIDDEN_DIM> LAYER0_BIASES = {};
    inline constexpr std::array<float, HIDDEN_DIM * HIDDEN_DIM> LAYER1_WEIGHTS = {};
    inline constexpr std::array<float, HIDDEN_DIM> LAYER1_BIASES = {};
    inline constexpr std::array<float, ACTION_DIM * HIDDEN_DIM> LAYER2_WEIGHTS = {};
    inline constexpr std::array<float, ACTION_DIM> LAYER2_BIASES = {};

    /**
     * Returns a non-owning view referencing the compiled policy weight tables.
     *
     * @return policy weights view for PolicyRunner
     */
    inline PolicyWeightsView getView() {
        return PolicyWeightsView{
            OBSERVATION_MEAN.data(),
            OBSERVATION_STD.data(),
            LAYER0_WEIGHTS.data(),
            LAYER0_BIASES.data(),
            LAYER1_WEIGHTS.data(),
            LAYER1_BIASES.data(),
            LAYER2_WEIGHTS.data(),
            LAYER2_BIASES.data()
        };
    }

}
