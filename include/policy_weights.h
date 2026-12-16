#pragma once
#include "policy_runner.h"

namespace hexapod::weights {

    // Placeholder zero weights (safe neutral stand until Colab weights are exported).
    // Replace these arrays with your Colab Cell 6 export (row-major [out_dim * in_dim]).
    inline constexpr float kObsMean[kObsDim]             = {};
    inline constexpr float kObsStd[kObsDim]              = {
        1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,
        1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1
    };
    inline constexpr float kW0[kHiddenDim * kObsDim]     = {};
    inline constexpr float kB0[kHiddenDim]               = {};
    inline constexpr float kW1[kHiddenDim * kHiddenDim]  = {};
    inline constexpr float kB1[kHiddenDim]               = {};
    inline constexpr float kW2[kActDim * kHiddenDim]     = {};
    inline constexpr float kB2[kActDim]                  = {};

    inline PolicyWeightsView getView() {
        return PolicyWeightsView{
            kObsMean, kObsStd, kW0, kB0, kW1, kB1, kW2, kB2
        };
    }

}
