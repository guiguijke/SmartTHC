#pragma once

#include "../control/Arduino.h"

struct MockCoreDebug {
    uint32_t DEMCR = 0;
};

struct MockDwt {
    uint32_t CTRL = 0;
    uint32_t CYCCNT = 0;
};

inline MockCoreDebug coreDebug;
inline MockDwt dwt;
inline auto* const CoreDebug = &coreDebug;
inline auto* const DWT = &dwt;
constexpr uint32_t CoreDebug_DEMCR_TRCENA_Msk = 1u << 24;
constexpr uint32_t DWT_CTRL_CYCCNTENA_Msk = 1u;
