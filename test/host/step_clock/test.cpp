#include "SpeedMonitor.h"
#include <cassert>

void pinMode(uint8_t, int) {}
void noInterrupts() {}
void interrupts() {}

void attachInterrupt(int, void (*)(), int) {
    assert(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk);
    assert(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk);
}

// A step can interrupt micros() between reading the millisecond count and
// reading AGT0. Calling it again here would unmask the pending timer IRQ.
unsigned long micros() {
    std::abort();
}

int main() {
    SpeedMonitor speed;
    constexpr uint32_t cyclesPerUs = F_CPU / 1000000UL;
    constexpr uint32_t debounce = DEBOUNCE_US * cyclesPerUs;
    DWT->CYCCNT = UINT32_MAX - debounce / 2;
    const uint32_t start = DWT->CYCCNT;
    speed.begin();
    assert(DWT->CYCCNT == start);

    // Both axes accept simultaneous edges. The first bounce crosses wrap.
    uint32_t lastYTicks = 0;
    for (unsigned i = 0; i < 250; ++i) {
        SpeedMonitor::onStepX();
        SpeedMonitor::onStepY();
        DWT->CYCCNT += debounce;
        SpeedMonitor::onStepX();
        lastYTicks = DWT->CYCCNT;
        SpeedMonitor::onStepY();
        DWT->CYCCNT += 200 * cyclesPerUs - debounce;
    }
    speed.update(50);
    assert(std::abs(speed.getFilteredSpeed() - std::sqrt(2.0) * 1500) < 0.01);

    // Pulses immediately beyond the threshold must still count.
    for (unsigned i = 0; i < 250; ++i) {
        SpeedMonitor::onStepX();
        DWT->CYCCNT += debounce + 1;
        SpeedMonitor::onStepX();
        DWT->CYCCNT += 200 * cyclesPerUs - debounce - 1;
    }
    speed.update(100);
    assert(std::abs(speed.getFilteredSpeed() - 3000) < 0.01);

    // Even an isolated edge masked by the cycle-counter debounce must
    // inhibit the bench move, without changing the speed calculation.
    const uint32_t idleTime = 100 + STEP_TIMEOUT + SPEED_INTERVAL;
    speed.update(idleTime);
    assert(!speed.hasRecentStepEdge());
    // Simulate a wrap back to the last Y timestamp from the first loop.
    DWT->CYCCNT = lastYTicks;
    SpeedMonitor::onStepY();
    assert(speed.hasRecentStepEdge());
    speed.update(idleTime + SPEED_INTERVAL);
    assert(speed.hasRecentStepEdge() && speed.getFilteredSpeed() == 0.0f);
}
