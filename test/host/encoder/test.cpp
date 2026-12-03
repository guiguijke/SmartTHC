#include "EncoderManager.h"
#include <cassert>

namespace {
uint32_t timeMs = 1000;
int button = HIGH;

void sample(EncoderManager& encoder, int level, unsigned ms) {
    timeMs += ms;
    button = level;
    encoder.update();
}
}

unsigned long millis() { return timeMs; }
void pinMode(uint8_t, int) {}
int digitalRead(uint8_t pin) { return pin == BUTTON_PIN ? button : HIGH; }

int main() {
    EncoderManager encoder;
    encoder.begin();
    sample(encoder, LOW, 1);
    sample(encoder, LOW, 40);
    sample(encoder, HIGH, 1);
    sample(encoder, HIGH, 40);
    assert(encoder.isButtonClicked() && !encoder.takeLongPress());

    sample(encoder, LOW, 300);
    sample(encoder, LOW, 40);
    sample(encoder, LOW, LCD_RECOVERY_HOLD_MS);
    assert(encoder.takeLongPress() && !encoder.takeLongPress());
    sample(encoder, LOW, 3000);
    sample(encoder, HIGH, 1);
    sample(encoder, LOW, 5);
    sample(encoder, HIGH, 5);
    sample(encoder, HIGH, 40);
    assert(!encoder.takeLongPress() && !encoder.isButtonClicked());

    sample(encoder, LOW, 300);
    sample(encoder, LOW, 40);
    sample(encoder, HIGH, 1);
    sample(encoder, HIGH, 40);
    assert(encoder.isButtonClicked());

    sample(encoder, LOW, 300);
    sample(encoder, LOW, 40);
    sample(encoder, HIGH, LCD_RECOVERY_HOLD_MS - 40);
    assert(encoder.takeLongPress());
    sample(encoder, HIGH, 40);
    assert(!encoder.isButtonClicked());
}
