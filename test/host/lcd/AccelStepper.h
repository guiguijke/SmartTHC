#pragma once

class AccelStepper {
public:
    long currentPosition() const { return position; }
    void setCurrentPosition(long value) { position = value; }

private:
    long position = 0;
};
