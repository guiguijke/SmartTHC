#pragma once

class AccelStepper {
public:
    static constexpr int DRIVER = 1;

    AccelStepper(int, int, int) {}
    void setPinsInverted(bool, bool, bool) {}
    void setMaxSpeed(float) {}
    void setAcceleration(float) {}
    void setSpeed(float) {}
    void moveTo(long) {}
    bool run() { return false; }
    void runSpeed() {}
    void setCurrentPosition(long value) { position = value; }
    long currentPosition() const { return position; }

private:
    long position = 0;
};
