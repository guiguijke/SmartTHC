#pragma once

struct TestWatchdog {
    unsigned long refreshes = 0;
    int begin(unsigned long) { return 1; }
    void refresh() { ++refreshes; }
};

inline TestWatchdog WDT;
