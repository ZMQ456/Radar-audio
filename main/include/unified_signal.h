#ifndef UNIFIED_SIGNAL_H
#define UNIFIED_SIGNAL_H

#include <stdint.h>

#include "data_processor.h"

struct SleepContext {
    int sleepState;
    float sleepiness;
    float moveSleepEMA;
    float moveAwakeEMA;
    float sleepHRBaseline;
    bool isSleepPhase;
    bool wasAsleep;
};

class UnifiedSignalProvider {
public:
    UnifiedSignalProvider();
    ~UnifiedSignalProvider();

    void update(float hr, float rr, float hrConf, float rrConf);
    bool ensureUpdated(float hr, float rr, float hrConf, float rrConf);
    void updateMovement(uint8_t rawMovement);

    HeartRateData getHeartRateData() const;
    RespirationData getRespirationData() const;
    HRVEstimate getHRVEstimate() const;

    float getMoveFastEMA() const { return moveFastEMA; }
    float getMoveSlowEMA() const { return moveSlowEMA; }

    void reset();

private:
    static constexpr float EMA_FAST_ALPHA = 0.3f;
    static constexpr float EMA_SLOW_ALPHA = 0.01f;

    PhysioDataProcessor processor;
    float moveFastEMA;
    float moveSlowEMA;
    uint64_t lastUpdateTime;
};

#endif
