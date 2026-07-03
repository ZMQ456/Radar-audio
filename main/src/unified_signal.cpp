#include "unified_signal.h"

#include "radar_platform.h"

UnifiedSignalProvider::UnifiedSignalProvider()
    : moveFastEMA(0.0f),
      moveSlowEMA(0.0f),
      lastUpdateTime(0U)
{
}

UnifiedSignalProvider::~UnifiedSignalProvider() = default;

void UnifiedSignalProvider::update(float hr, float rr, float hrConf, float rrConf)
{
    processor.update(hr, rr, hrConf, rrConf);
    lastUpdateTime = radar_now_ms();
}

bool UnifiedSignalProvider::ensureUpdated(float hr, float rr, float hrConf, float rrConf)
{
    const uint64_t nowMs = radar_now_ms();
    if (lastUpdateTime == 0U || nowMs < lastUpdateTime || (nowMs - lastUpdateTime) >= 900U) {
        update(hr, rr, hrConf, rrConf);
        return true;
    }
    return false;
}

void UnifiedSignalProvider::updateMovement(uint8_t rawMovement)
{
    const float movement = static_cast<float>(rawMovement);
    moveFastEMA = EMA_FAST_ALPHA * movement + (1.0f - EMA_FAST_ALPHA) * moveFastEMA;
    moveSlowEMA = EMA_SLOW_ALPHA * movement + (1.0f - EMA_SLOW_ALPHA) * moveSlowEMA;
}

HeartRateData UnifiedSignalProvider::getHeartRateData() const
{
    return processor.getHeartRateData();
}

RespirationData UnifiedSignalProvider::getRespirationData() const
{
    return processor.getRespirationData();
}

HRVEstimate UnifiedSignalProvider::getHRVEstimate() const
{
    return processor.getHRVEstimate();
}

void UnifiedSignalProvider::reset()
{
    processor.reset();
    moveFastEMA = 0.0f;
    moveSlowEMA = 0.0f;
    lastUpdateTime = 0U;
}
