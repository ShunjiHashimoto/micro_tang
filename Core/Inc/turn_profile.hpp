#pragma once

#include <cmath>
#include <cstdint>

namespace TurnProfile {
constexpr float radPerDeg = 0.01745329252f;
constexpr float maxRate = 150.0f * radPerDeg;       // rad/s
constexpr float acceleration = 500.0f * radPerDeg; // rad/s²、実機評価用の初期値

constexpr float angleToleranceRad = 0.3f * radPerDeg;
constexpr float finishSpeedRadPerSec = 5.0f * radPerDeg;

// 目標通過後はそのまま停止し、手前では十分に減速した場合だけ完了とする。
inline bool reachedTarget(float targetRad, float turnedRad, float actualRadPerSec) {
    return turnedRad >= targetRad ||
           (turnedRad >= targetRad - angleToleranceRad &&
            fabsf(actualRadPerSec) <= finishSpeedRadPerSec);
}

// 残り角度の中で減速して止まれる角速度の上限を逆算する。
// 加速側の上限と比べて小さい方を採用するので、短い旋回では
// 最高角速度に達する前に減速が始まり、定速区間がなくなる。
inline float nextAngularSpeed(float previous, float remainingRad, float dtSec) {
    if (remainingRad <= 0.0f) return 0.0f;
    const float accelerationLimitedRate =
        fminf(maxRate, previous + acceleration * dtSec);
    const float decelerationLimitedRate =
        sqrtf(2.0f * acceleration * remainingRad);
    return fminf(accelerationLimitedRate, decelerationLimitedRate);
}

// 三角形・台形それぞれの理論所要時間の2倍で打ち切る。
inline uint32_t timeoutMs(float angleRad) {
    const float rampAngle = maxRate * maxRate / acceleration;
    const float seconds = angleRad < rampAngle
        ? 2.0f * sqrtf(angleRad / acceleration)
        : angleRad / maxRate + maxRate / acceleration;
    return static_cast<uint32_t>(seconds * 2000.0f + 0.5f);
}
}
