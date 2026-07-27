#ifndef CONTROL_MATH_H
#define CONTROL_MATH_H

#include <stdint.h>

static inline float ControlMathAbsFloat(float value)
{
    return (value < 0.0f) ? -value : value;
}

static inline uint32_t ControlMathAbsInt32ToU32(int32_t value)
{
    if (value < 0) {
        return ((uint32_t) (-(value + 1))) + 1U;
    }

    return (uint32_t) value;
}

static inline int32_t ControlMathAbsInt32(int32_t value)
{
    if (value == INT32_MIN) {
        return INT32_MAX;
    }

    return (value < 0) ? -value : value;
}

static inline int32_t ControlMathRoundFloatToInt32(float value)
{
    if (value >= 0.0f) {
        return (int32_t) (value + 0.5f);
    }

    return (int32_t) (value - 0.5f);
}

static inline float ControlMathNormalizeAngleDelta(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f) {
        angle_deg += 360.0f;
    }

    return angle_deg;
}

#endif /* CONTROL_MATH_H */
