#pragma once

#include <cmath>

namespace ofs
{

struct OrientedBox2D
{
    float centerX = 0.0f;
    float centerY = 0.0f;
    float headingRad = 0.0f;
    float halfLength = 0.0f;
    float halfWidth = 0.0f;
};

inline float projectedHalfExtent(const OrientedBox2D& box,
                                 float axisX,
                                 float axisY,
                                 float cosH,
                                 float sinH)
{
    return box.halfLength * std::abs(cosH * axisX + sinH * axisY) +
           box.halfWidth * std::abs(-sinH * axisX + cosH * axisY);
}

inline float projectedHalfExtent(const OrientedBox2D& box, float axisX, float axisY)
{
    return projectedHalfExtent(box,
                               axisX,
                               axisY,
                               std::cos(box.headingRad),
                               std::sin(box.headingRad));
}

inline float projectedSpeed(float speed, float headingRad, float axisX, float axisY)
{
    return speed * (std::cos(headingRad) * axisX + std::sin(headingRad) * axisY);
}

inline float projectedSpeed(float speed,
                            float cosH,
                            float sinH,
                            float axisX,
                            float axisY)
{
    return speed * (cosH * axisX + sinH * axisY);
}

inline bool orientedBoxesOverlap(const OrientedBox2D& a,
                                 const OrientedBox2D& b,
                                 float cosA,
                                 float sinA,
                                 float cosB,
                                 float sinB)
{
    const float dx = b.centerX - a.centerX;
    const float dy = b.centerY - a.centerY;

    const auto overlapsOnAxis = [&](float axisX, float axisY)
    {
        const float centerDistance = std::abs(dx * axisX + dy * axisY);
        const float combinedExtent =
            projectedHalfExtent(a, axisX, axisY, cosA, sinA) +
            projectedHalfExtent(b, axisX, axisY, cosB, sinB);
        return centerDistance < combinedExtent;
    };

    return overlapsOnAxis(cosA, sinA) &&
           overlapsOnAxis(-sinA, cosA) &&
           overlapsOnAxis(cosB, sinB) &&
           overlapsOnAxis(-sinB, cosB);
}

inline bool orientedBoxesOverlap(const OrientedBox2D& a, const OrientedBox2D& b)
{
    return orientedBoxesOverlap(a,
                                b,
                                std::cos(a.headingRad),
                                std::sin(a.headingRad),
                                std::cos(b.headingRad),
                                std::sin(b.headingRad));
}

} // namespace ofs
