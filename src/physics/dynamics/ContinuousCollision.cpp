#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace physics2d::detail {
std::optional<ToiHit> sweepCircleSegment(Vec2 start, Vec2 translation, float radius, const WSegment& edge) {
    const Vec2 closest = closestPoint(start, edge.a, edge.b);
    if ((start - closest).lengthSquared() <= radius * radius) return std::nullopt;
    const Vec2 tangent = (edge.b - edge.a).normalized();
    if (tangent.lengthSquared() < .5f) return std::nullopt;
    const Vec2 front{tangent.y, -tangent.x};
    std::optional<ToiHit> best;
    auto consider = [&](float fraction, Vec2 normal) {
        if (fraction < 0 || fraction > 1 || dot(translation, normal) >= -kEpsilon) return;
        if (edge.sidedness == SegmentSidedness::FrontFace && dot(normal, front) < .9f) return;
        if (!best || fraction < best->fraction) best = ToiHit{fraction, normal};
    };
    for (Vec2 endpoint : {edge.a, edge.b}) {
        float fraction = 0;
        Vec2 normal{};
        if (rayCircle(start, translation, WCircle{endpoint, radius}, 1.f, fraction, normal))
            consider(fraction, normal);
    }
    const std::array<Vec2, 2> sides{front, -front};
    for (Vec2 side : sides) {
        if (edge.sidedness == SegmentSidedness::FrontFace && dot(side, front) < .9f) continue;
        const float distanceFromLine = dot(start - edge.a, side);
        const float speedTowardLine = dot(translation, side);
        if (distanceFromLine <= radius || speedTowardLine >= -kEpsilon) continue;
        const float fraction = (radius - distanceFromLine) / speedTowardLine;
        if (fraction < 0 || fraction > 1) continue;
        const Vec2 centerAtImpact = start + translation * fraction;
        const float along = dot(centerAtImpact - edge.a, tangent);
        const float length = distance(edge.a, edge.b);
        if (along >= 0 && along <= length) consider(fraction, side);
    }
    return best;
}
std::optional<ToiHit> sweepCircleGeometry(Vec2 start, Vec2 translation, float radius, const Geometry& obstacle) {
    Manifold initialContact;
    if (collide(Geometry{WCircle{start, radius}}, obstacle, initialContact)) return std::nullopt;
    if (const auto* circle = std::get_if<WCircle>(&obstacle)) {
        float fraction = 0;
        Vec2 normal{};
        if (rayCircle(start, translation, WCircle{circle->center, circle->radius + radius}, 1.f, fraction, normal)
            && dot(translation, normal) < -kEpsilon) return ToiHit{fraction, normal};
        return std::nullopt;
    }
    if (const auto* segment = std::get_if<WSegment>(&obstacle))
        return sweepCircleSegment(start, translation, radius, *segment);
    const auto& polygon = std::get<WPolygon>(obstacle);
    std::optional<ToiHit> best;
    const Vec2 center = centroid(polygon);
    for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
        WSegment edge{polygon.vertices[i], polygon.vertices[(i + 1) % polygon.vertices.size()], SegmentSidedness::TwoSided};
        auto hit = sweepCircleSegment(start, translation, radius, edge);
        if (!hit) continue;
        const Vec2 impactCenter = start + translation * hit->fraction;
        const Vec2 surfacePoint = impactCenter - hit->normal * radius;
        if (dot(center - surfacePoint, hit->normal) >= 0) continue;
        if (!best || hit->fraction < best->fraction) best = hit;
    }
    return best;
}

} // namespace physics2d::detail
