#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace physics2d {
void World::advanceContinuousBodies(float h) {
    using namespace detail;
// Advance the whole world to the earliest bullet-circle time of impact,
// resolve it, then continue with the remaining time. Targets contribute
// their translational velocity to the relative sweep.
float remaining = h;
for (int impact = 0; impact < 8 && remaining > kEpsilon; ++impact) {
    struct Candidate {
        float fraction = 1.f;
        Body* bullet = nullptr;
        Body* target = nullptr;
        std::size_t bulletCollider = 0;
        std::size_t targetCollider = 0;
        Vec2 normal{};
    } best;

    for (auto& bulletPtr : bodies_) {
        Body* moving = bulletPtr.get();
        if (!moving->def_.enabled || moving->type() != BodyType::Dynamic || !moving->bullet() || !moving->awake_) continue;
        for (std::size_t bi = 0; bi < moving->colliders_.size(); ++bi) {
            const ColliderDef& bulletDef = moving->colliders_[bi];
            const auto* bulletShape = std::get_if<Circle>(&bulletDef.shape);
            if (!bulletDef.enabled || bulletDef.sensor || !bulletShape) continue;
            const auto bulletGeometry = std::get<WCircle>(worldGeometry(*moving, bulletDef));
            for (auto& targetPtr : bodies_) {
                Body* target = targetPtr.get();
                if (target == moving || !target->def_.enabled) continue;
                for (std::size_t ti = 0; ti < target->colliders_.size(); ++ti) {
                    const ColliderDef& targetDef = target->colliders_[ti];
                    if (!targetDef.enabled || targetDef.sensor || !canCollide(bulletDef, targetDef)) continue;
                    if (target->type() == BodyType::Static && moving->type() == BodyType::Static) continue;
                    const Geometry obstacle = worldGeometry(*target, targetDef);
                    const Vec2 relativeTranslation = (moving->def_.velocity - target->def_.velocity) * remaining;
                    const Vec2 end = bulletGeometry.center + relativeTranslation;
                    const AABB sweepBounds = AABB::united(
                        {{bulletGeometry.center.x - bulletGeometry.radius, bulletGeometry.center.y - bulletGeometry.radius},
                         {bulletGeometry.center.x + bulletGeometry.radius, bulletGeometry.center.y + bulletGeometry.radius}},
                        {{end.x - bulletGeometry.radius, end.y - bulletGeometry.radius},
                         {end.x + bulletGeometry.radius, end.y + bulletGeometry.radius}});
                    if (!sweepBounds.overlaps(boundsOf(obstacle))) continue;
                    const auto hit = sweepCircleGeometry(bulletGeometry.center, relativeTranslation, bulletGeometry.radius, obstacle);
                    if (hit && hit->fraction < best.fraction) {
                        best = {hit->fraction, moving, target, bi, ti, hit->normal};
                    }
                }
            }
        }
    }

    if (!best.bullet) {
        for (auto& ptr : bodies_) {
            Body& b = *ptr;
            if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
            b.def_.position += b.def_.velocity * remaining;
            if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * remaining;
        }
        remaining = 0.f;
        break;
    }

    const float travel = remaining * best.fraction;
    for (auto& ptr : bodies_) {
        Body& b = *ptr;
        if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
        b.def_.position += b.def_.velocity * travel;
        if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * travel;
    }
    remaining -= travel;

    const ColliderDef& bulletDef = best.bullet->colliders_[best.bulletCollider];
    const auto bulletGeometry = std::get<WCircle>(worldGeometry(*best.bullet, bulletDef));
    const Vec2 point = bulletGeometry.center - best.normal * bulletGeometry.radius;
    const Vec2 ra = point - best.bullet->def_.position;
    const Vec2 rb = point - best.target->def_.position;
    const Vec2 relativeVelocity = best.bullet->def_.velocity + cross(best.bullet->def_.angularVelocity, ra)
        - best.target->def_.velocity - cross(best.target->def_.angularVelocity, rb);
    const float normalVelocity = dot(relativeVelocity, best.normal);
    const float raN = cross(ra, best.normal);
    const float rbN = cross(rb, best.normal);
    const float denominator = best.bullet->invMass_ + best.target->invMass_
        + raN * raN * best.bullet->invInertia_ + rbN * rbN * best.target->invInertia_;
    if (normalVelocity < 0.f && denominator > kEpsilon) {
        const ColliderDef& targetDef = best.target->colliders_[best.targetCollider];
        const float restitution = std::max(bulletDef.material.restitution, targetDef.material.restitution);
        const float magnitude = -(1.f + restitution) * normalVelocity / denominator;
        const Vec2 impulse = best.normal * magnitude;
        best.bullet->def_.velocity += impulse * best.bullet->invMass_;
        best.bullet->def_.angularVelocity += best.bullet->invInertia_ * cross(ra, impulse);
        best.bullet->setAwake(true);
        if (best.target->type() == BodyType::Dynamic) {
            best.target->def_.velocity -= impulse * best.target->invMass_;
            best.target->def_.angularVelocity -= best.target->invInertia_ * cross(rb, impulse);
            best.target->setAwake(true);
        }
    }
}
if (remaining > kEpsilon) {
    for (auto& ptr : bodies_) {
        Body& b = *ptr;
        if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
        b.def_.position += b.def_.velocity * remaining;
        if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * remaining;
    }
}

}

} // namespace physics2d
