#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>

namespace physics2d {
void World::warmStartContacts(std::vector<Contact>& current) const {
    using namespace detail;
// Match nearby contact points with the previous step for warm starting.
for (Contact& contact : current) {
    contact.normalImpulses.assign(contact.m.points.size(), 0.f);
    contact.tangentImpulses.assign(contact.m.points.size(), 0.f);
    contact.restitutionBiases.assign(contact.m.points.size(), 0.f);
    if (!contact.sensor) {
        for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
            const Vec2 point = contact.m.points[i];
            const Vec2 ra = point - contact.a->def_.position;
            const Vec2 rb = point - contact.b->def_.position;
            const Vec2 rv = contact.b->def_.velocity + cross(contact.b->def_.angularVelocity, rb)
                - contact.a->def_.velocity - cross(contact.a->def_.angularVelocity, ra);
            const float vn = dot(rv, contact.m.normal);
            if (vn < -1.f) contact.restitutionBiases[i] = contact.restitution * vn;
        }
    }
    if (contact.sensor) continue;
    for (const Contact& cached : contacts_) {
        if (cached.sensor || cached.a->id_ != contact.a->id_ || cached.b->id_ != contact.b->id_
            || cached.colliderA != contact.colliderA || cached.colliderB != contact.colliderB
            || dot(cached.m.normal, contact.m.normal) < .9f) continue;
        for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
            float closestDistance = .05f * .05f;
            std::size_t closest = cached.m.points.size();
            for (std::size_t j = 0; j < cached.m.points.size(); ++j) {
                const float d = (contact.m.points[i] - cached.m.points[j]).lengthSquared();
                if (d < closestDistance) { closestDistance = d; closest = j; }
            }
            if (closest < cached.normalImpulses.size()) {
                contact.normalImpulses[i] = cached.normalImpulses[closest];
                contact.tangentImpulses[i] = cached.tangentImpulses[closest];
            }
        }
        break;
    }
}

}


void World::solveContacts(std::vector<Contact>& current) {
    using namespace detail;
auto applyContactImpulse = [](Body& a, Body& b, Vec2 ra, Vec2 rb, Vec2 impulse) {
    if (a.type() == BodyType::Dynamic) {
        a.def_.velocity -= impulse * a.invMass_;
        a.def_.angularVelocity -= a.invInertia_ * cross(ra, impulse);
        if (impulse.lengthSquared() > kEpsilon) a.setAwake(true);
    }
    if (b.type() == BodyType::Dynamic) {
        b.def_.velocity += impulse * b.invMass_;
        b.def_.angularVelocity += b.invInertia_ * cross(rb, impulse);
        if (impulse.lengthSquared() > kEpsilon) b.setAwake(true);
    }
};
for (Contact& contact : current) {
    if (contact.sensor) continue;
    Body& a = *contact.a;
    Body& b = *contact.b;
    const Vec2 tangent = contact.m.normal.perpendicular();
    for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
        const Vec2 point = contact.m.points[i];
        const Vec2 ra = point - a.def_.position;
        const Vec2 rb = point - b.def_.position;
        applyContactImpulse(a, b, ra, rb,
            contact.m.normal * contact.normalImpulses[i] + tangent * contact.tangentImpulses[i]);
    }
}
// Sequential normal and Coulomb friction impulses.
for (int iteration = 0; iteration < settings_.velocityIterations; ++iteration) {
    for (Contact& contact : current) {
        if (contact.sensor) continue;
        Body& a = *contact.a;
        Body& b = *contact.b;
        for (std::size_t pointIndex = 0; pointIndex < contact.m.points.size(); ++pointIndex) {
            const Vec2 point = contact.m.points[pointIndex];
            const Vec2 ra = point - a.def_.position;
            const Vec2 rb = point - b.def_.position;
            Vec2 relativeVelocity = b.def_.velocity + cross(b.def_.angularVelocity, rb)
                - a.def_.velocity - cross(a.def_.angularVelocity, ra);
            const float normalVelocity = dot(relativeVelocity, contact.m.normal);
            const float raN = cross(ra, contact.m.normal);
            const float rbN = cross(rb, contact.m.normal);
            const float denominator = a.invMass_ + b.invMass_
                + raN * raN * a.invInertia_ + rbN * rbN * b.invInertia_;
            if (denominator < kEpsilon) continue;
            const float lambda = -(normalVelocity + contact.restitutionBiases[pointIndex]) / denominator
                / static_cast<float>(contact.m.points.size());
            const float previousNormalImpulse = contact.normalImpulses[pointIndex];
            contact.normalImpulses[pointIndex] = std::max(0.f, previousNormalImpulse + lambda);
            const float normalImpulseDelta = contact.normalImpulses[pointIndex] - previousNormalImpulse;
            applyContactImpulse(a, b, ra, rb, contact.m.normal * normalImpulseDelta);

            relativeVelocity = b.def_.velocity + cross(b.def_.angularVelocity, rb)
                - a.def_.velocity - cross(a.def_.angularVelocity, ra);
            const Vec2 tangent = contact.m.normal.perpendicular();
            const float raT = cross(ra, tangent);
            const float rbT = cross(rb, tangent);
            const float tangentDenominator = a.invMass_ + b.invMass_
                + raT * raT * a.invInertia_ + rbT * rbT * b.invInertia_;
            if (tangentDenominator < kEpsilon) continue;
            const float tangentLambda = -dot(relativeVelocity, tangent) / tangentDenominator
                / static_cast<float>(contact.m.points.size());
            const float previousTangentImpulse = contact.tangentImpulses[pointIndex];
            float nextTangentImpulse = previousTangentImpulse + tangentLambda;
            const float staticLimit = contact.staticFriction * contact.normalImpulses[pointIndex];
            if (std::abs(nextTangentImpulse) > staticLimit) {
                const float dynamicLimit = contact.friction * contact.normalImpulses[pointIndex];
                nextTangentImpulse = clamp(nextTangentImpulse, -dynamicLimit, dynamicLimit);
            }
            contact.tangentImpulses[pointIndex] = nextTangentImpulse;
            applyContactImpulse(a, b, ra, rb, tangent * (nextTangentImpulse - previousTangentImpulse));
        }
    }
}
    for (int iteration = 0; iteration < settings_.positionIterations; ++iteration) {
for (Contact& contact : current) {
    if (contact.sensor) continue;
    Body& a = *contact.a;
    Body& b = *contact.b;
    const float inverseMass = a.invMass_ + b.invMass_;
    if (inverseMass < kEpsilon) continue;
    const float error = std::max(0.f, contact.m.penetration - .005f);
    const float magnitude = .6f * error / inverseMass;
    const Vec2 correction = contact.m.normal * magnitude;
    if (a.type() == BodyType::Dynamic) a.def_.position -= correction * a.invMass_;
    if (b.type() == BodyType::Dynamic) b.def_.position += correction * b.invMass_;
    contact.m.penetration = std::max(0.f, contact.m.penetration - .6f * error);
}
        solveJointPositions();
    }
}

} // namespace physics2d
