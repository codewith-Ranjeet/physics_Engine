#include "../internal/PhysicsInternal.hpp"

#include <algorithm>

namespace physics2d {
void World::integrateVelocities(float h) {
for (auto& ptr : bodies_) {
    Body& b = *ptr;
    if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
    if (b.def_.type == BodyType::Dynamic) {
        b.def_.velocity += (settings_.gravity * b.def_.gravityScale + b.force_ * b.invMass_) * h;
        if (!b.def_.fixedRotation) b.def_.angularVelocity += b.torque_ * b.invInertia_ * h;
    }
    b.def_.velocity *= 1.f / (1.f + std::max(0.f, b.def_.linearDamping) * h);
    b.def_.angularVelocity *= 1.f / (1.f + std::max(0.f, b.def_.angularDamping) * h);
}
}

} // namespace physics2d
