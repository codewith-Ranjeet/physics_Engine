#include "../internal/PhysicsInternal.hpp"

#include <cmath>

namespace physics2d {
void World::updateSleeping(float dt) {
for (auto& ptr : bodies_) {
    Body& b = *ptr;
    b.force_ = {};
    b.torque_ = 0;
    if (b.def_.type != BodyType::Dynamic || !b.def_.allowSleep) continue;
    if (b.def_.velocity.lengthSquared() < settings_.sleepLinearThreshold * settings_.sleepLinearThreshold
        && std::abs(b.def_.angularVelocity) < settings_.sleepAngularThreshold) {
        b.sleepTime_ += dt;
        if (b.sleepTime_ >= settings_.sleepTime) b.setAwake(false);
    } else {
        b.sleepTime_ = 0;
    }
}
}

} // namespace physics2d
