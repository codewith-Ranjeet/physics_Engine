#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace physics2d {
void World::singleStep(float dt) {
    int substeps = 1;
    for (const auto& ptr : bodies_) {
        const Body& b = *ptr;
        if (!b.def_.bullet || b.def_.type != BodyType::Dynamic || !b.awake_) continue;
        float feature = std::numeric_limits<float>::max();
        for (const auto& c : b.colliders_) {
            if (const auto* circle = std::get_if<Circle>(&c.shape)) feature = std::min(feature, circle->radius);
            else if (const auto* box = std::get_if<Box>(&c.shape)) feature = std::min(feature, std::min(box->width, box->height) * .5f);
        }
        if (feature < std::numeric_limits<float>::max()) {
            const int needed = static_cast<int>(std::ceil(b.def_.velocity.length() * dt / std::max(feature * .5f, .01f)));
            substeps = std::max(substeps, std::min(settings_.maxSubSteps, needed));
        }
    }

    const float h = dt / static_cast<float>(std::max(1, substeps));
    const std::vector<Contact> oldContacts = contacts_;
    for (int sub = 0; sub < substeps; ++sub) {
        applyJointForces();
        integrateVelocities(h);
        advanceContinuousBodies(h);
        std::vector<Contact> current = detectContacts();
        warmStartContacts(current);
        solveContacts(current);
        contacts_ = std::move(current);
    }
    updateContactEvents(oldContacts);
    updateSleeping(dt);
}
} // namespace physics2d
