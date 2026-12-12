#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <set>

namespace physics2d {
std::vector<World::Contact> World::detectContacts() const {
    using namespace detail;
    std::vector<Proxy> proxies;
    for (auto& ptr : bodies_) {
        Body* b = ptr.get();
        if (!b->def_.enabled) continue;
        for (std::size_t i = 0; i < b->colliders_.size(); ++i) {
            const auto& collider = b->colliders_[i];
            if (!collider.enabled) continue;
            Geometry geometry = worldGeometry(*b, collider);
            proxies.push_back({b, i, geometry, boundsOf(geometry)});
        }
    }
    std::vector<AABB> proxyBounds;
    proxyBounds.reserve(proxies.size());
    for (const Proxy& proxy : proxies) proxyBounds.push_back(proxy.bounds);
    std::vector<Contact> current;
    for (const AabbPair& pair : sweepAndPruneAabbPairs(proxyBounds)) {
        Proxy& a = proxies[pair.first];
        Proxy& b = proxies[pair.second];
        if (a.body == b.body) continue;
        if (a.body->type() == BodyType::Static && b.body->type() == BodyType::Static) continue;
        if (a.body->type() != BodyType::Dynamic && b.body->type() != BodyType::Dynamic
            && !a.body->bullet() && !b.body->bullet()) continue;
        const ColliderDef& ca = a.body->colliders_[a.collider];
        const ColliderDef& cb = b.body->colliders_[b.collider];
        if (!canCollide(ca, cb)) continue;
        Manifold manifold;
        if (!collide(a.geometry, b.geometry, manifold)) continue;
        current.push_back({a.body, b.body, a.collider, b.collider, std::move(manifold),
            std::max(ca.material.restitution, cb.material.restitution),
            std::sqrt(std::max(0.f, ca.material.friction * cb.material.friction)),
            std::sqrt(std::max(0.f, ca.material.staticFriction * cb.material.staticFriction)),
            ca.sensor || cb.sensor, {}, {}, {}});
    }
    return current;
}

void World::updateContactEvents(const std::vector<Contact>& oldContacts) {
    using namespace detail;
std::set<std::uint64_t> before, after, sensorBefore, sensorAfter;
for (const Contact& contact : oldContacts) {
    const auto key = pairKey(contact.a->id_, contact.b->id_);
    before.insert(key);
    if (contact.sensor) sensorBefore.insert(key);
}
for (const Contact& contact : contacts_) {
    const auto key = pairKey(contact.a->id_, contact.b->id_);
    after.insert(key);
    if (contact.sensor) sensorAfter.insert(key);
}
events_.clear();
for (auto key : after) if (!before.count(key))
    events_.push_back({ContactEventType::Begin, static_cast<BodyId>(key >> 32), static_cast<BodyId>(key & 0xffffffff), sensorAfter.count(key) > 0});
for (auto key : before) if (!after.count(key))
    events_.push_back({ContactEventType::End, static_cast<BodyId>(key >> 32), static_cast<BodyId>(key & 0xffffffff), sensorBefore.count(key) > 0});

}

} // namespace physics2d
