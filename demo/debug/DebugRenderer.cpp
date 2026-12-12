#include "../application/DemoState.hpp"

#include <algorithm>
#include <cmath>

namespace physics_demo {
using namespace physics2d;

void drawDebugContacts(sf::RenderWindow& window) {
    if (!debugMaster || !debugFlags.contacts) return;
    for (const DebugContact& contact : world.debugContacts()) {
        sf::CircleShape point(3.f); point.setOrigin({3.f, 3.f}); point.setPosition({contact.point.x, contact.point.y}); point.setFillColor(sf::Color(255, 92, 190)); window.draw(point);
        drawArrow(window, contact.point, contact.normal, sf::Color(255, 92, 190), 18.f);
    }
}

void drawAabbs(sf::RenderWindow& window) {
    if (!debugMaster || !debugFlags.aabbs) return;
    for (BodyId id : world.bodyIds()) {
        const Body* body = world.body(id); if (!body) continue;
        for (const ColliderDef& collider : body->colliders()) {
            if (!collider.enabled) continue;
            const Transform t{body->transform().pointToWorld(collider.localTransform.position), body->rotation() + collider.localTransform.rotation};
            Vec2 min{std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
            Vec2 max{-min.x, -min.y};
            auto include = [&](Vec2 p) { min.x = std::min(min.x, p.x); min.y = std::min(min.y, p.y); max.x = std::max(max.x, p.x); max.y = std::max(max.y, p.y); };
            if (const auto* c = std::get_if<Circle>(&collider.shape)) { include(t.position - Vec2{c->radius, c->radius}); include(t.position + Vec2{c->radius, c->radius}); }
            else if (const auto* b = std::get_if<Box>(&collider.shape)) for (Vec2 p : {Vec2{-b->width*.5f,-b->height*.5f}, Vec2{b->width*.5f,-b->height*.5f}, Vec2{b->width*.5f,b->height*.5f}, Vec2{-b->width*.5f,b->height*.5f}}) include(t.pointToWorld(p));
            else if (const auto* p = std::get_if<Polygon>(&collider.shape)) for (Vec2 v : p->vertices) include(t.pointToWorld(v));
            else if (const auto* e = std::get_if<Segment>(&collider.shape)) { include(t.pointToWorld(e->a)); include(t.pointToWorld(e->b)); }
            sf::RectangleShape box({max.x - min.x, max.y - min.y}); box.setPosition({min.x, min.y}); box.setFillColor(sf::Color::Transparent); box.setOutlineThickness(1.f); box.setOutlineColor(sf::Color(245, 170, 75, 175)); window.draw(box);
        }
    }
}


void drawJoints(sf::RenderWindow& window) {
    if (!debugMaster || !debugFlags.joints) return;
    for (const DebugJoint& joint : world.debugJoints()) {
        drawLine(window, joint.anchorA, joint.anchorB, sf::Color(164, 112, 240), 2.f);
        sf::CircleShape a(3.f), b(3.f); a.setPosition({joint.anchorA.x - 3.f, joint.anchorA.y - 3.f}); b.setPosition({joint.anchorB.x - 3.f, joint.anchorB.y - 3.f});
        a.setFillColor(sf::Color(194, 158, 252)); b.setFillColor(sf::Color(194, 158, 252)); window.draw(a); window.draw(b);
    }
}

} // namespace physics_demo
