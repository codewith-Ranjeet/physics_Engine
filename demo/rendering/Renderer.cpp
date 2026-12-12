#include "../application/DemoState.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace physics_demo {
using namespace physics2d;


std::string number(float value, int precision) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(precision) << value;
    return out.str();
}

sf::Color bodyColor(const Body& body) {
    if (body.id() == playerBody || (body.id() == selected && body.type() == BodyType::Dynamic)) return sf::Color(69, 171, 217);
    if (body.type() == BodyType::Static) return sf::Color(74, 164, 125);
    if (body.type() == BodyType::Kinematic) return sf::Color(85, 145, 210);
    return body.awake() ? sf::Color(221, 103, 95) : sf::Color(120, 126, 145);
}

void drawText(sf::RenderWindow& window, const std::string& value, float x, float y, unsigned size,
              sf::Color color) {
    sf::Text text(font, value, size);
    text.setPosition({x, y});
    text.setFillColor(color);
    window.draw(text);
}

void drawRect(sf::RenderWindow& window, Rect r, sf::Color fill, sf::Color outline,
              float thickness) {
    sf::RectangleShape shape({r.width, r.height});
    shape.setPosition({r.x, r.y});
    shape.setFillColor(fill);
    if (thickness > 0.f) { shape.setOutlineColor(outline); shape.setOutlineThickness(thickness); }
    window.draw(shape);
}

void drawLine(sf::RenderWindow& window, Vec2 a, Vec2 b, sf::Color color, float thickness) {
    const Vec2 delta = b - a;
    sf::RectangleShape line({delta.length(), thickness});
    line.setPosition({a.x, a.y});
    line.setRotation(sf::radians(std::atan2(delta.y, delta.x)));
    line.setFillColor(color);
    window.draw(line);
}

void drawArrow(sf::RenderWindow& window, Vec2 origin, Vec2 vector, sf::Color color, float scale) {
    const Vec2 end = origin + vector * scale;
    if ((end - origin).lengthSquared() < 1.f) return;
    drawLine(window, origin, end, color, 2.f);
    const Vec2 direction = (end - origin).normalized();
    const Vec2 side = direction.perpendicular();
    drawLine(window, end, end - direction * 8.f + side * 4.f, color, 2.f);
    drawLine(window, end, end - direction * 8.f - side * 4.f, color, 2.f);
}


void drawBody(sf::RenderWindow& window, const Body& body) {
    if (!body.enabled()) return;
    const sf::Color base = bodyColor(body);
    const bool isSelected = body.id() == selected;
    for (const ColliderDef& collider : body.colliders()) {
        if (!collider.enabled) continue;
        const Transform t{body.transform().pointToWorld(collider.localTransform.position), body.rotation() + collider.localTransform.rotation};
        const sf::Color fill = collider.sensor ? sf::Color(75, 139, 220, 95) : base;
        const sf::Color outline = isSelected ? sf::Color(255, 218, 95) : (debugMaster && debugFlags.outlines ? sf::Color(220, 225, 231, 190) : sf::Color::Transparent);
        if (const auto* circle = std::get_if<Circle>(&collider.shape)) {
            sf::CircleShape shape(circle->radius); shape.setOrigin({circle->radius, circle->radius});
            shape.setPosition({t.position.x, t.position.y}); shape.setFillColor(fill);
            if (isSelected || (debugMaster && debugFlags.outlines)) { shape.setOutlineColor(outline); shape.setOutlineThickness(isSelected ? 3.f : 1.f); }
            window.draw(shape);
        } else if (const auto* box = std::get_if<Box>(&collider.shape)) {
            sf::RectangleShape shape({box->width, box->height}); shape.setOrigin({box->width * .5f, box->height * .5f});
            shape.setPosition({t.position.x, t.position.y}); shape.setRotation(sf::radians(t.rotation)); shape.setFillColor(fill);
            if (isSelected || (debugMaster && debugFlags.outlines)) { shape.setOutlineColor(outline); shape.setOutlineThickness(isSelected ? 3.f : 1.f); }
            window.draw(shape);
        } else if (const auto* polygon = std::get_if<Polygon>(&collider.shape)) {
            sf::ConvexShape shape(polygon->vertices.size());
            for (std::size_t i = 0; i < polygon->vertices.size(); ++i) shape.setPoint(i, {polygon->vertices[i].x, polygon->vertices[i].y});
            shape.setPosition({t.position.x, t.position.y}); shape.setRotation(sf::radians(t.rotation)); shape.setFillColor(fill);
            if (isSelected || (debugMaster && debugFlags.outlines)) { shape.setOutlineColor(outline); shape.setOutlineThickness(isSelected ? 3.f : 1.f); }
            window.draw(shape);
        } else if (const auto* segment = std::get_if<Segment>(&collider.shape)) {
            const Vec2 a = t.pointToWorld(segment->a), b = t.pointToWorld(segment->b);
            drawLine(window, a, b, isSelected ? sf::Color(255, 218, 95) : base, isSelected ? 5.f : 3.f);
        }
    }
    if (debugMaster && debugFlags.centers) {
        drawLine(window, body.position() - Vec2{5, 0}, body.position() + Vec2{5, 0}, sf::Color(255, 235, 105), 1.f);
        drawLine(window, body.position() - Vec2{0, 5}, body.position() + Vec2{0, 5}, sf::Color(255, 235, 105), 1.f);
    }
    if (debugMaster && debugFlags.velocity && (isSelected || body.velocity().length() > 5.f))
        drawArrow(window, body.position(), body.velocity(), sf::Color(90, 215, 245), .12f);
    Vec2 force = body.accumulatedForce();
    if (body.id() == recentForceBody && recentForceSeconds > 0.f) force = recentForce;
    if (debugMaster && debugFlags.force && force.length() > .01f)
        drawArrow(window, body.position(), force, sf::Color(250, 160, 60), 24.f / force.length());
    if (debugMaster && debugFlags.sleeping && body.type() == BodyType::Dynamic && !body.awake()) {
        sf::CircleShape mark(3.f); mark.setPosition({body.position().x - 3.f, body.position().y - 3.f}); mark.setFillColor(sf::Color(145, 150, 165)); window.draw(mark);
    }
}

} // namespace physics_demo
