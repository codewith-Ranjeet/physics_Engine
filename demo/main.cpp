#include <SFML/Graphics.hpp>

#include "physics2d/Physics.hpp"

#include <cmath>
#include <iostream>
#include <vector>

using namespace physics2d;

namespace {
World world;
std::vector<BodyId> sceneBodies;
bool paused = false;
bool debug = false;
unsigned int spawned = 0;

void createScene() {
    WorldSettings settings;
    settings.gravity = {0.f, 950.f};
    settings.fixedTimeStep = 1.f / 120.f;
    settings.velocityIterations = 10;
    settings.positionIterations = 4;
    world = World(settings);
    sceneBodies.clear();
    BodyDef groundDef; groundDef.type = BodyType::Static;
    BodyId ground = world.createBody(groundDef);
    world.addSegment(ground, {40.f, 650.f}, {960.f, 650.f});
    world.addSegment(ground, {160.f, 520.f}, {420.f, 520.f});
    world.addSegment(ground, {620.f, 430.f}, {900.f, 430.f});
    sceneBodies.push_back(ground);

    BodyDef box; box.position = {300.f, 150.f}; box.rotation = .16f;
    BodyId boxId = world.createBody(box); world.addBox(boxId, 100.f, 48.f); sceneBodies.push_back(boxId);
    for (int i = 0; i < 5; ++i) {
        BodyDef ball; ball.position = {510.f + (i % 2) * 38.f, 110.f - i * 68.f};
        BodyId id = world.createBody(ball); world.addCircle(id, 18.f); sceneBodies.push_back(id);
    }
    BodyDef polygon; polygon.position = {760.f, 130.f}; polygon.rotation = .1f;
    BodyId polyId = world.createBody(polygon);
    world.addPolygon(polyId, {{-35.f,25.f},{0.f,-35.f},{35.f,25.f}}); sceneBodies.push_back(polyId);
}

sf::Color bodyColor(const Body& body) {
    if (body.type() == BodyType::Static) return sf::Color(80, 190, 120);
    if (body.awake()) return sf::Color(235, 100, 90);
    return sf::Color(125, 130, 145);
}

void renderBody(sf::RenderWindow& window, const Body& body) {
    if (!body.enabled()) return;
    const auto& colliders = body.colliders();
    const sf::Color color = bodyColor(body);
    for (const auto& collider : colliders) {
        if (!collider.enabled) continue;
        const Transform t{body.transform().pointToWorld(collider.localTransform.position),
                          body.rotation() + collider.localTransform.rotation};
        const sf::Color fill = collider.sensor ? sf::Color(80, 160, 240, 100) : color;
        if (const auto* circle = std::get_if<Circle>(&collider.shape)) {
            sf::CircleShape shape(circle->radius);
            shape.setOrigin({circle->radius, circle->radius});
            shape.setPosition({t.position.x, t.position.y});
            shape.setFillColor(fill);
            if (debug) { shape.setOutlineColor(sf::Color::White); shape.setOutlineThickness(1.f); }
            window.draw(shape);
        } else if (const auto* box = std::get_if<Box>(&collider.shape)) {
            sf::ConvexShape shape(4);
            const float x = box->width * .5f, y = box->height * .5f;
            shape.setPoint(0, {-x,-y}); shape.setPoint(1, {x,-y});
            shape.setPoint(2, {x,y}); shape.setPoint(3, {-x,y});
            shape.setPosition({t.position.x,t.position.y}); shape.setRotation(sf::radians(t.rotation)); shape.setFillColor(fill);
            if (debug) { shape.setOutlineColor(sf::Color::White); shape.setOutlineThickness(1.f); }
            window.draw(shape);
        } else if (const auto* poly = std::get_if<Polygon>(&collider.shape)) {
            sf::ConvexShape shape(poly->vertices.size());
            for (std::size_t i=0;i<poly->vertices.size();++i) shape.setPoint(i,{poly->vertices[i].x,poly->vertices[i].y});
            shape.setPosition({t.position.x,t.position.y}); shape.setRotation(sf::radians(t.rotation)); shape.setFillColor(fill);
            if (debug) { shape.setOutlineColor(sf::Color::White); shape.setOutlineThickness(1.f); }
            window.draw(shape);
        } else if (const auto* edge = std::get_if<Segment>(&collider.shape)) {
            const Vec2 a=t.pointToWorld(edge->a), b=t.pointToWorld(edge->b), d=b-a;
            sf::RectangleShape line({d.length(), 3.f});
            line.setPosition({a.x,a.y}); line.setRotation(sf::radians(std::atan2(d.y,d.x)));
            line.setFillColor(fill); window.draw(line);
        }
    }
}

void spawnBall() {
    BodyDef d; d.position = {120.f + static_cast<float>((spawned * 53) % 760), 65.f};
    d.velocity = {(static_cast<float>(spawned % 5) - 2.f) * 30.f, 0.f};
    BodyId id = world.createBody(d); world.addCircle(id, 12.f + static_cast<float>(spawned % 10));
    sceneBodies.push_back(id); ++spawned;
}
}

int main() {
    createScene();
    sf::RenderWindow window(sf::VideoMode({1000u, 700u}), "Physics Engine | SFML 3");
    window.setFramerateLimit(120);
    sf::Clock clock;
    std::cout << "Controls: Space spawn, P pause, R reset, F1 debug outlines, Esc quit\n";
    while (window.isOpen()) {
        while (const auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) window.close();
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                if (key->code == sf::Keyboard::Key::Escape) window.close();
                else if (key->code == sf::Keyboard::Key::Space) spawnBall();
                else if (key->code == sf::Keyboard::Key::P) paused = !paused;
                else if (key->code == sf::Keyboard::Key::F1) debug = !debug;
                else if (key->code == sf::Keyboard::Key::R) { paused = false; spawned = 0; createScene(); }
            }
        }
        const float dt = clock.restart().asSeconds();
        if (!paused) world.step(dt);
        window.clear(sf::Color(22, 25, 34));
        for (BodyId id : sceneBodies) if (const Body* b=world.body(id)) renderBody(window,*b);
        window.display();
    }
}
