#include "physics2d/Physics.hpp"

#include <SFML/Graphics.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <tuple>
#include <vector>

using namespace physics2d;

namespace {
constexpr unsigned kWindowWidth = 1280;
constexpr unsigned kWindowHeight = 800;
constexpr float kViewWidth = 920.f;
constexpr float kPanelX = 928.f;
constexpr float kPanelWidth = 352.f;
constexpr float kToolbarHeight = 50.f;

enum class Scene { Basic, Stacking, Materials, Joints, CCD };
enum class Page { Create, Inspect, World, Objects, Debug };
struct Rect {
    float x = 0, y = 0, width = 0, height = 0;
    bool contains(float px, float py) const { return px >= x && py >= y && px <= x + width && py <= y + height; }
};
struct Control { Rect bounds; std::string id; bool field = false; };
struct CreateOptions {
    float radius = 18.f, width = 90.f, height = 42.f, platformHeight = 14.f;
    float positionX = 320.f, positionY = 300.f;
    float velocityX = 0.f, velocityY = 0.f, angle = 0.f, mass = 0.f;
    float restitution = .05f, friction = .55f, staticFriction = .7f;
};
struct DebugFlags {
    bool outlines = true, aabbs = false, contacts = true, velocity = true;
    bool force = false, centers = true, sleeping = true, joints = true;
};

World world;
sf::Font font;
sf::View worldView;
std::vector<Control> controls;
BodyId selected = kInvalidBodyId;
BodyId playerBody = kInvalidBodyId;
Scene scene = Scene::Basic;
Page page = Page::Create;
CreateOptions creation;
DebugFlags debugFlags;
bool paused = false;
bool stepRequested = false;
bool dragging = false;
bool panning = false;
bool debugMaster = true;
bool moveLeft = false, moveRight = false, moveUp = false, moveDown = false;
bool jumpKeyDown = false;
std::string spawnMode = "select";
std::string focusedField;
std::string fieldBuffer;
std::string statusMessage = "Ready. Select a tool, then click the world.";
float simulationSpeed = 1.f;
float forceX = 0.f, forceY = 0.f, impulseX = 0.f, impulseY = 0.f;
Vec2 lastPanPixel{};
Vec2 dragOffset{};
Vec2 dragTarget{};
Vec2 dragLocalAnchor{};
std::size_t objectScroll = 0;
BodyId recentForceBody = kInvalidBodyId;
Vec2 recentForce{};
float recentForceSeconds = 0.f;

std::string number(float value, int precision = 2) {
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
void drawText(sf::RenderWindow& window, const std::string& value, float x, float y, unsigned size = 14,
              sf::Color color = sf::Color(222, 226, 234)) {
    sf::Text text(font, value, size);
    text.setPosition({x, y});
    text.setFillColor(color);
    window.draw(text);
}
void drawRect(sf::RenderWindow& window, Rect r, sf::Color fill, sf::Color outline = sf::Color::Transparent,
              float thickness = 0.f) {
    sf::RectangleShape shape({r.width, r.height});
    shape.setPosition({r.x, r.y});
    shape.setFillColor(fill);
    if (thickness > 0.f) { shape.setOutlineColor(outline); shape.setOutlineThickness(thickness); }
    window.draw(shape);
}
void drawLine(sf::RenderWindow& window, Vec2 a, Vec2 b, sf::Color color, float thickness = 1.5f) {
    const Vec2 delta = b - a;
    sf::RectangleShape line({delta.length(), thickness});
    line.setPosition({a.x, a.y});
    line.setRotation(sf::radians(std::atan2(delta.y, delta.x)));
    line.setFillColor(color);
    window.draw(line);
}
void addButton(sf::RenderWindow& window, const std::string& id, const std::string& label,
               float x, float y, float w, float h = 28.f, bool active = false) {
    const Rect bounds{x, y, w, h};
    controls.push_back({bounds, id, false});
    drawRect(window, bounds, active ? sf::Color(58, 111, 158) : sf::Color(47, 54, 66),
             active ? sf::Color(101, 172, 220) : sf::Color(68, 77, 92), 1.f);
    drawText(window, label, x + 7.f, y + 5.f, 13, sf::Color(231, 235, 241));
}
void addField(sf::RenderWindow& window, const std::string& id, const std::string& label,
              const std::string& value, float x, float y, float w = 157.f) {
    if (id.empty() || id == "unused") return;
    drawText(window, label, x, y, 12, sf::Color(159, 171, 187));
    const Rect bounds{x, y + 16.f, w, 25.f};
    controls.push_back({bounds, id, true});
    const bool active = focusedField == id;
    drawRect(window, bounds, active ? sf::Color(34, 51, 67) : sf::Color(32, 37, 47),
             active ? sf::Color(96, 175, 224) : sf::Color(62, 70, 84), 1.f);
    drawText(window, active ? fieldBuffer : value, x + 6.f, y + 19.f, 13,
             active ? sf::Color::White : sf::Color(213, 219, 228));
}
void fieldRow(sf::RenderWindow& window, float y,
              const std::string& idA, const std::string& labelA, const std::string& valueA,
              const std::string& idB, const std::string& labelB, const std::string& valueB) {
    addField(window, idA, labelA, valueA, kPanelX + 12.f, y, 157.f);
    addField(window, idB, labelB, valueB, kPanelX + 183.f, y, 157.f);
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

void addGround(World& target, float y = 650.f) {
    BodyDef ground; ground.type = BodyType::Static;
    const BodyId id = target.createBody(ground);
    target.addSegment(id, {24.f, y}, {896.f, y});
}
void createScene(Scene which) {
    WorldSettings settings;
    settings.gravity = {0.f, 950.f};
    settings.fixedTimeStep = 1.f / 120.f;
    settings.velocityIterations = 10;
    settings.positionIterations = 5;
    settings.maxSubSteps = 8;
    world = World(settings);
    selected = kInvalidBodyId;
    playerBody = kInvalidBodyId;
    moveLeft = moveRight = moveUp = moveDown = false;
    jumpKeyDown = false;
    dragging = false;
    panning = false;
    stepRequested = false;
    focusedField.clear();
    fieldBuffer.clear();
    objectScroll = 0;
    recentForceBody = kInvalidBodyId;
    recentForce = {};
    recentForceSeconds = 0.f;
    scene = which;
    paused = false;
    spawnMode = "select";
    addGround(world);
    if (which == Scene::Basic) {
        // Keep the default playground focused: one keyboard-controlled player
        // and a floor. The spawn menu builds the rest of the test scene.
    } else if (which == Scene::Stacking) {
        for (int row = 0; row < 7; ++row) {
            BodyDef box; box.position = {430.f + (row % 2 ? 36.f : 0.f), 615.f - row * 65.f};
            BodyId id = world.createBody(box); world.addBox(id, 70.f, 60.f);
        }
    } else if (which == Scene::Materials) {
        for (int i = 0; i < 4; ++i) {
            BodyDef platform; platform.type = BodyType::Static; platform.position = {130.f + 215.f * i, 470.f};
            BodyId p = world.createBody(platform);
            ColliderDef material; material.material.friction = .08f + .32f * i;
            material.material.staticFriction = material.material.friction * 1.25f;
            material.material.restitution = i == 3 ? .9f : .05f;
            world.addBox(p, 145.f, 18.f, material);
            BodyDef ball; ball.position = {platform.position.x - 45.f, 360.f};
            BodyId id = world.createBody(ball); world.addCircle(id, 18.f, material);
        }
    } else if (which == Scene::Joints) {
        BodyDef anchor; anchor.type = BodyType::Static; anchor.position = {250.f, 160.f};
        BodyId a = world.createBody(anchor);
        BodyDef bob; bob.position = {390.f, 210.f}; BodyId b = world.createBody(bob); world.addCircle(b, 22.f);
        DistanceJointDef spring; spring.bodyA = a; spring.bodyB = b; spring.length = 150.f; spring.stiffness = 9.f; spring.damping = 2.5f;
        world.createDistanceJoint(spring);
        anchor.position = {620.f, 190.f}; BodyId hinge = world.createBody(anchor);
        BodyDef arm; arm.position = {760.f, 190.f}; BodyId armId = world.createBody(arm); world.addBox(armId, 180.f, 24.f);
        RevoluteJointDef pivot; pivot.bodyA = hinge; pivot.bodyB = armId; pivot.localAnchorB = {-90.f, 0.f};
        world.createRevoluteJoint(pivot);
    } else {
        BodyDef wall; wall.type = BodyType::Static; wall.position = {720.f, 330.f}; wall.rotation = radians(25.f);
        BodyId barrier = world.createBody(wall); world.addBox(barrier, 360.f, 8.f);
        BodyDef wall2; wall2.type = BodyType::Static; wall2.position = {330.f, 500.f};
        BodyId thin = world.createBody(wall2); world.addBox(thin, 8.f, 260.f);
        for (int i = 0; i < 4; ++i) {
            BodyDef bullet; bullet.position = {60.f, 170.f + 76.f * i}; bullet.velocity = {900.f + 180.f * i, 200.f}; bullet.bullet = true;
            BodyId id = world.createBody(bullet); ColliderDef material; material.material.restitution = .45f;
            world.addCircle(id, 9.f, material);
        }
    }
    BodyDef player; player.position = {150.f, 585.f}; player.linearDamping = 1.4f;
    playerBody = world.createBody(player);
    ColliderDef playerMaterial; playerMaterial.material.friction = .85f; playerMaterial.material.staticFriction = 1.f;
    world.addBox(playerBody, 34.f, 42.f, playerMaterial);
    selected = playerBody;
    statusMessage = "Loaded scene: " + std::string(which == Scene::Basic ? "Basic collision" : which == Scene::Stacking ? "Stacking" : which == Scene::Materials ? "Material testing" : which == Scene::Joints ? "Springs and joints" : "CCD testing");
}

Body* selectedBody() { return selected ? world.body(selected) : nullptr; }
const ColliderDef* selectedCollider(const Body* body) {
    return body && !body->colliders().empty() ? &body->colliders().front() : nullptr;
}
std::string bodyTypeName(BodyType type) {
    if (type == BodyType::Static) return "Static";
    if (type == BodyType::Kinematic) return "Kinematic";
    return "Dynamic";
}
void spawnAt(Vec2 at, const std::string& kind, bool keepSpawnMenu = false) {
    BodyDef def;
    def.type = kind == "platform" ? BodyType::Static : BodyType::Dynamic;
    def.position = at;
    def.rotation = radians(creation.angle);
    def.velocity = {creation.velocityX, creation.velocityY};
    def.mass = creation.mass;
    ColliderDef collider;
    collider.material.restitution = creation.restitution;
    collider.material.friction = creation.friction;
    collider.material.staticFriction = creation.staticFriction;
    BodyId id = world.createBody(def);
    bool ok = false;
    if (kind == "circle") ok = world.addCircle(id, std::max(.1f, creation.radius), collider);
    else ok = world.addBox(id, std::max(.1f, creation.width), std::max(.1f, kind == "platform" ? creation.platformHeight : creation.height), collider);
    if (!ok) { world.destroyBody(id); statusMessage = "Could not create shape."; return; }
    selected = id;
    page = keepSpawnMenu ? Page::Create : Page::Inspect;
    statusMessage = "Created " + kind + " body #" + std::to_string(id) + ".";
}

bool applyNumericField(const std::string& id, const std::string& raw) {
    float value = 0.f;
    try { std::size_t used = 0; value = std::stof(raw, &used); if (used != raw.size() || !std::isfinite(value)) throw std::invalid_argument("invalid"); }
    catch (...) { statusMessage = "Invalid number. Use a finite numeric value."; return false; }
    if (id.rfind("new", 0) == 0 || id == "platformHeight") {
        if ((id == "newRadius" || id == "newWidth" || id == "newHeight" || id == "platformHeight" || id == "newMass") && value < 0.f) { statusMessage = "Size and mass must be nonnegative."; return false; }
        if (id == "newRadius") creation.radius = std::max(.1f, value);
        else if (id == "newWidth") creation.width = std::max(.1f, value);
        else if (id == "newHeight") creation.height = std::max(.1f, value);
        else if (id == "platformHeight") creation.platformHeight = std::max(.1f, value);
        else if (id == "newX") creation.positionX = value;
        else if (id == "newY") creation.positionY = value;
        else if (id == "newVx") creation.velocityX = value;
        else if (id == "newVy") creation.velocityY = value;
        else if (id == "newAngle") creation.angle = value;
        else if (id == "newMass") creation.mass = value;
        else if (id == "newRestitution") creation.restitution = clamp(value, 0.f, 1.f);
        else if (id == "newFriction") creation.friction = std::max(0.f, value);
        else if (id == "newStaticFriction") creation.staticFriction = std::max(0.f, value);
        statusMessage = "Creation defaults updated.";
        return true;
    }
    if (id == "forceX" || id == "forceY" || id == "impulseX" || id == "impulseY") {
        if (id == "forceX") forceX = value;
        else if (id == "forceY") forceY = value;
        else if (id == "impulseX") impulseX = value;
        else impulseY = value;
        statusMessage = "Force / impulse value updated.";
        return true;
    }
    if (id == "gravityX" || id == "gravityY" || id == "timeStep" || id == "simulationSpeed" || id == "velocityIterations" || id == "positionIterations" || id == "maxSubSteps") {
        WorldSettings settings = world.settings();
        if (id == "gravityX") settings.gravity.x = value;
        else if (id == "gravityY") settings.gravity.y = value;
        else if (id == "timeStep") { if (value <= 0.f) { statusMessage = "Time step must be positive."; return false; } settings.fixedTimeStep = value; }
        else if (id == "simulationSpeed") { if (value <= 0.f || value > 8.f) { statusMessage = "Simulation speed must be in (0, 8]."; return false; } simulationSpeed = value; }
        else {
            if (value < 1.f || value > 64.f || std::floor(value) != value) { statusMessage = "Solver counts must be integers from 1 to 64."; return false; }
            const int count = static_cast<int>(value);
            if (id == "velocityIterations") settings.velocityIterations = count;
            else if (id == "positionIterations") settings.positionIterations = count;
            else settings.maxSubSteps = count;
        }
        if (!world.setSettings(settings)) { statusMessage = "World setting rejected."; return false; }
        statusMessage = "World setting applied.";
        return true;
    }
    Body* body = selectedBody();
    if (!body) { statusMessage = "Select a body first."; return false; }
    if (id == "posX" || id == "posY" || id == "angle") {
        Vec2 position = body->position(); float rotation = body->rotation();
        if (id == "posX") position.x = value;
        else if (id == "posY") position.y = value;
        else rotation = radians(value);
        const bool ok = world.setTransform(selected, position, rotation);
        statusMessage = ok ? "Transform updated." : "Transform edit rejected.";
        return ok;
    }
    if (id == "velX" || id == "velY") {
        if (body->type() == BodyType::Static) { statusMessage = "Static bodies cannot have velocity."; return false; }
        Vec2 velocity = body->velocity(); if (id == "velX") velocity.x = value; else velocity.y = value;
        body->setVelocity(velocity); statusMessage = "Velocity updated."; return true;
    }
    if (id == "angularVelocity") {
        if (body->type() == BodyType::Static || body->fixedRotation()) { statusMessage = "Enable rotation on a moving body first."; return false; }
        body->setAngularVelocity(value); statusMessage = "Angular velocity updated."; return true;
    }
    if (id == "mass") {
        if (body->type() != BodyType::Dynamic) { statusMessage = "Mass is editable on dynamic bodies only."; return false; }
        if (value < 0.f) { statusMessage = "Mass cannot be negative."; return false; }
        const bool ok = world.setBodyMass(selected, value);
        statusMessage = ok ? "Mass and inertia updated." : "Mass edit rejected.";
        return ok;
    }
    if (id == "linearDamping" || id == "angularDamping") {
        float linear = body->linearDamping(), angular = body->angularDamping();
        if (value < 0.f) { statusMessage = "Damping cannot be negative."; return false; }
        if (id == "linearDamping") linear = value; else angular = value;
        const bool ok = world.setBodyDamping(selected, linear, angular);
        statusMessage = ok ? "Damping updated." : "Damping edit rejected.";
        return ok;
    }
    if (id == "gravityScale") {
        const bool ok = world.setGravityScale(selected, value);
        statusMessage = ok ? "Gravity scale updated." : "Gravity scale edit rejected.";
        return ok;
    }
    const ColliderDef* current = selectedCollider(body);
    if (!current) { statusMessage = "Body has no collider to edit."; return false; }
    ColliderDef next = *current;
    if (id == "restitution") next.material.restitution = clamp(value, 0.f, 1.f);
    else if (id == "friction") next.material.friction = std::max(0.f, value);
    else if (id == "staticFriction") next.material.staticFriction = std::max(0.f, value);
    else if (id == "radius") {
        if (value <= 0.f || !std::holds_alternative<Circle>(next.shape)) { statusMessage = "Radius must be positive on a circle."; return false; }
        std::get<Circle>(next.shape).radius = value;
    } else if (id == "boxWidth" || id == "boxHeight") {
        if (value <= 0.f || !std::holds_alternative<Box>(next.shape)) { statusMessage = "Box dimensions must be positive on a box."; return false; }
        if (id == "boxWidth") std::get<Box>(next.shape).width = value; else std::get<Box>(next.shape).height = value;
    } else return false;
    const bool ok = world.updateCollider(selected, 0, next);
    statusMessage = ok ? "Collider property applied." : "Collider edit rejected.";
    return ok;
}

void duplicateSelected() {
    const Body* source = selectedBody();
    if (!source) return;
    BodyDef def; def.type = source->type(); def.position = source->position() + Vec2{28.f, -24.f};
    def.rotation = source->rotation(); def.velocity = source->velocity(); def.angularVelocity = source->angularVelocity();
    def.mass = source->mass(); def.linearDamping = source->linearDamping(); def.angularDamping = source->angularDamping();
    def.gravityScale = source->gravityScale(); def.fixedRotation = source->fixedRotation(); def.bullet = source->bullet();
    BodyId id = world.createBody(def);
    for (const ColliderDef& collider : source->colliders()) world.addCollider(id, collider);
    selected = id; statusMessage = "Duplicated body.";
}
void deleteSelected() {
    if (!selected) return;
    if (selected == playerBody) playerBody = kInvalidBodyId;
    if (selected == recentForceBody) { recentForceBody = kInvalidBodyId; recentForce = {}; recentForceSeconds = 0.f; }
    world.destroyBody(selected); selected = kInvalidBodyId; dragging = false; statusMessage = "Deleted selected body.";
}
void applyForceOrImpulse(bool impulse) {
    Body* body = selectedBody();
    if (!body || body->type() != BodyType::Dynamic) { statusMessage = "Select a dynamic body first."; return; }
    const Vec2 value = impulse ? Vec2{impulseX, impulseY} : Vec2{forceX, forceY};
    if (value.lengthSquared() <= kEpsilon * kEpsilon) { statusMessage = "Enter a non-zero force or impulse first."; return; }
    if (impulse) body->applyImpulse(value); else body->applyForce(value);
    if (!impulse) { recentForceBody = selected; recentForce = value; recentForceSeconds = 1.f; }
    statusMessage = impulse ? "Impulse applied at the body center." : "Force applied at the body center.";
}

void handleButton(const std::string& id) {
    if (id.rfind("tab-", 0) == 0) {
        const std::string p = id.substr(4);
        if (p == "create") page = Page::Create; else if (p == "inspect") page = Page::Inspect;
        else if (p == "world") page = Page::World; else if (p == "objects") page = Page::Objects; else page = Page::Debug;
    } else if (id == "play") { paused = !paused; statusMessage = paused ? "Simulation paused." : "Simulation running."; }
    else if (id == "step") { paused = true; stepRequested = true; statusMessage = "Advanced one fixed step."; }
    else if (id == "reset") createScene(scene);
    else if (id == "clear") {
        world.clear(); selected = kInvalidBodyId; playerBody = kInvalidBodyId;
        dragging = false; moveLeft = moveRight = moveUp = moveDown = false; jumpKeyDown = false; stepRequested = false;
        recentForceBody = kInvalidBodyId; recentForce = {}; recentForceSeconds = 0.f;
        statusMessage = "World cleared.";
    }
    else if (id == "circle" || id == "box" || id == "platform") { spawnMode = id; statusMessage = "Click the world to place a " + id + "."; }
    else if (id == "spawn-circle" || id == "spawn-box" || id == "spawn-platform") {
        const std::string kind = id.substr(6);
        spawnAt({creation.positionX, creation.positionY}, kind, true);
    }
    else if (id == "select" || id == "move") { spawnMode = id; statusMessage = id == "move" ? "Move tool active: drag bodies." : "Select tool active: click a body to inspect it."; }
    else if (id == "debugMaster") debugMaster = !debugMaster;
    else if (id == "duplicate") duplicateSelected();
    else if (id == "delete") deleteSelected();
    else if (id == "force") applyForceOrImpulse(false);
    else if (id == "impulse") applyForceOrImpulse(true);
    else if (id == "stop") { if (Body* b = selectedBody()) { b->setVelocity({}); b->setAngularVelocity(0.f); statusMessage = "Velocity reset."; } }
    else if (id == "wake") { if (Body* b = selectedBody()) { b->setAwake(true); statusMessage = "Body awakened."; } }
    else if (id == "type") {
        if (Body* b = selectedBody()) {
            const BodyType next = b->type() == BodyType::Dynamic ? BodyType::Static : b->type() == BodyType::Static ? BodyType::Kinematic : BodyType::Dynamic;
            const bool ok = world.setBodyType(selected, next);
            statusMessage = ok ? "Body type: " + bodyTypeName(next) + "." : "Body type change rejected.";
        }
    } else if (id == "sensor" || id == "bullet" || id == "fixed") {
        if (Body* b = selectedBody()) {
            if (id == "bullet") { const bool enabled = !b->bullet(); const bool ok = world.setBullet(selected, enabled); statusMessage = ok ? (enabled ? "CCD enabled." : "CCD disabled.") : "CCD change rejected."; }
            else if (id == "fixed") { const bool fixed = !b->fixedRotation(); const bool ok = world.setFixedRotation(selected, fixed); statusMessage = ok ? (fixed ? "Rotation locked." : "Rotation unlocked.") : "Rotation change rejected."; }
            else if (const ColliderDef* c = selectedCollider(b)) {
                ColliderDef next = *c; next.sensor = !next.sensor;
                if (world.updateCollider(selected, 0, next)) statusMessage = next.sensor ? "Sensor enabled: contacts do not resolve." : "Sensor disabled.";
                else statusMessage = "Sensor change rejected.";
            }
        }
    } else if (id == "scene-basic") createScene(Scene::Basic);
    else if (id == "scene-stack") createScene(Scene::Stacking);
    else if (id == "scene-material") createScene(Scene::Materials);
    else if (id == "scene-joints") createScene(Scene::Joints);
    else if (id == "scene-ccd") createScene(Scene::CCD);
    else if (id == "cameraReset") { worldView.setCenter({460.f, 375.f}); worldView.setSize({920.f, 750.f}); }
    else if (id.rfind("debug-", 0) == 0) {
        const std::string which = id.substr(6);
        if (which == "outlines") debugFlags.outlines = !debugFlags.outlines;
        else if (which == "aabbs") debugFlags.aabbs = !debugFlags.aabbs;
        else if (which == "contacts") debugFlags.contacts = !debugFlags.contacts;
        else if (which == "velocity") debugFlags.velocity = !debugFlags.velocity;
        else if (which == "force") debugFlags.force = !debugFlags.force;
        else if (which == "centers") debugFlags.centers = !debugFlags.centers;
        else if (which == "sleep") debugFlags.sleeping = !debugFlags.sleeping;
        else if (which == "joints") debugFlags.joints = !debugFlags.joints;
    } else if (id.rfind("object-", 0) == 0) {
        selected = static_cast<BodyId>(std::strtoul(id.c_str() + 7, nullptr, 10));
        page = Page::Inspect;
    }
}

void handleUiClick(float x, float y) {
    for (auto it = controls.rbegin(); it != controls.rend(); ++it) {
        if (!it->bounds.contains(x, y)) continue;
        if (it->field) { focusedField = it->id; fieldBuffer.clear(); return; }
        focusedField.clear(); handleButton(it->id); return;
    }
    if (x >= kPanelX || y < kToolbarHeight) focusedField.clear();
}
bool inViewport(float x, float y) { return x >= 0 && x < kViewWidth && y >= kToolbarHeight && y < kWindowHeight; }
Vec2 worldPoint(sf::RenderWindow& window, sf::Vector2i pixel) {
    const sf::Vector2f p = window.mapPixelToCoords(pixel, worldView);
    return {p.x, p.y};
}
void selectAt(Vec2 p) {
    const std::vector<BodyId> hits = world.queryPoint(p);
    selected = kInvalidBodyId;
    const auto ids = world.bodyIds();
    for (auto it = ids.rbegin(); it != ids.rend(); ++it) {
        if (std::find(hits.begin(), hits.end(), *it) != hits.end()) { selected = *it; break; }
    }
    if (selected) {
        page = Page::Inspect;
        statusMessage = "Selected body #" + std::to_string(selected) + ".";
    } else statusMessage = "Selection cleared.";
}
BodyId controlledBodyId() {
    if (selected) {
        const Body* current = world.body(selected);
        return current && current->enabled() && current->type() == BodyType::Dynamic ? selected : kInvalidBodyId;
    }
    const Body* player = world.body(playerBody);
    return player && player->enabled() && player->type() == BodyType::Dynamic ? playerBody : kInvalidBodyId;
}
bool bodyGrounded(BodyId id) {
    if (!id) return false;
    for (const DebugContact& contact : world.debugContacts()) {
        if (contact.sensor) continue;
        if (contact.bodyA == id && contact.normal.y > .55f) return true;
        if (contact.bodyB == id && contact.normal.y < -.55f) return true;
    }
    return false;
}
void jumpControlledBody() {
    const BodyId id = controlledBodyId();
    Body* controlled = world.body(id);
    if (!controlled) { statusMessage = "Select a dynamic body to control."; return; }
    if (!bodyGrounded(id)) { statusMessage = "Jump requires contact with a non-sensor surface."; return; }
    controlled->applyImpulse({0.f, -controlled->mass() * 390.f});
    statusMessage = "Jump impulse applied to body #" + std::to_string(id) + ".";
}
void updateControlledInput() {
    const BodyId id = controlledBodyId();
    Body* controlled = world.body(id);
    if (!controlled || focusedField.size() || paused) return;
    const float horizontal = static_cast<float>(moveRight) - static_cast<float>(moveLeft);
    const float vertical = static_cast<float>(moveDown) - static_cast<float>(moveUp);
    const float targetX = horizontal * 260.f;
    const float desiredForceX = (targetX - controlled->velocity().x) * controlled->mass() * 9.f;
    const float maxForceX = controlled->mass() * 1800.f;
    const float forceXValue = clamp(desiredForceX, -maxForceX, maxForceX);
    const float forceYValue = vertical * controlled->mass() * 1250.f;
    if (horizontal != 0.f || std::abs(controlled->velocity().x) > 1.f || vertical != 0.f)
        controlled->applyForce({forceXValue, forceYValue});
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

void drawToolbar(sf::RenderWindow& window) {
    drawRect(window, {0, 0, kViewWidth, kToolbarHeight}, sf::Color(27, 31, 40));
    const float y = 8.f; float x = 7.f;
    const std::vector<std::tuple<std::string, std::string, float, bool>> buttons{
        {"play", paused ? "Resume" : "Pause", 72.f, paused}, {"step", "Step", 52.f, false}, {"reset", "Reset", 55.f, false},
        {"clear", "Clear", 52.f, false}, {"circle", "Circle", 60.f, spawnMode == "circle"}, {"box", "Box", 48.f, spawnMode == "box"},
        {"platform", "Platform", 72.f, spawnMode == "platform"}, {"select", "Select", 58.f, spawnMode == "select"},
        {"move", "Move", 48.f, spawnMode == "move"}, {"debugMaster", "Overlays", 70.f, debugMaster},
        {"tab-create", "Spawn Menu", 88.f, page == Page::Create}, {"tab-debug", "Debug Menu", 88.f, page == Page::Debug}};
    for (const auto& [id, label, width, active] : buttons) { addButton(window, id, label, x, y, width, 34.f, active); x += width + 4.f; }
}

void drawPanel(sf::RenderWindow& window) {
    drawRect(window, {kPanelX, 0, kPanelWidth, static_cast<float>(kWindowHeight)}, sf::Color(29, 33, 42));
    drawRect(window, {kPanelX, 0, 1.f, static_cast<float>(kWindowHeight)}, sf::Color(71, 79, 93));
    drawText(window, "PHYSICS PLAYGROUND", kPanelX + 12, 12, 16, sf::Color(242, 244, 247));
    drawText(window, paused ? "PAUSED" : "RUNNING", kPanelX + 248, 15, 11, paused ? sf::Color(250, 193, 99) : sf::Color(115, 218, 157));
    const std::vector<std::pair<std::string, std::string>> tabs{{"create","Spawn"},{"inspect","Inspect"},{"world","World"},{"objects","Objects"},{"debug","Debug"}};
    float tx = kPanelX + 8.f;
    for (const auto& [id, label] : tabs) { addButton(window, "tab-" + id, label, tx, 44.f, 65.f, 27.f, (id == "create" && page == Page::Create) || (id == "inspect" && page == Page::Inspect) || (id == "world" && page == Page::World) || (id == "objects" && page == Page::Objects) || (id == "debug" && page == Page::Debug)); tx += 67.f; }

    if (page == Page::Create) {
        drawText(window, "SPAWN MENU", kPanelX + 12, 86, 13, sf::Color(130, 197, 232));
        drawText(window, "Set position and size, then create directly here.", kPanelX + 12, 108, 11, sf::Color(157, 167, 181));
        fieldRow(window, 131, "newRadius", "Circle radius", number(creation.radius), "newWidth", "Box/platform width", number(creation.width));
        fieldRow(window, 177, "newHeight", "Box height", number(creation.height), "platformHeight", "Platform thickness", number(creation.platformHeight));
        fieldRow(window, 223, "newX", "Position X", number(creation.positionX), "newY", "Position Y", number(creation.positionY));
        fieldRow(window, 269, "newAngle", "Platform angle (deg)", number(creation.angle), "newVx", "Initial velocity X", number(creation.velocityX));
        fieldRow(window, 315, "newVy", "Initial velocity Y", number(creation.velocityY), "newMass", "Mass (0 = density)", number(creation.mass));
        fieldRow(window, 361, "newRestitution", "Restitution [0,1]", number(creation.restitution), "newFriction", "Dynamic friction", number(creation.friction));
        fieldRow(window, 407, "newStaticFriction", "Static friction", number(creation.staticFriction), "unused", "", "");
        addButton(window, "spawn-circle", "Create Circle", kPanelX + 12, 466, 102, 34);
        addButton(window, "spawn-box", "Create Box", kPanelX + 123, 466, 101, 34);
        addButton(window, "spawn-platform", "Create Platform", kPanelX + 233, 466, 107, 34);
        drawText(window, "Platform is static. It uses the X/Y, width,", kPanelX + 12, 519, 12, sf::Color(190, 198, 209));
        drawText(window, "thickness and angle fields above.", kPanelX + 12, 538, 12, sf::Color(190, 198, 209));
        drawText(window, "Toolbar tools place shapes at the cursor.", kPanelX + 12, 565, 11, sf::Color(164, 174, 189));
    } else if (page == Page::Inspect) {
        const Body* body = selectedBody();
        if (!body) drawText(window, "Click a body in the viewport or object list.", kPanelX + 12, 92, 13, sf::Color(174, 184, 198));
        else {
            drawText(window, "BODY #" + std::to_string(body->id()) + "  " + bodyTypeName(body->type()), kPanelX + 12, 82, 13, sf::Color(130, 197, 232));
            const ColliderDef* c = selectedCollider(body);
            drawText(window, "Mass " + number(body->mass()) + "  invMass " + number(body->inverseMass()) + "  inertia " + number(body->inertia()), kPanelX + 12, 102, 10, sf::Color(180, 188, 199));
            drawText(window, std::string(body->awake() ? "Awake" : "Sleeping") + "  |  " + (c ? (std::holds_alternative<Circle>(c->shape) ? "Circle" : std::holds_alternative<Box>(c->shape) ? "Box" : std::holds_alternative<Polygon>(c->shape) ? "Polygon" : "Segment") : "No collider") + "  | speed " + number(body->velocity().length()), kPanelX + 12, 119, 10, sf::Color(180, 188, 199));
            if (body->type() == BodyType::Dynamic) drawText(window, "Controls: A/D move  W/S thrust  Space jump", kPanelX + 12, 130, 10, sf::Color(103, 208, 232));
            fieldRow(window, 143, "posX", "Position X", number(body->position().x), "posY", "Position Y", number(body->position().y));
            fieldRow(window, 189, "angle", "Rotation (deg)", number(degrees(body->rotation())), "velX", "Velocity X", number(body->velocity().x));
            fieldRow(window, 235, "velY", "Velocity Y", number(body->velocity().y), "angularVelocity", "Angular velocity", number(body->angularVelocity()));
            fieldRow(window, 281, "mass", "Mass (0 = auto)", number(body->mass()), "restitution", "Restitution", number(c ? c->material.restitution : 0.f));
            fieldRow(window, 327, "friction", "Dynamic friction", number(c ? c->material.friction : 0.f), "staticFriction", "Static friction", number(c ? c->material.staticFriction : 0.f));
            fieldRow(window, 373, "linearDamping", "Linear damping", number(body->linearDamping()), "angularDamping", "Angular damping", number(body->angularDamping()));
            if (c && std::holds_alternative<Circle>(c->shape)) fieldRow(window, 419, "gravityScale", "Gravity scale", number(body->gravityScale()), "radius", "Circle radius", number(std::get<Circle>(c->shape).radius));
            else if (c && std::holds_alternative<Box>(c->shape)) { const Box box = std::get<Box>(c->shape); fieldRow(window, 419, "gravityScale", "Gravity scale", number(body->gravityScale()), "boxWidth", "Box width", number(box.width)); fieldRow(window, 465, "boxHeight", "Box height", number(box.height), "unused", "", ""); }
            else fieldRow(window, 419, "gravityScale", "Gravity scale", number(body->gravityScale()), "unused", "", "");
            addButton(window, "type", "Type: " + bodyTypeName(body->type()), kPanelX + 12, 514, 103, 27);
            addButton(window, "sensor", std::string("Sensor ") + (c && c->sensor ? "ON" : "OFF"), kPanelX + 121, 514, 67, 27, c && c->sensor);
            addButton(window, "bullet", std::string("CCD ") + (body->bullet() ? "ON" : "OFF"), kPanelX + 194, 514, 65, 27, body->bullet());
            addButton(window, "fixed", std::string("Fixed R ") + (body->fixedRotation() ? "ON" : "OFF"), kPanelX + 265, 514, 77, 27, body->fixedRotation());
            addButton(window, "duplicate", "Duplicate", kPanelX + 12, 550, 95, 27);
            addButton(window, "delete", "Delete", kPanelX + 113, 550, 78, 27);
            addButton(window, "stop", "Stop motion", kPanelX + 197, 550, 98, 27);
            addButton(window, "wake", "Wake", kPanelX + 301, 550, 41, 27);
            drawText(window, "FORCE / IMPULSE  (center; Y+ is downward)", kPanelX + 12, 590, 12, sf::Color(130, 197, 232));
            fieldRow(window, 610, "forceX", "Force X (engine units)", number(forceX), "forceY", "Force Y (engine units)", number(forceY));
            fieldRow(window, 656, "impulseX", "Impulse X", number(impulseX), "impulseY", "Impulse Y", number(impulseY));
            addButton(window, "force", "Apply force", kPanelX + 12, 710, 104, 30);
            addButton(window, "impulse", "Apply impulse", kPanelX + 124, 710, 112, 30);
        }
    } else if (page == Page::World) {
        const WorldSettings& s = world.settings();
        drawText(window, "SCENE CONFIGURATION", kPanelX + 12, 86, 13, sf::Color(130, 197, 232));
        fieldRow(window, 108, "gravityX", "Gravity X", number(s.gravity.x), "gravityY", "Gravity Y", number(s.gravity.y));
        fieldRow(window, 154, "timeStep", "Fixed timestep", number(s.fixedTimeStep, 4), "simulationSpeed", "Simulation speed", number(simulationSpeed));
        fieldRow(window, 200, "velocityIterations", "Velocity iterations", std::to_string(s.velocityIterations), "positionIterations", "Position iterations", std::to_string(s.positionIterations));
            fieldRow(window, 246, "maxSubSteps", "Max frame substeps", std::to_string(s.maxSubSteps), "unused", "", "");
        drawText(window, "EXAMPLE SCENES", kPanelX + 12, 315, 13, sf::Color(130, 197, 232));
        addButton(window, "scene-basic", "Basic collision", kPanelX + 12, 340, 156, 32, scene == Scene::Basic);
        addButton(window, "scene-stack", "Stacking", kPanelX + 178, 340, 162, 32, scene == Scene::Stacking);
        addButton(window, "scene-material", "Materials", kPanelX + 12, 381, 156, 32, scene == Scene::Materials);
        addButton(window, "scene-joints", "Springs / joints", kPanelX + 178, 381, 162, 32, scene == Scene::Joints);
        addButton(window, "scene-ccd", "CCD test", kPanelX + 12, 422, 156, 32, scene == Scene::CCD);
        addButton(window, "cameraReset", "Reset camera", kPanelX + 178, 422, 162, 32);
        drawText(window, "Each preset rebuilds the same physics world.", kPanelX + 12, 474, 12, sf::Color(185, 194, 205));
        drawText(window, "Current fixed step: " + number(s.fixedTimeStep, 5) + " s", kPanelX + 12, 505, 12, sf::Color(185, 194, 205));
        drawText(window, "Status: " + std::string(paused ? "paused" : "running"), kPanelX + 12, 530, 12, paused ? sf::Color(250, 193, 99) : sf::Color(115, 218, 157));
        drawText(window, "A/D move, W/S vertical, Space jump", kPanelX + 12, 568, 11, sf::Color(164, 174, 189));
        drawText(window, "P pause  |  . step  |  R reset  |  F1 debug", kPanelX + 12, 587, 11, sf::Color(164, 174, 189));
    } else if (page == Page::Objects) {
        const auto ids = world.bodyIds();
        drawText(window, "OBJECTS  (" + std::to_string(ids.size()) + ")", kPanelX + 12, 86, 13, sf::Color(130, 197, 232));
        drawText(window, "Click an entry to select it in the viewport.", kPanelX + 12, 108, 11, sf::Color(164, 174, 189));
        for (std::size_t index = objectScroll; index < ids.size() && index < objectScroll + 24; ++index) {
            const Body* b = world.body(ids[index]); if (!b) continue;
            const std::string name = "#" + std::to_string(b->id()) + "  " + bodyTypeName(b->type()) + "  (" + number(b->position().x, 0) + ", " + number(b->position().y, 0) + ")";
            addButton(window, "object-" + std::to_string(b->id()), name, kPanelX + 12, 134.f + static_cast<float>(index - objectScroll) * 25.f, 328.f, 22.f, b->id() == selected);
        }
        drawText(window, "Mouse wheel over this list scrolls entries.", kPanelX + 12, 755, 11, sf::Color(164, 174, 189));
    } else {
        drawText(window, "DEBUG MENU", kPanelX + 12, 86, 13, sf::Color(130, 197, 232));
        drawText(window, "Toggle each live physics overlay below.", kPanelX + 12, 105, 11, sf::Color(157, 167, 181));
        addButton(window, "debug-outlines", "Collider outlines", kPanelX + 12, 124, 156, 30, debugFlags.outlines);
        addButton(window, "debug-aabbs", "AABB bounds", kPanelX + 178, 124, 162, 30, debugFlags.aabbs);
        addButton(window, "debug-contacts", "Contact points / normals", kPanelX + 12, 163, 328, 30, debugFlags.contacts);
        addButton(window, "debug-velocity", "Velocity arrows", kPanelX + 12, 202, 156, 30, debugFlags.velocity);
        addButton(window, "debug-force", "Force arrows", kPanelX + 178, 202, 162, 30, debugFlags.force);
        addButton(window, "debug-centers", "Body centers", kPanelX + 12, 241, 156, 30, debugFlags.centers);
        addButton(window, "debug-sleep", "Sleeping state", kPanelX + 178, 241, 162, 30, debugFlags.sleeping);
        addButton(window, "debug-joints", "Joint connections", kPanelX + 12, 280, 156, 30, debugFlags.joints);
        drawText(window, "LEGEND", kPanelX + 12, 335, 13, sf::Color(130, 197, 232));
        drawLine(window, {kPanelX + 16, 372}, {kPanelX + 58, 372}, sf::Color(90, 215, 245), 2.f); drawText(window, "Velocity", kPanelX + 70, 363, 12);
        drawLine(window, {kPanelX + 16, 398}, {kPanelX + 58, 398}, sf::Color(250, 160, 60), 2.f); drawText(window, "Accumulated force", kPanelX + 70, 389, 12);
        sf::CircleShape marker(4.f); marker.setPosition({kPanelX + 12, 417}); marker.setFillColor(sf::Color(255, 92, 190)); window.draw(marker); drawText(window, "Contact point and normal", kPanelX + 29, 414, 12);
        drawRect(window, {kPanelX + 12, 445, 16, 12}, sf::Color::Transparent, sf::Color(245, 170, 75), 1.f); drawText(window, "Collider AABB", kPanelX + 40, 442, 12);
        drawText(window, "Vectors use world units with visual scale.", kPanelX + 12, 485, 11, sf::Color(164, 174, 189));
        drawText(window, "The selected dynamic body receives WASD.", kPanelX + 12, 504, 11, sf::Color(164, 174, 189));
    }
    const sf::Color statusColor = statusMessage.find("Invalid") != std::string::npos || statusMessage.find("rejected") != std::string::npos ? sf::Color(240, 132, 115) : sf::Color(147, 158, 175);
    drawText(window, statusMessage.substr(0, 46), kPanelX + 12, 774, 10, statusColor);
}

void drawJoints(sf::RenderWindow& window) {
    if (!debugMaster || !debugFlags.joints) return;
    for (const DebugJoint& joint : world.debugJoints()) {
        drawLine(window, joint.anchorA, joint.anchorB, sf::Color(164, 112, 240), 2.f);
        sf::CircleShape a(3.f), b(3.f); a.setPosition({joint.anchorA.x - 3.f, joint.anchorA.y - 3.f}); b.setPosition({joint.anchorB.x - 3.f, joint.anchorB.y - 3.f});
        a.setFillColor(sf::Color(194, 158, 252)); b.setFillColor(sf::Color(194, 158, 252)); window.draw(a); window.draw(b);
    }
}

void handleFieldCommit() {
    if (focusedField.empty()) return;
    applyNumericField(focusedField, fieldBuffer);
    focusedField.clear(); fieldBuffer.clear();
}

bool loadUiFont(const char* executablePath) {
    std::vector<std::filesystem::path> candidates;
    if (executablePath && *executablePath) {
        std::error_code error;
        const auto absoluteExecutable = std::filesystem::absolute(executablePath, error);
        if (!error) candidates.push_back(absoluteExecutable.parent_path() / "assets" / "fonts" / "Roboto.ttf");
    }
    candidates.emplace_back("assets/fonts/Roboto.ttf");
#ifdef _WIN32
    candidates.emplace_back("C:/Windows/Fonts/segoeui.ttf");
    candidates.emplace_back("C:/Windows/Fonts/arial.ttf");
#else
    candidates.emplace_back("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf");
    candidates.emplace_back("/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf");
#endif
    for (const auto& candidate : candidates)
        if (font.openFromFile(candidate.string())) return true;
    return false;
}

} // namespace

int main(int argc, char** argv) {
    if (!loadUiFont(argc > 0 ? argv[0] : nullptr)) {
        std::cerr << "Could not load the bundled Roboto font or a system fallback.\n"; return 1;
    }
    worldView.setSize({kViewWidth, 750.f});
    worldView.setCenter({460.f, 375.f});
    worldView.setViewport(sf::FloatRect({0.f, kToolbarHeight / static_cast<float>(kWindowHeight)},
                                        {kViewWidth / static_cast<float>(kWindowWidth), (kWindowHeight - kToolbarHeight) / static_cast<float>(kWindowHeight)}));
    createScene(Scene::Basic);
    sf::RenderWindow window(sf::VideoMode({kWindowWidth, kWindowHeight}), "Physics Engine | Interactive Playground");
    window.setFramerateLimit(60);
    sf::Clock clock;
    char suppressTextCharacter = 0;
    while (window.isOpen()) {
        while (const auto event = window.pollEvent()) {
            if (event->is<sf::Event::Closed>()) window.close();
            if (!event->is<sf::Event::TextEntered>() && suppressTextCharacter) suppressTextCharacter = 0;
            if (const auto* released = event->getIf<sf::Event::KeyReleased>()) {
                if (released->code == sf::Keyboard::Key::Space) jumpKeyDown = false;
                else if (released->code == sf::Keyboard::Key::A) moveLeft = false;
                else if (released->code == sf::Keyboard::Key::D) moveRight = false;
                else if (released->code == sf::Keyboard::Key::W) moveUp = false;
                else if (released->code == sf::Keyboard::Key::S) moveDown = false;
            }
            if (const auto* text = event->getIf<sf::Event::TextEntered>()) {
                if (!focusedField.empty() && text->unicode < 128) {
                    const char ch = static_cast<char>(text->unicode);
                    if (ch == suppressTextCharacter) { suppressTextCharacter = 0; continue; }
                    if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.') fieldBuffer.push_back(ch);
                }
            }
            if (const auto* key = event->getIf<sf::Event::KeyPressed>()) {
                if (!focusedField.empty()) {
                    if (key->code == sf::Keyboard::Key::Backspace && !fieldBuffer.empty()) fieldBuffer.pop_back();
                    else if (key->code == sf::Keyboard::Key::Enter) handleFieldCommit();
                    else if (key->code == sf::Keyboard::Key::Escape) { focusedField.clear(); fieldBuffer.clear(); }
                    else {
                        char ch = 0;
                        switch (key->code) {
                            case sf::Keyboard::Key::Num0: ch = '0'; break; case sf::Keyboard::Key::Num1: ch = '1'; break;
                            case sf::Keyboard::Key::Num2: ch = '2'; break; case sf::Keyboard::Key::Num3: ch = '3'; break;
                            case sf::Keyboard::Key::Num4: ch = '4'; break; case sf::Keyboard::Key::Num5: ch = '5'; break;
                            case sf::Keyboard::Key::Num6: ch = '6'; break; case sf::Keyboard::Key::Num7: ch = '7'; break;
                            case sf::Keyboard::Key::Num8: ch = '8'; break; case sf::Keyboard::Key::Num9: ch = '9'; break;
                            case sf::Keyboard::Key::Period: ch = '.'; break;
                            case sf::Keyboard::Key::Hyphen: case sf::Keyboard::Key::Subtract: ch = '-'; break;
                            default: break;
                        }
                        if (ch) { fieldBuffer.push_back(ch); suppressTextCharacter = ch; }
                    }
                    continue;
                }
                if (key->code == sf::Keyboard::Key::Escape) { selected = kInvalidBodyId; dragging = false; }
                else if (key->code == sf::Keyboard::Key::A) moveLeft = true;
                else if (key->code == sf::Keyboard::Key::D) moveRight = true;
                else if (key->code == sf::Keyboard::Key::W) moveUp = true;
                else if (key->code == sf::Keyboard::Key::S) moveDown = true;
                else if (key->code == sf::Keyboard::Key::Space) {
                    if (!jumpKeyDown) jumpControlledBody();
                    jumpKeyDown = true;
                }
                else if (key->code == sf::Keyboard::Key::P) paused = !paused;
                else if (key->code == sf::Keyboard::Key::Period) { paused = true; stepRequested = true; }
                else if (key->code == sf::Keyboard::Key::R) createScene(scene);
                else if (key->code == sf::Keyboard::Key::F1) debugMaster = !debugMaster;
                else if (key->code == sf::Keyboard::Key::Delete) deleteSelected();
                else if (key->code >= sf::Keyboard::Key::Num1 && key->code <= sf::Keyboard::Key::Num5) {
                    const int index = static_cast<int>(key->code) - static_cast<int>(sf::Keyboard::Key::Num1);
                    createScene(static_cast<Scene>(index));
                }
            }
            if (const auto* pressed = event->getIf<sf::Event::MouseButtonPressed>()) {
                const float px = static_cast<float>(pressed->position.x), py = static_cast<float>(pressed->position.y);
                if (pressed->button == sf::Mouse::Button::Middle && inViewport(px, py)) { panning = true; lastPanPixel = {px, py}; continue; }
                if (pressed->button != sf::Mouse::Button::Left) continue;
                const bool onControl = std::any_of(controls.begin(), controls.end(), [&](const Control& c) { return c.bounds.contains(px, py); });
                if (onControl || px >= kPanelX || py < kToolbarHeight) { handleUiClick(px, py); continue; }
                focusedField.clear();
                if (!inViewport(px, py)) continue;
                const Vec2 point = worldPoint(window, pressed->position);
                if (spawnMode == "circle" || spawnMode == "box" || spawnMode == "platform") {
                    spawnAt(point, spawnMode); spawnMode = "select";
                } else if (spawnMode == "move") {
                    dragging = false;
                    selectAt(point);
                    if (Body* body = selectedBody()) {
                        dragging = true; dragTarget = point; dragOffset = body->position() - point;
                        dragLocalAnchor = body->transform().pointToLocal(point);
                    }
                } else {
                    dragging = false;
                    selectAt(point);
                }
            }
            if (const auto* released = event->getIf<sf::Event::MouseButtonReleased>()) {
                if (released->button == sf::Mouse::Button::Middle) panning = false;
                if (released->button == sf::Mouse::Button::Left) dragging = false;
            }
            if (const auto* moved = event->getIf<sf::Event::MouseMoved>()) {
                const float px = static_cast<float>(moved->position.x), py = static_cast<float>(moved->position.y);
                if (panning) {
                    const Vec2 delta{px - lastPanPixel.x, py - lastPanPixel.y};
                    const sf::Vector2f size = worldView.getSize();
                    worldView.move({-delta.x * size.x / kViewWidth, -delta.y * size.y / (kWindowHeight - kToolbarHeight)});
                    lastPanPixel = {px, py};
                } else if (dragging && inViewport(px, py)) {
                    dragTarget = worldPoint(window, moved->position);
                    if (paused || (selectedBody() && selectedBody()->type() != BodyType::Dynamic)) {
                        if (Body* body = selectedBody()) world.setTransform(selected, dragTarget + dragOffset, body->rotation());
                    } else if (Body* body = selectedBody()) {
                        const Vec2 anchor = body->transform().pointToWorld(dragLocalAnchor);
                        recentForceBody = selected;
                        recentForce = (dragTarget - anchor) * 100.f - body->velocity() * 18.f;
                        recentForceSeconds = 0.25f;
                    }
                }
            }
            if (const auto* wheel = event->getIf<sf::Event::MouseWheelScrolled>()) {
                const float px = static_cast<float>(wheel->position.x), py = static_cast<float>(wheel->position.y);
                if (px >= kPanelX && page == Page::Objects) {
                    if (wheel->delta < 0) objectScroll = std::min(objectScroll + 1, world.bodyCount());
                    else if (objectScroll > 0) --objectScroll;
                } else if (inViewport(px, py)) {
                    const Vec2 before = worldPoint(window, wheel->position);
                    worldView.zoom(wheel->delta > 0 ? .9f : 1.1f);
                    const Vec2 after = worldPoint(window, wheel->position);
                    worldView.move({before.x - after.x, before.y - after.y});
                }
            }
        }
        const float frameTime = clock.restart().asSeconds();
        if (dragging && !paused) {
            if (Body* body = selectedBody(); body && body->type() == BodyType::Dynamic) {
                const Vec2 anchor = body->transform().pointToWorld(dragLocalAnchor);
                const Vec2 force = (dragTarget - anchor) * 100.f - body->velocity() * 18.f;
                body->applyForce(force, anchor);
            }
        }
        updateControlledInput();
        if (recentForceSeconds > 0.f) {
            recentForceSeconds = std::max(0.f, recentForceSeconds - frameTime);
            if (recentForceSeconds == 0.f) recentForceBody = kInvalidBodyId;
        }
        if (stepRequested) { world.stepFixed(); stepRequested = false; }
        else if (!paused) world.step(frameTime * simulationSpeed);

        window.clear(sf::Color(21, 24, 32));
        window.setView(worldView);
        sf::RectangleShape viewport({kViewWidth, 750.f}); viewport.setPosition({0.f, 0.f}); viewport.setFillColor(sf::Color(24, 29, 38)); window.draw(viewport);
        for (BodyId id : world.bodyIds()) if (const Body* body = world.body(id)) drawBody(window, *body);
        drawAabbs(window); drawDebugContacts(window); if (debugFlags.joints) drawJoints(window);
        if (dragging && !paused) if (Body* body = selectedBody()) drawLine(window, body->transform().pointToWorld(dragLocalAnchor), dragTarget, sf::Color(250, 216, 95), 2.f);
        window.setView(window.getDefaultView());
        controls.clear(); drawToolbar(window); drawPanel(window);
        drawRect(window, {0.f, kToolbarHeight, kViewWidth, 1.f}, sf::Color(81, 90, 105));
        drawText(window, "WASD control selected dynamic   Space jump   P pause   . step   Select click   Move drag   MMB pan   Wheel zoom", 12, 774, 10, sf::Color(159, 170, 186));
        window.display();
    }
    return 0;
}
