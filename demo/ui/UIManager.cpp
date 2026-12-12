#include "../application/DemoState.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace physics_demo {
using namespace physics2d;


Body* selectedBody() { return selected ? world.body(selected) : nullptr; }

const ColliderDef* selectedCollider(const Body* body) {
    return body && !body->colliders().empty() ? &body->colliders().front() : nullptr;
}

std::string bodyTypeName(BodyType type) {
    if (type == BodyType::Static) return "Static";
    if (type == BodyType::Kinematic) return "Kinematic";
    return "Dynamic";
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


void handleFieldCommit() {
    if (focusedField.empty()) return;
    applyNumericField(focusedField, fieldBuffer);
    focusedField.clear(); fieldBuffer.clear();
}

} // namespace physics_demo
