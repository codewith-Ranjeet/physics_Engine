#include "../application/DemoState.hpp"

#include <algorithm>
#include <cmath>

namespace physics_demo {
using namespace physics2d;


void addGround(World& target, float y) {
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

void spawnAt(Vec2 at, const std::string& kind, bool keepSpawnMenu) {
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

} // namespace physics_demo
