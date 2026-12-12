#include "../application/DemoState.hpp"

#include <algorithm>

namespace physics_demo {
using namespace physics2d;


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

} // namespace physics_demo
