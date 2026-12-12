#include "../application/DemoState.hpp"
#include "../application/Camera.hpp"

#include <algorithm>
#include <cmath>

namespace physics_demo {
using namespace physics2d;

bool inViewport(float x, float y) { return x >= 0 && x < kViewWidth && y >= kToolbarHeight && y < kWindowHeight; }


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

void handleEvent(sf::RenderWindow& window, const sf::Event& event, char& suppressTextCharacter) {
            if (event.is<sf::Event::Closed>()) window.close();
            if (!event.is<sf::Event::TextEntered>() && suppressTextCharacter) suppressTextCharacter = 0;
            if (const auto* released = event.getIf<sf::Event::KeyReleased>()) {
                if (released->code == sf::Keyboard::Key::Space) jumpKeyDown = false;
                else if (released->code == sf::Keyboard::Key::A) moveLeft = false;
                else if (released->code == sf::Keyboard::Key::D) moveRight = false;
                else if (released->code == sf::Keyboard::Key::W) moveUp = false;
                else if (released->code == sf::Keyboard::Key::S) moveDown = false;
            }
            if (const auto* text = event.getIf<sf::Event::TextEntered>()) {
                if (!focusedField.empty() && text->unicode < 128) {
                    const char ch = static_cast<char>(text->unicode);
                    if (ch == suppressTextCharacter) { suppressTextCharacter = 0; return; }
                    if ((ch >= '0' && ch <= '9') || ch == '-' || ch == '+' || ch == '.') fieldBuffer.push_back(ch);
                }
            }
            if (const auto* key = event.getIf<sf::Event::KeyPressed>()) {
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
                    return;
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
            if (const auto* pressed = event.getIf<sf::Event::MouseButtonPressed>()) {
                const float px = static_cast<float>(pressed->position.x), py = static_cast<float>(pressed->position.y);
                if (pressed->button == sf::Mouse::Button::Middle && inViewport(px, py)) { panning = true; lastPanPixel = {px, py}; return; }
                if (pressed->button != sf::Mouse::Button::Left) return;
                const bool onControl = std::any_of(controls.begin(), controls.end(), [&](const Control& c) { return c.bounds.contains(px, py); });
                if (onControl || px >= kPanelX || py < kToolbarHeight) { handleUiClick(px, py); return; }
                focusedField.clear();
                if (!inViewport(px, py)) return;
                const Vec2 point = cameraWorldPoint(window, pressed->position);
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
            if (const auto* released = event.getIf<sf::Event::MouseButtonReleased>()) {
                if (released->button == sf::Mouse::Button::Middle) panning = false;
                if (released->button == sf::Mouse::Button::Left) dragging = false;
            }
            if (const auto* moved = event.getIf<sf::Event::MouseMoved>()) {
                const float px = static_cast<float>(moved->position.x), py = static_cast<float>(moved->position.y);
                if (panning) {
                    const Vec2 delta{px - lastPanPixel.x, py - lastPanPixel.y};
                    panCamera(delta);
                    lastPanPixel = {px, py};
                } else if (dragging && inViewport(px, py)) {
                    dragTarget = cameraWorldPoint(window, moved->position);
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
            if (const auto* wheel = event.getIf<sf::Event::MouseWheelScrolled>()) {
                const float px = static_cast<float>(wheel->position.x), py = static_cast<float>(wheel->position.y);
                if (px >= kPanelX && page == Page::Objects) {
                    if (wheel->delta < 0) objectScroll = std::min(objectScroll + 1, world.bodyCount());
                    else if (objectScroll > 0) --objectScroll;
                } else if (inViewport(px, py)) {
                    zoomCameraAt(window, wheel->position, wheel->delta > 0 ? .9f : 1.1f);
                }
            }

}

} // namespace physics_demo
