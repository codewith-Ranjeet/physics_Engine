#include "../application/DemoState.hpp"

namespace physics_demo {
using namespace physics2d;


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

} // namespace physics_demo
