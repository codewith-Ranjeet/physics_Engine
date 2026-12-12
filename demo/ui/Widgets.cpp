#include "../application/DemoState.hpp"

#include <string>

namespace physics_demo {
using namespace physics2d;

void addButton(sf::RenderWindow& window, const std::string& id, const std::string& label,
               float x, float y, float w, float h, bool active) {
    const Rect bounds{x, y, w, h};
    controls.push_back({bounds, id, false});
    drawRect(window, bounds, active ? sf::Color(58, 111, 158) : sf::Color(47, 54, 66),
             active ? sf::Color(101, 172, 220) : sf::Color(68, 77, 92), 1.f);
    drawText(window, label, x + 7.f, y + 5.f, 13, sf::Color(231, 235, 241));
}

void addField(sf::RenderWindow& window, const std::string& id, const std::string& label,
              const std::string& value, float x, float y, float w) {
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

} // namespace physics_demo
