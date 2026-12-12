#include "Camera.hpp"

namespace physics_demo {

physics2d::Vec2 cameraWorldPoint(sf::RenderWindow& window, sf::Vector2i pixel) {
    const sf::Vector2f point = window.mapPixelToCoords(pixel, worldView);
    return {point.x, point.y};
}

void panCamera(physics2d::Vec2 pixelDelta) {
    const sf::Vector2f size = worldView.getSize();
    worldView.move({-pixelDelta.x * size.x / kViewWidth,
                    -pixelDelta.y * size.y / (kWindowHeight - kToolbarHeight)});
}

void zoomCameraAt(sf::RenderWindow& window, sf::Vector2i pixel, float factor) {
    const physics2d::Vec2 before = cameraWorldPoint(window, pixel);
    worldView.zoom(factor);
    const physics2d::Vec2 after = cameraWorldPoint(window, pixel);
    worldView.move({before.x - after.x, before.y - after.y});
}

} // namespace physics_demo
