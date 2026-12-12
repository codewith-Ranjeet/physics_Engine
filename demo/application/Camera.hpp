#pragma once
#include "DemoState.hpp"

namespace physics_demo {
physics2d::Vec2 cameraWorldPoint(sf::RenderWindow& window, sf::Vector2i pixel);
void panCamera(physics2d::Vec2 pixelDelta);
void zoomCameraAt(sf::RenderWindow& window, sf::Vector2i pixel, float factor);
}
