#include "DemoState.hpp"

namespace physics_demo {
physics2d::World world;
sf::Font font;
sf::View worldView;
std::vector<Control> controls;
physics2d::BodyId selected = physics2d::kInvalidBodyId;
physics2d::BodyId playerBody = physics2d::kInvalidBodyId;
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
physics2d::Vec2 lastPanPixel{};
physics2d::Vec2 dragOffset{};
physics2d::Vec2 dragTarget{};
physics2d::Vec2 dragLocalAnchor{};
std::size_t objectScroll = 0;
physics2d::BodyId recentForceBody = physics2d::kInvalidBodyId;
physics2d::Vec2 recentForce{};
float recentForceSeconds = 0.f;
} // namespace physics_demo
