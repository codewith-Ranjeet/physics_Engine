#pragma once

#include "physics2d/Physics.hpp"
#include <SFML/Graphics.hpp>
#include <cstddef>
#include <string>
#include <vector>

namespace physics_demo {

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
    bool contains(float px, float py) const { return px >= x && px <= x + width && py >= y && py <= y + height; }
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

extern physics2d::World world;
extern sf::Font font;
extern sf::View worldView;
extern std::vector<Control> controls;
extern physics2d::BodyId selected, playerBody;
extern Scene scene;
extern Page page;
extern CreateOptions creation;
extern DebugFlags debugFlags;
extern bool paused, stepRequested, dragging, panning, debugMaster;
extern bool moveLeft, moveRight, moveUp, moveDown, jumpKeyDown;
extern std::string spawnMode, focusedField, fieldBuffer, statusMessage;
extern float simulationSpeed, forceX, forceY, impulseX, impulseY;
extern physics2d::Vec2 lastPanPixel, dragOffset, dragTarget, dragLocalAnchor;
extern std::size_t objectScroll;
extern physics2d::BodyId recentForceBody;
extern physics2d::Vec2 recentForce;
extern float recentForceSeconds;

std::string number(float value, int precision = 2);
sf::Color bodyColor(const physics2d::Body& body);
void drawText(sf::RenderWindow&, const std::string&, float, float, unsigned = 14, sf::Color = sf::Color(222, 226, 234));
void drawRect(sf::RenderWindow&, Rect, sf::Color, sf::Color = sf::Color::Transparent, float = 0.f);
void drawLine(sf::RenderWindow&, physics2d::Vec2, physics2d::Vec2, sf::Color, float = 1.5f);
void drawArrow(sf::RenderWindow&, physics2d::Vec2, physics2d::Vec2, sf::Color, float);
void addButton(sf::RenderWindow&, const std::string&, const std::string&, float, float, float, float = 28.f, bool = false);
void addField(sf::RenderWindow&, const std::string&, const std::string&, const std::string&, float, float, float = 157.f);
void fieldRow(sf::RenderWindow&, float, const std::string&, const std::string&, const std::string&, const std::string&, const std::string&, const std::string&);
void addGround(physics2d::World&, float = 650.f);
void createScene(Scene);
void spawnAt(physics2d::Vec2, const std::string&, bool = false);
physics2d::Body* selectedBody();
const physics2d::ColliderDef* selectedCollider(const physics2d::Body*);
std::string bodyTypeName(physics2d::BodyType);
bool applyNumericField(const std::string&, const std::string&);
void duplicateSelected();
void deleteSelected();
void applyForceOrImpulse(bool);
void handleButton(const std::string&);
void handleUiClick(float, float);
void handleFieldCommit();
bool inViewport(float, float);
void selectAt(physics2d::Vec2);
physics2d::BodyId controlledBodyId();
bool bodyGrounded(physics2d::BodyId);
void jumpControlledBody();
void updateControlledInput();
void handleEvent(sf::RenderWindow&, const sf::Event&, char&);
void drawBody(sf::RenderWindow&, const physics2d::Body&);
void drawDebugContacts(sf::RenderWindow&);
void drawAabbs(sf::RenderWindow&);
void drawJoints(sf::RenderWindow&);
void drawToolbar(sf::RenderWindow&);
void drawPanel(sf::RenderWindow&);
bool loadUiFont(const char*);
int runApplication(int, char**);

} // namespace physics_demo
