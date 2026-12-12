#include "DemoState.hpp"

#include <algorithm>
#include <filesystem>
#include <iostream>
#include <system_error>
#include <vector>

namespace physics_demo {
using namespace physics2d;


bool loadUiFont(const char* executablePath) {
    std::vector<std::filesystem::path> candidates;
    if (executablePath && *executablePath) {
        std::error_code error;
        const auto absoluteExecutable = std::filesystem::absolute(executablePath, error);
        if (!error) candidates.push_back(absoluteExecutable.parent_path() / "assets" / "fonts" / "Roboto.ttf");
    }
    candidates.emplace_back("assets/fonts/Roboto.ttf");
#ifdef _WIN32
    candidates.emplace_back("C:/Windows/Fonts/segoeui.ttf");
    candidates.emplace_back("C:/Windows/Fonts/arial.ttf");
#else
    candidates.emplace_back("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf");
    candidates.emplace_back("/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf");
#endif
    for (const auto& candidate : candidates)
        if (font.openFromFile(candidate.string())) return true;
    return false;
}


int runApplication(int argc, char** argv) {
    if (!loadUiFont(argc > 0 ? argv[0] : nullptr)) {
        std::cerr << "Could not load the bundled Roboto font or a system fallback.\n"; return 1;
    }
    worldView.setSize({kViewWidth, 750.f});
    worldView.setCenter({460.f, 375.f});
    worldView.setViewport(sf::FloatRect({0.f, kToolbarHeight / static_cast<float>(kWindowHeight)},
                                        {kViewWidth / static_cast<float>(kWindowWidth), (kWindowHeight - kToolbarHeight) / static_cast<float>(kWindowHeight)}));
    createScene(Scene::Basic);
    sf::RenderWindow window(sf::VideoMode({kWindowWidth, kWindowHeight}), "Physics Engine | Interactive Playground");
    window.setFramerateLimit(60);
    sf::Clock clock;
    char suppressTextCharacter = 0;
    while (window.isOpen()) {
        while (const auto event = window.pollEvent()) handleEvent(window, *event, suppressTextCharacter);
        const float frameTime = clock.restart().asSeconds();
        if (dragging && !paused) {
            if (Body* body = selectedBody(); body && body->type() == BodyType::Dynamic) {
                const Vec2 anchor = body->transform().pointToWorld(dragLocalAnchor);
                const Vec2 force = (dragTarget - anchor) * 100.f - body->velocity() * 18.f;
                body->applyForce(force, anchor);
            }
        }
        updateControlledInput();
        if (recentForceSeconds > 0.f) {
            recentForceSeconds = std::max(0.f, recentForceSeconds - frameTime);
            if (recentForceSeconds == 0.f) recentForceBody = kInvalidBodyId;
        }
        if (stepRequested) { world.stepFixed(); stepRequested = false; }
        else if (!paused) world.step(frameTime * simulationSpeed);

        window.clear(sf::Color(21, 24, 32));
        window.setView(worldView);
        sf::RectangleShape viewport({kViewWidth, 750.f}); viewport.setPosition({0.f, 0.f}); viewport.setFillColor(sf::Color(24, 29, 38)); window.draw(viewport);
        for (BodyId id : world.bodyIds()) if (const Body* body = world.body(id)) drawBody(window, *body);
        drawAabbs(window); drawDebugContacts(window); if (debugFlags.joints) drawJoints(window);
        if (dragging && !paused) if (Body* body = selectedBody()) drawLine(window, body->transform().pointToWorld(dragLocalAnchor), dragTarget, sf::Color(250, 216, 95), 2.f);
        window.setView(window.getDefaultView());
        controls.clear(); drawToolbar(window); drawPanel(window);
        drawRect(window, {0.f, kToolbarHeight, kViewWidth, 1.f}, sf::Color(81, 90, 105));
        drawText(window, "WASD control selected dynamic   Space jump   P pause   . step   Select click   Move drag   MMB pan   Wheel zoom", 12, 774, 10, sf::Color(159, 170, 186));
        window.display();
    }
    return 0;
}

} // namespace physics_demo
