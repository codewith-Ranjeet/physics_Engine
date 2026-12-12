# Physics Engine

A compact C++17 2D rigid-body physics library with an optional SFML 3.1 demo. The simulation library has no SFML dependency; geometry, dynamics, collision detection, response, constraints, queries, and events use the engine's own types.

## Implemented

- `Vec2`, transforms, AABBs, tolerances, projection, reflection, and angle helpers.
- Static, dynamic, and kinematic bodies; forces, off-center forces, impulses, angular motion, damping, gravity scale, fixed rotation, custom mass, and sleeping.
- Compound circles, boxes, validated convex polygons, and line segments with per-collider material, filters, sensor, and enabled flags.
- Sweep-and-prune broad phase; circle, convex polygon, segment, and mixed narrow-phase contacts; up to two polygon contact points.
- Sequential normal and friction impulses, restitution, positional correction, sensor pairs, and begin/end contact events.
- Fixed-step accumulator, adaptive substeps, swept time-of-impact handling for marked bullet circles, distance and spring joints, revolute anchor constraints, AABB candidates, exact point/circle overlap queries, raycasts, and begin/end contact events.
- Two-sided and front-face-only segment collision behavior.
- An SFML playground with an explicit Spawn Menu and Debug Menu, editable body inspector, direct shape/platform creation, scene controls, and keyboard control for the selected dynamic body.

The current solver is intentionally small and educational. Known limits are described below and in [the algorithm notes](docs/physics.md).

## Build (Windows / MinGW)

For a one-step Windows build, double-click `build.bat` from File Explorer or run it from PowerShell. It configures CMake, compiles the demo, and copies `demo.exe` plus its SFML runtime DLLs into `bin/`. After a successful build, run `bin/demo.exe`. Python, CMake, MinGW, and SFML must be installed as described below.

The tested setup is MinGW-w64 GCC 14.2.0 at `C:/toolchains/mingw64/bin`, CMake 3.31.5, and SFML 3.1.0 at `C:/SFML`. A fresh Windows configure prefers that GCC automatically. These explicit settings also keep the build reproducible:

```powershell
cmake -S . -B build -G "MinGW Makefiles" `
  -DCMAKE_CXX_COMPILER="C:/toolchains/mingw64/bin/g++.exe" `
  -DCMAKE_MAKE_PROGRAM="C:/toolchains/mingw64/bin/mingw32-make.exe" `
  -DSFML_DIR="C:/SFML/lib/cmake/SFML" `
  -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --output-on-failure
```

Run `bin/demo.exe` from the repository, or run `build/bin/demo.exe` after building. SFML runtime DLLs are copied beside the build output.

To build the library and headless tests without SFML, add `-DPHYSICS2D_BUILD_DEMO=OFF`. To build only the library, also add `-DPHYSICS2D_BUILD_TESTS=OFF`. The core target is `physics2d::physics2d`, with public headers under `include/physics2d`.

## Native Linux build

On Linux, run `bash tools/build_linux.sh`. It uses Ninja when installed (otherwise CMake's default generator), configures a separate `build-linux` Release build, builds the demo and tests, runs CTest, and separately builds the SFML-free core in `build-linux-core`. On success it stages the native executable, bundled font, font license, and launch guide in `dist/linux/`. The script must run on Linux; it does not use Wine or a cross-compiler.

Install a native C++17 compiler, CMake 3.22 or newer, and SFML **3.1** development libraries for Graphics, Window, and System. SFML 2.x is not compatible with this demo. Ninja is optional. At runtime, the Linux system must provide SFML 3.1 and its graphics/window-system dependencies (including FreeType and the active X11 or Wayland stack). The Roboto UI font is bundled under the SIL Open Font License 1.1.

## Playground controls

- **W / A / S / D**: control the selected dynamic body (W/S apply vertical thrust; A/D move horizontally). If nothing is selected, the default player is controlled.
- **Space**: jump the selected dynamic body when it touches a non-sensor surface
- **P** or the toolbar button: pause or resume
- **Period** or the toolbar button: advance one fixed physics step
- **R**: reset the current scene
- **F1** or **Debug Menu**: show or configure debug overlays
- **Select tool + left click**: select a body and open its Inspector. **Move tool + drag**: move static/kinematic bodies directly or pull dynamic bodies with a spring force. Middle-drag pans; mouse wheel zooms.
- **Delete**: delete the selected body; **Escape** clears selection

Open **Spawn Menu** in the top bar to enter spawn position, size, angle, velocity, and material values, then choose **Create Circle**, **Create Box**, or **Create Platform**. A platform is static. Its X/Y position and angle are set in that menu; select an existing platform and edit Position X/Y in the Inspector to move it through the controls. The Circle, Box, and Platform toolbar tools also place a shape at a viewport click.

The default scene contains one controllable player and a floor. A dynamic body created from the Spawn Menu is selected automatically and can be controlled immediately. Select any other dynamic body to control it; selecting a static or kinematic body pauses keyboard control until a dynamic body is selected again.

## Example

```cpp
#include <physics2d/Physics.hpp>

physics2d::World world;
physics2d::BodyDef bodyDef;
bodyDef.position = {0.0f, -4.0f};
const auto ball = world.createBody(bodyDef);
world.addCircle(ball, 0.5f);

physics2d::BodyDef floorDef;
floorDef.type = physics2d::BodyType::Static;
const auto floor = world.createBody(floorDef);
world.addSegment(floor, {-10.0f, 0.0f}, {10.0f, 0.0f});

world.step(1.0f / 60.0f); // accumulator advances at a fixed simulation step
```

## Layout

```text
assets/fonts/                   Bundled Roboto font and OFL license
include/physics2d/Physics.hpp   Stable public engine API
src/physics/math/                Vector and AABB implementations
src/physics/body/                Body operations and mass properties
src/physics/collision/            Shape geometry, broad phase, narrow phase
src/physics/dynamics/             Integration, CCD movement, and solver
src/physics/constraints/          Distance, spring, and revolute joint behavior
src/physics/queries/              Raycast and overlap/query implementations
src/physics/world/                 World orchestration, contacts, and sleeping
src/physics/internal/              Private implementation-only shared types
demo/main.cpp                     Small application entry point
demo/application/                 Frame loop, shared state, and camera
demo/input/                       Keyboard, mouse, and world interaction
demo/rendering/                   Physics body and drawing primitives
demo/debug/                       Physics debug overlays
demo/ui/                          Widgets, toolbar, inspector, and actions
demo/scenes/                      Scene presets and spawn behavior
tests/physics_tests.cpp         Headless regression tests
docs/                           Architecture, algorithms, and controls
tools/                          Windows/Python and native Linux build helpers
packaging/linux/                 Linux distribution launch guide template
```

The physics implementation and interactive playground are split into real subsystem source files. The public `physics2d/Physics.hpp` umbrella remains the stable include point. The module ownership and step ordering are described in [the architecture guide](docs/architecture.md).

## Known limitations

- Polygon contacts are clipped to at most two points. Warm-starting still matches nearby points rather than stable feature IDs, so complex piles may jitter when their manifolds change.
- CCD is for marked dynamic bodies with circle fixtures against circles, segments, and convex polygon obstacles. It accounts for targets' translational motion, ignores target rotation during the sweep, and caps impacts per internal step; it is not universal shape casting.
- Sweep-and-prune is a simple single-axis broad phase. It has no dynamic tree or pair cache; its pair output is checked against brute force in tests.
- Segment contacts can be two-sided or front-face-only. Chain/edge adjacency handling is not implemented.
- Distance and spring joints are available. Revolute joints constrain their anchors but have no angular limits or motor yet.
- Sleeping is per-body rather than per connected collision island. Collision events are body-pair begin/end transitions without per-contact callbacks.
- `queryAABB` is an AABB candidate query. `queryPoint` and `overlapCircle` perform narrow-phase shape checks.
- No constraint graph, CCD guarantee, serialization, renderer abstraction, or cross-platform packaging has been added.

## License

This project is an educational implementation. SFML is only used by the optional demo and remains distributed under its own license.
