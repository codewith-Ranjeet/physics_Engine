# Physics Engine

A compact C++17 2D rigid-body physics library with an optional SFML 3.1 demo. The simulation library has no SFML dependency; geometry, dynamics, collision detection, response, constraints, queries, and events use the engine's own types.

## Implemented

- `Vec2`, transforms, AABBs, tolerances, projection, reflection, and angle helpers.
- Static, dynamic, and kinematic bodies; forces, off-center forces, impulses, angular motion, damping, gravity scale, fixed rotation, custom mass, and sleeping.
- Compound circles, boxes, validated convex polygons, and line segments with per-collider material, filters, sensor, and enabled flags.
- Sweep-and-prune broad phase; circle, convex polygon, segment, and mixed narrow-phase contacts; up to two polygon contact points.
- Sequential normal and friction impulses, restitution, positional correction, sensor pairs, and begin/end contact events.
- Fixed-step accumulator, adaptive substeps for marked fast bodies, distance and spring joints, revolute anchor constraints, AABB candidates, exact point/circle overlap queries, raycasts, and begin/end contact events.
- A standalone SFML visualization with spawn, pause, reset, and outline controls.

The current solver is intentionally small and educational. Known limits are described below and in [the algorithm notes](docs/physics.md).

## Build (Windows / MinGW)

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

Run `build/bin/physics_demo.exe`. SFML runtime DLLs are copied beside the demo at build time.

To build the library and headless tests without SFML, add `-DPHYSICS2D_BUILD_DEMO=OFF`. To build only the library, also add `-DPHYSICS2D_BUILD_TESTS=OFF`. The core target is `physics2d::physics2d`, with public headers under `include/physics2d`.

## Demo controls

- **Space**: spawn a circle
- **P**: pause or resume
- **R**: reset the scene
- **F1**: toggle shape outlines
- **Escape**: quit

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
include/physics2d/Physics.hpp   Public engine API
src/Physics.cpp                 SFML-independent implementation
demo/main.cpp                   SFML demo and drawing adapter
tests/physics_tests.cpp         Headless regression tests
docs/                           Architecture, algorithms, and controls
```

## Known limitations

- Polygon contacts are clipped to at most two points and nearby points warm-start from the previous step. There are no stable contact feature IDs, so complex piles can still jitter when their manifolds change.
- Bullet bodies use capped adaptive substeps. This reduces tunneling for ordinary fast movers but is not a swept time-of-impact solver, and extremely fast objects can still pass through thin geometry.
- Sweep-and-prune is a simple single-axis broad phase. It has no dynamic tree or pair cache; its pair output is checked against brute force in tests.
- Segment contacts are two-sided. One-way platforms and chain/edge adjacency handling are not implemented.
- Distance and spring joints are available. Revolute joints keep their anchors together, but have no limits, motors, or angular damping model.
- Sleeping is per-body and does not build connected islands. Collision events are body-pair begin/end transitions without persistent contact IDs or per-contact callbacks.
- `queryAABB` is an AABB candidate query. `queryPoint` and `overlapCircle` perform narrow-phase shape checks.
- No constraint graph, CCD guarantee, serialization, renderer abstraction, or cross-platform packaging has been added.

## License

This project is an educational implementation. SFML is only used by the optional demo and remains distributed under its own license.
