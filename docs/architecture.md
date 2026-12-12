# Architecture

## Responsibility map

The public compatibility entry point remains `include/physics2d/Physics.hpp`. Its types and signatures are unchanged. The implementation is split by responsibility:

| Responsibility | Implementation |
|---|---|
| Vector operations and AABBs | `src/physics/math/Math.cpp` |
| Body operations, body/collider ownership, mass and inertia | `src/physics/body/Body.cpp`, `src/physics/body/MassProperties.cpp` |
| Shape transforms, bounds, validation, filters, and broad phase | `src/physics/collision/Geometry.cpp`, `Shape.cpp`, `BroadPhase.cpp` |
| Circle, polygon, and segment manifolds | `src/physics/collision/NarrowPhase.cpp` |
| Force and velocity integration, continuous movement, contact impulses | `src/physics/dynamics/Integrator.cpp`, `ContinuousWorld.cpp`, `Solver.cpp` |
| Circle time-of-impact sweep helpers used by dynamics | `src/physics/dynamics/ContinuousCollision.cpp` |
| Distance, spring, and revolute joint operations and positional correction | `src/physics/constraints/Constraints.cpp` |
| Ray intersections and public world query methods | `src/physics/queries/Raycast.cpp`, `WorldQueries.cpp` |
| World lifetime/settings, step coordination, contacts/events, and sleeping | `src/physics/world/PhysicsWorld.cpp`, `WorldStep.cpp`, `ContactManager.cpp`, `Sleeping.cpp` |
| Shared private geometry and cached-contact records | `src/physics/internal/PhysicsInternal.hpp` |

The private internal header is not part of the installed/public include interface. Collision and math source files do not include SFML. The core CMake target compiles without the demo dependency.

The playground uses a small `DemoState` application context to preserve its existing interaction state while separating implementation ownership:

| Responsibility | Implementation |
|---|---|
| Process entry point and frame loop | `demo/main.cpp`, `demo/application/Application.cpp` |
| Shared application state | `demo/application/DemoState.hpp`, `DemoState.cpp` |
| View transforms, pixel/world mapping, pan and zoom | `demo/application/Camera.hpp`, `Camera.cpp` |
| Keyboard and mouse event dispatch, selection and control | `demo/input/InputHandler.cpp` |
| Scene presets and object creation | `demo/scenes/SceneManager.cpp` |
| Physics body and drawing primitives | `demo/rendering/Renderer.cpp` |
| Contact, AABB, and joint overlays | `demo/debug/DebugRenderer.cpp` |
| UI state actions and field commits | `demo/ui/UIManager.cpp` |
| Buttons and fields, toolbar, and inspector panel | `demo/ui/Widgets.cpp`, `Toolbar.cpp`, `Inspector.cpp` |

Application code coordinates input, UI, scenes, the physics world, and drawing. The physics library does not depend on any demo module. The renderer reads engine state through the public API; UI actions call public world/body operations.

## Ownership and handles

`World` owns bodies through `unique_ptr`, keeping a body's address stable while other bodies are added. Public `BodyId` values are monotonically assigned handles; callers should resolve them with `World::body` and treat a missing pointer as a destroyed body. Each body owns its collider definitions. A collider has a local transform and one shape value (`Circle`, `Box`, `Polygon`, or `Segment`). Boxes become four local vertices during geometry processing; their dimensions remain authoritative in the box definition.

Joints refer to body IDs, not owning pointers. Removing a body removes its joints and cached contacts. Contact solver records reference the stable body objects only while those objects belong to the world.

## Step pipeline

The refactor keeps the original simulation order and calculations:

1. `World::step(frameTime)` clamps frame time and accumulates it.
2. For each fixed tick, marked bullet bodies request a bounded number of substeps based on speed and the smallest supported feature.
3. Spring forces are added; dynamic bodies integrate gravity, forces, torque, and damping. Kinematic bodies integrate their commanded velocity. Static bodies do not move.
4. The continuous movement pass resolves the earliest supported bullet-circle time of impact and advances any remaining time.
5. Enabled collider geometry is transformed into world space and bounds are calculated.
6. Sweep-and-prune visits overlapping AABBs, then filters same-body, static-static, and excluded collider pairs. Narrow phase creates contact normals, penetration, and one or two points.
7. Nearby contact points reuse accumulated normal and tangent impulses for warm starting. Sequential impulses update linear and angular velocity; each position iteration applies contact correction followed by joint anchor correction.
8. Contact pair transitions are compared with the previous tick. Forces are cleared, then eligible quiet dynamic bodies accumulate sleep time.

The conventional world axes are X right and Y down in the demo; positive angles rotate clockwise visually because screen Y points down. The library itself applies standard right-handed 2D vector equations. Angles and angular velocity use radians and radians per second.

## Build targets

- `physics2d::physics2d`: reusable core, no SFML link dependency.
- `physics_demo`: SFML 3 playground, optional with `PHYSICS2D_BUILD_DEMO`.
- `physics_tests`: headless regression executable, optional with `PHYSICS2D_BUILD_TESTS`.
