# Architecture

## Modules

`physics2d` is a C++17 library built from `src/physics/Physics.cpp` and the public header `include/physics2d/Physics.hpp`. It contains all math, ownership, shape data, integration, collision detection, solving, constraints, and query APIs. It does not include SFML headers. The implementation remains one translation unit; the directory names clarify its role without introducing artificial internal modules.

`physics_demo` is an optional client whose entry point and UI implementation live together in `demo/application/main.cpp`. It creates a world and scene, advances the accumulator, reads body/collider state, and draws it with SFML. It does not participate in collision detection or response. `physics_tests` links only the core library and can be built with the demo disabled.

## Ownership and handles

`World` owns bodies through `unique_ptr`, keeping a body's address stable while other bodies are added. Public `BodyId` values are monotonically assigned handles; callers should resolve them with `World::body` and treat a missing pointer as a destroyed body. Each body owns its collider definitions. A collider has a local transform and one shape value (`Circle`, `Box`, `Polygon`, or `Segment`). Boxes become four local vertices during geometry processing; their dimensions remain authoritative in the box definition.

Joints refer to body IDs, not owning pointers. Removing a body removes its joints and cached contacts. Contact solver records reference the stable body objects only while those objects belong to the world.

## Step pipeline

1. `World::step(frameTime)` clamps frame time and accumulates it.
2. For each fixed tick, marked bullet bodies request a bounded number of substeps based on speed and the smallest supported feature.
3. Spring forces are added; dynamic bodies integrate gravity, forces, torque, and damping. Kinematic bodies integrate their commanded velocity. Static bodies do not move.
4. Enabled collider geometry is transformed into world space and bounds are calculated.
5. Proxies are sorted by minimum X. Sweep-and-prune visits overlapping intervals and rejects non-overlapping AABBs, same-body pairs, static-static pairs, and filtered pairs. The public AABB-pair helpers expose both sweep-and-prune and brute-force implementations; the regression suite compares their results on a deterministic randomized set.
6. Narrow phase creates contact normals, penetration, and one or two points.
7. Nearby contact points reuse accumulated normal and tangent impulses for warm starting. Sequential impulses update linear and angular velocity; positional correction and joint anchor corrections follow.
8. Contact pair transitions are compared with the previous tick. Forces are cleared, then eligible quiet dynamic bodies accumulate sleep time.

The conventional world axes are X right and Y down in the demo; positive angles rotate clockwise visually because screen Y points down. The library itself applies standard right-handed 2D vector equations. Angles and angular velocity use radians and radians per second.

## Build targets

- `physics2d::physics2d`: reusable core, no SFML link dependency.
- `physics_demo`: SFML 3 visualization, optional with `PHYSICS2D_BUILD_DEMO`.
- `physics_tests`: headless regression executable, optional with `PHYSICS2D_BUILD_TESTS`.
