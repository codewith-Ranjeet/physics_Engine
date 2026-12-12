# Physics and collision notes

## Units and integration

The engine is unit-agnostic: users choose a consistent length, mass, and time scale. The demo uses pixels and a gravity magnitude of 950 pixels/second squared. `WorldSettings::fixedTimeStep` defaults to 1/60 second. `World::step` uses an accumulator and caps long frame input; `stepFixed` advances exactly one fixed tick.

Dynamic velocity advances from gravity scaled by `gravityScale` and accumulated force divided by mass. Angular acceleration uses torque divided by inertia. Position and rotation then advance from linear and angular velocity. Linear and angular damping use the stable factor `1 / (1 + damping * dt)`. Static bodies have zero inverse mass and inertia. Kinematic bodies move by assigned velocities and do not receive force or collision impulses.

Circle mass and inertia, box mass and inertia, and convex polygon area/inertia are derived from shape area and density. Collider offsets contribute the parallel-axis term. A positive `BodyDef::mass` overrides the total mass while scaling the derived inertia. Segment fixtures have no mass.

## Collision convention and manifolds

Every manifold normal points from collider A toward collider B. Relative contact velocity is B minus A. A closing contact therefore has a negative normal velocity; the solver applies equal and opposite impulses. Contact points are world-space. Circle pairs and circle/edge pairs have one point. Polygon pairs keep up to two overlapping vertices or edge intersections, with a support midpoint fallback.

Circle-circle uses center distance. Circle-polygon uses polygon edge axes plus the axis from the circle to its nearest polygon vertex. Polygon-polygon uses the Separating Axis Theorem on edge normals. Segment-circle uses a closest point on the segment; segment-polygon tests the segment line and projected span. Shape-level AABBs are only broad-phase filters.

Sweep-and-prune sorts proxies by their minimum X bounds, scans until the next minimum exceeds the current maximum, then applies Y overlap and filters. This is simple and suitable for small worlds; large scenes with many overlapping X ranges can degrade toward quadratic work.

## Response and materials

The iterative impulse solver includes each contact point's angular lever arm. Restitution combines as the larger body value; values below 1 m/s of closing speed are treated as inelastic to reduce resting bounce. Dynamic and static friction combine using the geometric mean. Friction impulses are limited by the normal impulse and the selected Coulomb coefficient. A small slop and capped correction reduce visible jitter.

Sensors report contact transitions and do not receive solver response. Filters use category and mask bit intersection. Matching nonzero group indices override masks: positive groups always collide, negative groups never collide.

Distance joints correct anchor separation. With positive stiffness they act as damped linear springs. Revolute joints correct anchor positions but currently do not constrain relative rotation. The solver has no warm-start impulses, joint limits, or motors.

## Fast bodies and queries

Bodies marked `bullet` request extra fixed substeps so their estimated displacement is limited relative to their smallest circle or box feature. The count is capped by `maxSubSteps`; this is a practical discrete approximation rather than a continuous time-of-impact method.

`queryAABB` returns bodies with at least one fixture bound overlapping the query. `queryPoint` and `overlapCircle` apply the narrow phase to their query shapes. `raycast(origin, translation, maxFraction)` casts a finite displacement through circles, convex polygons, and segments and returns the closest hit. The returned fraction multiplies `translation`.

## Stability limits

Nearby contact points reuse accumulated impulses for warm starting, but the cache matches world-space positions rather than stable feature IDs. Sleep decisions are independent per body. Very large mass ratios, thin edges, deep overlap, large frame stalls, and dense changing stacks may require lower time steps, more iterations, reasonable scales, or future improvements such as island sleeping, feature-based contact IDs, and swept CCD.
