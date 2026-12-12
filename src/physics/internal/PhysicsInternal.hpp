#pragma once

#include "physics2d/Physics.hpp"

#include <cstdint>
#include <optional>
#include <variant>

namespace physics2d::detail {

struct WCircle { Vec2 center; float radius; };
struct WPolygon { std::vector<Vec2> vertices; };
struct WSegment { Vec2 a, b; SegmentSidedness sidedness; };
using Geometry = std::variant<WCircle, WPolygon, WSegment>;
struct Manifold { Vec2 normal{}; float penetration = 0; std::vector<Vec2> points; };
struct Proxy { Body* body; std::size_t collider; Geometry geometry; AABB bounds; };
struct ToiHit { float fraction; Vec2 normal; };

Transform colliderTransform(const Body& body, const ColliderDef& collider);
Geometry worldGeometry(const Body& body, const ColliderDef& collider);
Vec2 centroid(const WPolygon& polygon);
AABB boundsOf(const Geometry& geometry);
Vec2 closestPoint(Vec2 point, Vec2 a, Vec2 b);
float areaOf(const Shape& shape);
float inertiaAtOrigin(const Shape& shape, float mass);
bool validPolygon(const std::vector<Vec2>& vertices);
bool finite(Vec2 value);
bool finite(const Transform& transform);
std::optional<ColliderDef> validatedCollider(const ColliderDef& definition);
bool canCollide(const ColliderDef& a, const ColliderDef& b);
std::uint64_t pairKey(BodyId a, BodyId b);
bool collide(const Geometry& a, const Geometry& b, Manifold& manifold);
bool rayCircle(Vec2 origin, Vec2 translation, const WCircle& circle, float maxFraction, float& fraction, Vec2& normal);
bool rayPolygon(Vec2 origin, Vec2 translation, const WPolygon& polygon, float maxFraction, float& fraction, Vec2& normal);
bool raySegment(Vec2 origin, Vec2 translation, const WSegment& segment, float maxFraction, float& fraction, Vec2& normal);
std::optional<ToiHit> sweepCircleSegment(Vec2 start, Vec2 translation, float radius, const WSegment& edge);
std::optional<ToiHit> sweepCircleGeometry(Vec2 start, Vec2 translation, float radius, const Geometry& obstacle);

} // namespace physics2d::detail

namespace physics2d {

struct World::Joint { JointId id; bool revolute; DistanceJointDef distance; RevoluteJointDef pivot; };
struct World::Contact {
    Body* a;
    Body* b;
    std::size_t colliderA, colliderB;
    detail::Manifold m;
    float restitution, friction, staticFriction;
    bool sensor;
    std::vector<float> normalImpulses;
    std::vector<float> tangentImpulses;
    std::vector<float> restitutionBiases;
};

} // namespace physics2d
