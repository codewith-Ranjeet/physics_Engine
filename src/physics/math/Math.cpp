#include "physics2d/Physics.hpp"

#include <algorithm>
#include <cmath>

namespace physics2d {
float Vec2::length() const { return std::sqrt(lengthSquared()); }
Vec2 Vec2::normalized() const { const float n = length(); return n > kEpsilon ? *this / n : Vec2{}; }
float Vec2::angle() const { return std::atan2(y, x); }
float dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
float cross(Vec2 a, Vec2 b) { return a.x * b.y - a.y * b.x; }
Vec2 cross(float w, Vec2 r) { return {-w * r.y, w * r.x}; }
Vec2 rotate(Vec2 v, float a) { const float c = std::cos(a), s = std::sin(a); return {c * v.x - s * v.y, s * v.x + c * v.y}; }
float distance(Vec2 a, Vec2 b) { return (b - a).length(); }
float angleBetween(Vec2 a, Vec2 b) { return (a.lengthSquared() < kEpsilon || b.lengthSquared() < kEpsilon) ? 0.f : std::atan2(cross(a, b), dot(a, b)); }
Vec2 lerp(Vec2 a, Vec2 b, float t) { return a + (b - a) * t; }
float lerp(float a, float b, float t) { return a + (b - a) * t; }
Vec2 project(Vec2 v, Vec2 onto) { const float d = onto.lengthSquared(); return d > kEpsilon ? onto * (dot(v, onto) / d) : Vec2{}; }
Vec2 reflect(Vec2 v, Vec2 n) { n = n.normalized(); return v - n * (2.0f * dot(v, n)); }
float clamp(float v, float lo, float hi) { return std::max(lo, std::min(v, hi)); }
float min(float a, float b) { return std::min(a, b); }
float max(float a, float b) { return std::max(a, b); }
float sign(float v) { return (v > 0.f) - (v < 0.f); }
float radians(float d) { return d * (kPi / 180.0f); }
float degrees(float r) { return r * (180.0f / kPi); }
bool nearlyEqual(float a, float b, float t) { return std::abs(a - b) <= t; }

bool AABB::contains(Vec2 p) const { return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y; }
bool AABB::overlaps(const AABB& b) const { return min.x <= b.max.x && max.x >= b.min.x && min.y <= b.max.y && max.y >= b.min.y; }
AABB AABB::expanded(float n) const { return {{min.x - n, min.y - n}, {max.x + n, max.y + n}}; }
AABB AABB::translated(Vec2 d) const { return {min + d, max + d}; }
AABB AABB::united(const AABB& a, const AABB& b) { return {{std::min(a.min.x,b.min.x),std::min(a.min.y,b.min.y)},{std::max(a.max.x,b.max.x),std::max(a.max.y,b.max.y)}}; }

} // namespace physics2d
