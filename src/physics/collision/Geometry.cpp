#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>

namespace physics2d::detail {
Transform colliderTransform(const Body& b, const ColliderDef& c) {
    return {b.transform().pointToWorld(c.localTransform.position), b.rotation() + c.localTransform.rotation};
}
std::vector<Vec2> localVertices(const Shape& s) {
    if (const auto* b = std::get_if<Box>(&s)) {
        const float x = b->width * .5f, y = b->height * .5f;
        return {{-x,-y},{x,-y},{x,y},{-x,y}};
    }
    if (const auto* p = std::get_if<Polygon>(&s)) return p->vertices;
    return {};
}
Geometry worldGeometry(const Body& b, const ColliderDef& c) {
    const Transform t = colliderTransform(b, c);
    if (const auto* circle = std::get_if<Circle>(&c.shape)) return WCircle{t.position, std::max(0.0f, circle->radius)};
    if (const auto* edge = std::get_if<Segment>(&c.shape)) return WSegment{t.pointToWorld(edge->a), t.pointToWorld(edge->b), edge->sidedness};
    WPolygon poly;
    for (Vec2 v : localVertices(c.shape)) poly.vertices.push_back(t.pointToWorld(v));
    return poly;
}
Vec2 centroid(const WPolygon& p) { Vec2 c{}; for (Vec2 v : p.vertices) c += v; return p.vertices.empty() ? c : c / static_cast<float>(p.vertices.size()); }
AABB boundsOf(const Geometry& g) {
    if (const auto* c = std::get_if<WCircle>(&g)) return {{c->center.x-c->radius,c->center.y-c->radius},{c->center.x+c->radius,c->center.y+c->radius}};
    if (const auto* e = std::get_if<WSegment>(&g)) return {{std::min(e->a.x,e->b.x)-.002f,std::min(e->a.y,e->b.y)-.002f},{std::max(e->a.x,e->b.x)+.002f,std::max(e->a.y,e->b.y)+.002f}};
    const auto& v = std::get<WPolygon>(g).vertices;
    if (v.empty()) return {};
    AABB a{v.front(),v.front()}; for (Vec2 p : v) { a.min.x=std::min(a.min.x,p.x); a.min.y=std::min(a.min.y,p.y); a.max.x=std::max(a.max.x,p.x); a.max.y=std::max(a.max.y,p.y); } return a;
}

} // namespace physics2d::detail
