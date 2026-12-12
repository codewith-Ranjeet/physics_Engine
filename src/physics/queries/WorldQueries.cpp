#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>

namespace physics2d {
using namespace detail;
std::vector<BodyId> World::queryAABB(const AABB& q)const{std::vector<BodyId> out;for(const auto&bp:bodies_){const Body&b=*bp;if(!b.enabled())continue;bool hit=false;for(const auto&c:b.colliders_)if(c.enabled&&boundsOf(worldGeometry(b,c)).overlaps(q)){hit=true;break;}if(hit)out.push_back(b.id_);}return out;}
std::vector<BodyId> World::queryPoint(Vec2 point) const {
    if (!finite(point)) return {};
    return overlapCircle(point, 0.f);
}
std::vector<BodyId> World::overlapCircle(Vec2 center, float radius) const {
    if (!finite(center) || !std::isfinite(radius) || radius < 0) return {};
    const Geometry query = WCircle{center, radius};
    const AABB queryBounds = boundsOf(query);
    std::vector<BodyId> result;
    for (const auto& ptr : bodies_) {
        const Body& b = *ptr;
        if (!b.enabled()) continue;
        for (const ColliderDef& collider : b.colliders_) {
            if (!collider.enabled) continue;
            const Geometry geometry = worldGeometry(b, collider);
            if (!boundsOf(geometry).overlaps(queryBounds)) continue;
            Manifold manifold;
            if (collide(query, geometry, manifold)) {
                if (std::find(result.begin(), result.end(), b.id_) == result.end()) result.push_back(b.id_);
                break;
            }
        }
    }
    return result;
}
std::optional<RaycastHit> World::raycast(Vec2 o,Vec2 d,float maxf)const{std::optional<RaycastHit> result;float best=maxf;for(const auto&bp:bodies_){const Body&b=*bp;if(!b.enabled())continue;for(size_t i=0;i<b.colliders_.size();++i){const auto&c=b.colliders_[i];if(!c.enabled)continue;Geometry g=worldGeometry(b,c);float f;Vec2 n;bool hit=false;if(auto*x=std::get_if<WCircle>(&g))hit=rayCircle(o,d,*x,best,f,n);else if(auto*x=std::get_if<WPolygon>(&g))hit=rayPolygon(o,d,*x,best,f,n);else if(auto*x=std::get_if<WSegment>(&g))hit=raySegment(o,d,*x,best,f,n);if(hit){best=f;result=RaycastHit{b.id_,i,o+d*f,n,f};}}}return result;}

} // namespace physics2d
