#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace physics2d::detail {
bool validPolygon(const std::vector<Vec2>& v){if(v.size()<3)return false;float sign=0,area=0;for(size_t i=0;i<v.size();++i){Vec2 a=v[i],b=v[(i+1)%v.size()],c=v[(i+2)%v.size()];if((b-a).lengthSquared()<kEpsilon)return false;float cr=cross(b-a,c-b);if(std::abs(cr)>kEpsilon){if(sign==0)sign=cr;else if(sign*cr<0)return false;}area+=cross(a,b);}return std::abs(area)>kEpsilon&&sign!=0;}
bool finite(Vec2 v){return std::isfinite(v.x)&&std::isfinite(v.y);}
bool finite(const Transform& t){return finite(t.position)&&std::isfinite(t.rotation);}
std::optional<ColliderDef> validatedCollider(const ColliderDef& definition) {
    if (!finite(definition.localTransform) || !std::isfinite(definition.material.density)
        || !std::isfinite(definition.material.restitution) || !std::isfinite(definition.material.friction)
        || !std::isfinite(definition.material.staticFriction)) return std::nullopt;
    if (const auto* polygon = std::get_if<Polygon>(&definition.shape)) {
        if (!validPolygon(polygon->vertices)
            || !std::all_of(polygon->vertices.begin(), polygon->vertices.end(), [](Vec2 v) { return finite(v); })) return std::nullopt;
    }
    if (const auto* circle = std::get_if<Circle>(&definition.shape))
        if (!(circle->radius > 0) || !std::isfinite(circle->radius)) return std::nullopt;
    if (const auto* box = std::get_if<Box>(&definition.shape))
        if (!(box->width > 0) || !(box->height > 0) || !std::isfinite(box->width) || !std::isfinite(box->height)) return std::nullopt;
    if (const auto* segment = std::get_if<Segment>(&definition.shape))
        if (!finite(segment->a) || !finite(segment->b) || (segment->a-segment->b).lengthSquared()<kEpsilon) return std::nullopt;
    ColliderDef result = definition;
    result.material.density = std::max(0.f, result.material.density);
    result.material.restitution = clamp(result.material.restitution, 0.f, 1.f);
    result.material.friction = std::max(0.f, result.material.friction);
    result.material.staticFriction = std::max(0.f, result.material.staticFriction);
    return result;
}
bool canCollide(const ColliderDef& a,const ColliderDef& b){if(!a.enabled||!b.enabled)return false;if(a.filter.groupIndex!=0&&a.filter.groupIndex==b.filter.groupIndex)return a.filter.groupIndex>0;return (a.filter.maskBits&b.filter.categoryBits)!=0&&(b.filter.maskBits&a.filter.categoryBits)!=0;}
std::uint64_t pairKey(BodyId a,BodyId b){if(a>b)std::swap(a,b);return (static_cast<std::uint64_t>(a)<<32)|b;}

} // namespace physics2d::detail
