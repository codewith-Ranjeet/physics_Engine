#include "physics2d/Physics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>
#include <utility>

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

namespace {
struct WCircle { Vec2 center; float radius; };
struct WPolygon { std::vector<Vec2> vertices; };
struct WSegment { Vec2 a, b; SegmentSidedness sidedness; };
using Geometry = std::variant<WCircle, WPolygon, WSegment>;
struct Manifold { Vec2 normal{}; float penetration = 0; std::vector<Vec2> points; };
struct Proxy { Body* body; std::size_t collider; Geometry geometry; AABB bounds; };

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
bool pointInPolygon(Vec2 p, const WPolygon& poly) {
    if (poly.vertices.size() < 3) return false;
    float sign = 0;
    for (std::size_t i=0; i<poly.vertices.size(); ++i) {
        const float side = cross(poly.vertices[(i+1)%poly.vertices.size()] - poly.vertices[i], p-poly.vertices[i]);
        if (std::abs(side) <= kEpsilon) continue;
        if (sign == 0) sign = side; else if (sign * side < 0) return false;
    }
    return true;
}
Vec2 closestPoint(Vec2 p, Vec2 a, Vec2 b) { const Vec2 d=b-a; const float n=d.lengthSquared(); return a + d * (n > kEpsilon ? clamp(dot(p-a,d)/n,0,1) : 0); }
void addUnique(std::vector<Vec2>& p, Vec2 v) { for (Vec2 q:p) if ((q-v).lengthSquared()<1e-6f) return; p.push_back(v); }
bool segmentIntersection(Vec2 a, Vec2 b, Vec2 c, Vec2 d, Vec2& out) {
    const Vec2 r=b-a, s=d-c; const float den=cross(r,s); if (std::abs(den)<kEpsilon) return false;
    const float t=cross(c-a,s)/den, u=cross(c-a,r)/den;
    if (t>=-kEpsilon && t<=1+kEpsilon && u>=-kEpsilon && u<=1+kEpsilon) { out=a+r*t; return true; }
    return false;
}
bool polygonPolygon(const WPolygon& a, const WPolygon& b, Manifold& m) {
    float minOverlap=std::numeric_limits<float>::max(); Vec2 best{};
    auto axes=[&](const WPolygon& p) {
        for (std::size_t i=0;i<p.vertices.size();++i) {
            Vec2 axis=(p.vertices[(i+1)%p.vertices.size()]-p.vertices[i]).perpendicular().normalized(); if (axis.lengthSquared()<.5f) continue;
            float alo=dot(a.vertices[0],axis), ahi=alo, blo=dot(b.vertices[0],axis), bhi=blo;
            for(Vec2 v:a.vertices){float q=dot(v,axis);alo=std::min(alo,q);ahi=std::max(ahi,q);}
            for(Vec2 v:b.vertices){float q=dot(v,axis);blo=std::min(blo,q);bhi=std::max(bhi,q);}
            const float overlap=std::min(ahi,bhi)-std::max(alo,blo); if(overlap < -kEpsilon) return false;
            if(overlap<minOverlap){minOverlap=std::max(0.0f,overlap);best=axis;}
        } return true;
    };
    if(a.vertices.size()<3||b.vertices.size()<3||!axes(a)||!axes(b)) return false;
    if(dot(centroid(b)-centroid(a),best)<0) best=-best;
    m.normal=best; m.penetration=minOverlap;
    for(Vec2 v:a.vertices) if(pointInPolygon(v,b)) addUnique(m.points,v);
    for(Vec2 v:b.vertices) if(pointInPolygon(v,a)) addUnique(m.points,v);
    for(std::size_t i=0;i<a.vertices.size();++i) for(std::size_t j=0;j<b.vertices.size();++j) { Vec2 p; if(segmentIntersection(a.vertices[i],a.vertices[(i+1)%a.vertices.size()],b.vertices[j],b.vertices[(j+1)%b.vertices.size()],p)) addUnique(m.points,p); }
    if(m.points.empty()) m.points.push_back((centroid(a)+centroid(b))*.5f);
    if(m.points.size()>2){ const Vec2 tangent=best.perpendicular(); auto mm=std::minmax_element(m.points.begin(),m.points.end(),[&](Vec2 x,Vec2 y){return dot(x,tangent)<dot(y,tangent);}); Vec2 first=*mm.first,last=*mm.second; m.points={first,last}; }
    return true;
}
bool circleCircle(const WCircle& a,const WCircle& b,Manifold& m){Vec2 d=b.center-a.center;float ds=d.lengthSquared(),r=a.radius+b.radius;if(ds>r*r)return false;float n=std::sqrt(ds);m.normal=n>kEpsilon?d/n:Vec2{1,0};m.penetration=r-n;m.points.push_back(a.center+m.normal*(a.radius-m.penetration*.5f));return true;}
bool circlePolygon(const WCircle& c,const WPolygon& p,Manifold& m){
    if (p.vertices.size() < 3) return false;
    float minOverlap = std::numeric_limits<float>::max();
    Vec2 best{};
    auto test = [&](Vec2 axis) {
        axis = axis.normalized();
        if (axis.lengthSquared() < .5f) return true;
        float lo = dot(p.vertices[0], axis), hi = lo;
        for (Vec2 v : p.vertices) {
            const float q = dot(v, axis);
            lo = std::min(lo, q);
            hi = std::max(hi, q);
        }
        const float center = dot(c.center, axis);
        const float overlap = std::min(hi, center + c.radius) - std::max(lo, center - c.radius);
        if (overlap < -kEpsilon) return false;
        if (overlap < minOverlap) { minOverlap = std::max(0.f, overlap); best = axis; }
        return true;
    };
    for (std::size_t i = 0; i < p.vertices.size(); ++i)
        if (!test((p.vertices[(i + 1) % p.vertices.size()] - p.vertices[i]).perpendicular())) return false;
    Vec2 nearest = p.vertices[0];
    float nearestDistance = (nearest - c.center).lengthSquared();
    for (Vec2 v : p.vertices) {
        const float d = (v - c.center).lengthSquared();
        if (d < nearestDistance) { nearestDistance = d; nearest = v; }
    }
    if (!test(nearest - c.center)) return false;
    if (dot(centroid(p) - c.center, best) < 0) best = -best;
    m.normal = best;
    m.penetration = minOverlap;
    m.points.push_back(c.center + best * (c.radius - minOverlap * .5f));
    return true;
}
bool segmentCircle(const WSegment& e,const WCircle& c,Manifold& m){Vec2 p=closestPoint(c.center,e.a,e.b),d=c.center-p;float n=d.length();if(n>c.radius)return false;Vec2 tangent=(e.b-e.a).normalized();Vec2 front{tangent.y,-tangent.x};if(e.sidedness==SegmentSidedness::FrontFace&&dot(d,front)<-kEpsilon)return false;Vec2 normal=e.sidedness==SegmentSidedness::FrontFace?front:(n>kEpsilon?d/n:tangent.perpendicular());m.normal=normal;m.penetration=std::max(0.f,c.radius-(e.sidedness==SegmentSidedness::FrontFace?dot(d,front):n));m.points.push_back(p);return true;}
bool segmentPolygon(const WSegment& e,const WPolygon& p,Manifold& m){
    if (p.vertices.size() < 3) return false;
    const Vec2 direction = (e.b - e.a).normalized();
    if (direction.lengthSquared() < .5f) return false;
    const Vec2 axis = direction.perpendicular();
    const float lineProjection = dot(e.a, axis);
    float minNormal = dot(p.vertices[0], axis), maxNormal = minNormal;
    for (Vec2 v : p.vertices) {
        const float projection = dot(v, axis);
        minNormal = std::min(minNormal, projection);
        maxNormal = std::max(maxNormal, projection);
    }
    if (lineProjection < minNormal - kEpsilon || lineProjection > maxNormal + kEpsilon) return false;

    float minTangent = std::numeric_limits<float>::max(), maxTangent = -minTangent;
    for (Vec2 v : p.vertices) {
        const float projection = dot(v, direction);
        minTangent = std::min(minTangent, projection);
        maxTangent = std::max(maxTangent, projection);
    }
    const float edgeMin = std::min(dot(e.a, direction), dot(e.b, direction));
    const float edgeMax = std::max(dot(e.a, direction), dot(e.b, direction));
    if (maxTangent < edgeMin - kEpsilon || minTangent > edgeMax + kEpsilon) return false;

    Vec2 normal = axis;
    const Vec2 front{direction.y, -direction.x};
    const Vec2 fromEdge = centroid(p) - (e.a + e.b) * .5f;
    if (e.sidedness == SegmentSidedness::FrontFace) {
        if (dot(fromEdge, front) < -kEpsilon) return false;
        normal = front;
    } else if (dot(fromEdge, normal) < 0) {
        normal = -normal;
    }
    m.normal = normal;
    m.penetration = std::max(0.f, std::min(lineProjection - minNormal, maxNormal - lineProjection));
    for (std::size_t i = 0; i < p.vertices.size(); ++i) {
        const Vec2 v = p.vertices[i];
        const float along = dot(v - e.a, direction);
        if (std::abs(dot(v - e.a, axis)) < .005f && along >= edgeMin - kEpsilon && along <= edgeMax + kEpsilon)
            addUnique(m.points, v);
        Vec2 intersection;
        if (segmentIntersection(e.a, e.b, v, p.vertices[(i + 1) % p.vertices.size()], intersection))
            addUnique(m.points, intersection);
    }
    if (m.points.empty()) m.points.push_back((closestPoint(centroid(p), e.a, e.b) + centroid(p)) * .5f);
    if (m.points.size() > 2) {
        const auto extremes = std::minmax_element(m.points.begin(), m.points.end(), [&](Vec2 a, Vec2 b) {
            return dot(a, direction) < dot(b, direction);
        });
        m.points = {*extremes.first, *extremes.second};
    }
    return true;
}
bool collide(const Geometry& a,const Geometry& b,Manifold& m){
    if(auto* ca=std::get_if<WCircle>(&a)){if(auto* cb=std::get_if<WCircle>(&b))return circleCircle(*ca,*cb,m);if(auto* pb=std::get_if<WPolygon>(&b))return circlePolygon(*ca,*pb,m);if(auto* eb=std::get_if<WSegment>(&b)){if(!segmentCircle(*eb,*ca,m))return false;m.normal=-m.normal;return true;}}
    if(auto* pa=std::get_if<WPolygon>(&a)){if(auto* pb=std::get_if<WPolygon>(&b))return polygonPolygon(*pa,*pb,m);if(auto* cb=std::get_if<WCircle>(&b)){if(!circlePolygon(*cb,*pa,m))return false;m.normal=-m.normal;return true;}if(auto* eb=std::get_if<WSegment>(&b)){if(!segmentPolygon(*eb,*pa,m))return false;m.normal=-m.normal;return true;}}
    if(auto* ea=std::get_if<WSegment>(&a)){if(auto* cb=std::get_if<WCircle>(&b))return segmentCircle(*ea,*cb,m);if(auto* pb=std::get_if<WPolygon>(&b))return segmentPolygon(*ea,*pb,m);}
    return false;
}
float areaOf(const Shape& s){if(auto*c=std::get_if<Circle>(&s))return kPi*c->radius*c->radius;if(auto*b=std::get_if<Box>(&s))return std::max(0.f,b->width)*std::max(0.f,b->height);if(auto*p=std::get_if<Polygon>(&s)){float a=0;for(size_t i=0;i<p->vertices.size();++i)a+=cross(p->vertices[i],p->vertices[(i+1)%p->vertices.size()]);return std::abs(a)*.5f;}return 0;}
float inertiaAtOrigin(const Shape& s,float mass){if(auto*c=std::get_if<Circle>(&s))return .5f*mass*c->radius*c->radius;if(auto*b=std::get_if<Box>(&s))return mass*(b->width*b->width+b->height*b->height)/12.f;if(auto*p=std::get_if<Polygon>(&s)){float sum=0;for(size_t i=0;i<p->vertices.size();++i){Vec2 a=p->vertices[i],b=p->vertices[(i+1)%p->vertices.size()];sum+=cross(a,b)*(dot(a,a)+dot(a,b)+dot(b,b));}float ar=areaOf(s);return ar>kEpsilon?std::abs(sum)/12.f*(mass/ar):0;}return 0;}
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
bool rayCircle(Vec2 o,Vec2 d,const WCircle& c,float maxf,float& f,Vec2& n){Vec2 m=o-c.center;float aa=dot(d,d);if(aa<kEpsilon)return false;float b=dot(m,d),cc=dot(m,m)-c.radius*c.radius;if(cc>0&&b>0)return false;float disc=b*b-aa*cc;if(disc<0)return false;f=std::max(0.f,(-b-std::sqrt(disc))/aa);if(f>maxf)return false;n=(o+d*f-c.center).normalized();return true;}
bool rayPolygon(Vec2 o,Vec2 d,const WPolygon& p,float maxf,float& f,Vec2& n){bool hit=false;float best=maxf;for(size_t i=0;i<p.vertices.size();++i){Vec2 a=p.vertices[i],e=p.vertices[(i+1)%p.vertices.size()]-a;float den=cross(d,e);if(std::abs(den)<kEpsilon)continue;float t=cross(a-o,e)/den,u=cross(a-o,d)/den;if(t>=0&&t<=best&&u>=0&&u<=1){best=t;n=e.perpendicular().normalized();if(dot(n,d)>0)n=-n;hit=true;}}if(hit)f=best;return hit;}
bool raySegment(Vec2 o,Vec2 d,const WSegment& e,float maxf,float& f,Vec2& n){Vec2 edge=e.b-e.a;float den=cross(d,edge);if(std::abs(den)<kEpsilon)return false;float t=cross(e.a-o,edge)/den,u=cross(e.a-o,d)/den;if(t<0||t>maxf||u<0||u>1)return false;f=t;n=edge.perpendicular().normalized();if(dot(n,d)>0)n=-n;return true;}
struct ToiHit { float fraction; Vec2 normal; };
std::optional<ToiHit> sweepCircleSegment(Vec2 start, Vec2 translation, float radius, const WSegment& edge) {
    const Vec2 closest = closestPoint(start, edge.a, edge.b);
    if ((start - closest).lengthSquared() <= radius * radius) return std::nullopt;
    const Vec2 tangent = (edge.b - edge.a).normalized();
    if (tangent.lengthSquared() < .5f) return std::nullopt;
    const Vec2 front{tangent.y, -tangent.x};
    std::optional<ToiHit> best;
    auto consider = [&](float fraction, Vec2 normal) {
        if (fraction < 0 || fraction > 1 || dot(translation, normal) >= -kEpsilon) return;
        if (edge.sidedness == SegmentSidedness::FrontFace && dot(normal, front) < .9f) return;
        if (!best || fraction < best->fraction) best = ToiHit{fraction, normal};
    };
    for (Vec2 endpoint : {edge.a, edge.b}) {
        float fraction = 0;
        Vec2 normal{};
        if (rayCircle(start, translation, WCircle{endpoint, radius}, 1.f, fraction, normal))
            consider(fraction, normal);
    }
    const std::array<Vec2, 2> sides{front, -front};
    for (Vec2 side : sides) {
        if (edge.sidedness == SegmentSidedness::FrontFace && dot(side, front) < .9f) continue;
        const float distanceFromLine = dot(start - edge.a, side);
        const float speedTowardLine = dot(translation, side);
        if (distanceFromLine <= radius || speedTowardLine >= -kEpsilon) continue;
        const float fraction = (radius - distanceFromLine) / speedTowardLine;
        if (fraction < 0 || fraction > 1) continue;
        const Vec2 centerAtImpact = start + translation * fraction;
        const float along = dot(centerAtImpact - edge.a, tangent);
        const float length = distance(edge.a, edge.b);
        if (along >= 0 && along <= length) consider(fraction, side);
    }
    return best;
}
std::optional<ToiHit> sweepCircleGeometry(Vec2 start, Vec2 translation, float radius, const Geometry& obstacle) {
    Manifold initialContact;
    if (collide(Geometry{WCircle{start, radius}}, obstacle, initialContact)) return std::nullopt;
    if (const auto* circle = std::get_if<WCircle>(&obstacle)) {
        float fraction = 0;
        Vec2 normal{};
        if (rayCircle(start, translation, WCircle{circle->center, circle->radius + radius}, 1.f, fraction, normal)
            && dot(translation, normal) < -kEpsilon) return ToiHit{fraction, normal};
        return std::nullopt;
    }
    if (const auto* segment = std::get_if<WSegment>(&obstacle))
        return sweepCircleSegment(start, translation, radius, *segment);
    const auto& polygon = std::get<WPolygon>(obstacle);
    std::optional<ToiHit> best;
    const Vec2 center = centroid(polygon);
    for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
        WSegment edge{polygon.vertices[i], polygon.vertices[(i + 1) % polygon.vertices.size()], SegmentSidedness::TwoSided};
        auto hit = sweepCircleSegment(start, translation, radius, edge);
        if (!hit) continue;
        const Vec2 impactCenter = start + translation * hit->fraction;
        const Vec2 surfacePoint = impactCenter - hit->normal * radius;
        if (dot(center - surfacePoint, hit->normal) >= 0) continue;
        if (!best || hit->fraction < best->fraction) best = hit;
    }
    return best;
}
} // namespace

std::vector<AabbPair> bruteForceAabbPairs(const std::vector<AABB>& bounds) {
    std::vector<AabbPair> pairs;
    for (std::size_t i = 0; i < bounds.size(); ++i)
        for (std::size_t j = i + 1; j < bounds.size(); ++j)
            if (bounds[i].overlaps(bounds[j])) pairs.emplace_back(i, j);
    return pairs;
}

std::vector<AabbPair> sweepAndPruneAabbPairs(const std::vector<AABB>& bounds) {
    std::vector<std::size_t> order(bounds.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        if (bounds[a].min.x == bounds[b].min.x) return a < b;
        return bounds[a].min.x < bounds[b].min.x;
    });
    std::vector<AabbPair> pairs;
    for (std::size_t i = 0; i < order.size(); ++i) {
        for (std::size_t j = i + 1; j < order.size(); ++j) {
            if (bounds[order[j]].min.x > bounds[order[i]].max.x) break;
            if (bounds[order[i]].overlaps(bounds[order[j]]))
                pairs.emplace_back(std::min(order[i], order[j]), std::max(order[i], order[j]));
        }
    }
    std::sort(pairs.begin(), pairs.end());
    return pairs;
}

void Body::setTransform(Vec2 p,float a){def_.position=p;def_.rotation=a;setAwake(true);}
void Body::setVelocity(Vec2 v){if(def_.type==BodyType::Dynamic||def_.type==BodyType::Kinematic){def_.velocity=v;setAwake(true);}}
void Body::setAngularVelocity(float v){if(!def_.fixedRotation&&(def_.type==BodyType::Dynamic||def_.type==BodyType::Kinematic)){def_.angularVelocity=v;setAwake(true);}}
void Body::applyForce(Vec2 f){if(def_.type!=BodyType::Dynamic)return;force_+=f;setAwake(true);}
void Body::applyForce(Vec2 f,Vec2 p){if(def_.type!=BodyType::Dynamic)return;force_+=f;torque_+=cross(p-def_.position,f);setAwake(true);}
void Body::applyForceLocal(Vec2 f,Vec2 p){applyForce(rotate(f,def_.rotation),transform().pointToWorld(p));}
void Body::applyImpulse(Vec2 i){if(def_.type!=BodyType::Dynamic)return;def_.velocity+=i*invMass_;setAwake(true);}
void Body::applyImpulse(Vec2 i,Vec2 p){if(def_.type!=BodyType::Dynamic)return;Vec2 r=p-def_.position;def_.velocity+=i*invMass_;def_.angularVelocity+=invInertia_*cross(r,i);setAwake(true);}
void Body::applyImpulseLocal(Vec2 i,Vec2 p){applyImpulse(rotate(i,def_.rotation),transform().pointToWorld(p));}
void Body::applyTorque(float t){if(def_.type==BodyType::Dynamic&&!def_.fixedRotation){torque_+=t;setAwake(true);}}
void Body::setAwake(bool a){awake_=a;if(a)sleepTime_=0;else{def_.velocity={};def_.angularVelocity=0;force_={};torque_=0;}}

struct World::Joint {JointId id;bool revolute;DistanceJointDef distance;RevoluteJointDef pivot;};
struct World::Contact {
    Body* a;
    Body* b;
    std::size_t colliderA, colliderB;
    Manifold m;
    float restitution, friction, staticFriction;
    bool sensor;
    std::vector<float> normalImpulses;
    std::vector<float> tangentImpulses;
    std::vector<float> restitutionBiases;
};

World::World(WorldSettings s):settings_(s){
    if(!std::isfinite(settings_.fixedTimeStep)||settings_.fixedTimeStep<=0)settings_.fixedTimeStep=1.f/60.f;
    settings_.maxFrameTime=std::isfinite(settings_.maxFrameTime)?std::max(settings_.maxFrameTime,settings_.fixedTimeStep):.25f;
    settings_.velocityIterations=std::max(1,settings_.velocityIterations);
    settings_.positionIterations=std::max(1,settings_.positionIterations);
    settings_.maxSubSteps=std::max(1,settings_.maxSubSteps);
    settings_.sleepLinearThreshold=std::max(0.f,settings_.sleepLinearThreshold);
    settings_.sleepAngularThreshold=std::max(0.f,settings_.sleepAngularThreshold);
    settings_.sleepTime=std::max(0.f,settings_.sleepTime);
}
World::~World() = default;
World::World(World&&) noexcept = default;
World& World::operator=(World&&) noexcept = default;
Body* World::findBody(BodyId id){for(auto& b:bodies_)if(b->id_==id)return b.get();return nullptr;}
const Body* World::findBody(BodyId id)const{for(auto& b:bodies_)if(b->id_==id)return b.get();return nullptr;}
Body* World::body(BodyId id){return findBody(id);} const Body* World::body(BodyId id)const{return findBody(id);}
BodyId World::createBody(const BodyDef& d){if(!finite(d.position)||!finite(d.velocity)||!std::isfinite(d.rotation)||!std::isfinite(d.angularVelocity)||!std::isfinite(d.mass)||d.mass<0||!std::isfinite(d.linearDamping)||!std::isfinite(d.angularDamping)||!std::isfinite(d.gravityScale))return kInvalidBodyId;auto b=std::make_unique<Body>();b->id_=nextBodyId_++;b->def_=d;b->def_.linearDamping=std::max(0.f,d.linearDamping);b->def_.angularDamping=std::max(0.f,d.angularDamping);b->awake_=d.type!=BodyType::Static;updateMass(*b);BodyId id=b->id_;bodies_.push_back(std::move(b));return id;}
bool World::destroyBody(BodyId id){auto it=std::find_if(bodies_.begin(),bodies_.end(),[&](const auto& b){return b->id_==id;});if(it==bodies_.end())return false;bodies_.erase(it);joints_.erase(std::remove_if(joints_.begin(),joints_.end(),[&](const Joint& j){return j.revolute?(j.pivot.bodyA==id||j.pivot.bodyB==id):(j.distance.bodyA==id||j.distance.bodyB==id);}),joints_.end());contacts_.erase(std::remove_if(contacts_.begin(),contacts_.end(),[&](const Contact& c){return c.a->id_==id||c.b->id_==id;}),contacts_.end());return true;}
void World::updateMass(Body& b){if(b.def_.type!=BodyType::Dynamic){b.mass_=b.invMass_=b.inertia_=b.invInertia_=0;return;}float autoMass=0,autoI=0;for(const auto& c:b.colliders_){float m=areaOf(c.shape)*std::max(0.f,c.material.density);autoMass+=m;autoI+=inertiaAtOrigin(c.shape,m)+m*c.localTransform.position.lengthSquared();}if(autoMass<kEpsilon){autoMass=1;autoI=1;}const float scale=b.def_.mass>kEpsilon?b.def_.mass/autoMass:1.f;b.mass_=b.def_.mass>kEpsilon?b.def_.mass:autoMass;b.invMass_=1.f/b.mass_;b.inertia_=autoI*scale;if(b.def_.fixedRotation||b.inertia_<kEpsilon){b.inertia_=0;b.invInertia_=0;}else b.invInertia_=1.f/b.inertia_;}
bool World::addCollider(BodyId id,const ColliderDef& definition) {
    Body* target = findBody(id);
    const auto validated = validatedCollider(definition);
    if (!target || !validated) return false;
    target->colliders_.push_back(*validated);
    updateMass(*target);
    target->setAwake(true);
    contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), [id](const Contact& c) {
        return c.a->id_ == id || c.b->id_ == id;
    }), contacts_.end());
    return true;
}
bool World::addCircle(BodyId id,float r,const ColliderDef& p){ColliderDef d=p;d.shape=Circle{r};return addCollider(id,d);}
bool World::addBox(BodyId id,float w,float h,const ColliderDef& p){ColliderDef d=p;d.shape=Box{w,h};return addCollider(id,d);}
bool World::addPolygon(BodyId id,const std::vector<Vec2>& v,const ColliderDef& p){ColliderDef d=p;d.shape=Polygon{v};return addCollider(id,d);}
bool World::addSegment(BodyId id,Vec2 a,Vec2 b,const ColliderDef& p,SegmentSidedness sidedness){ColliderDef d=p;d.shape=Segment{a,b,sidedness};return addCollider(id,d);}
bool World::destroyCollider(BodyId id,std::size_t index){Body*b=findBody(id);if(!b||index>=b->colliders_.size())return false;b->colliders_.erase(b->colliders_.begin()+static_cast<std::ptrdiff_t>(index));updateMass(*b);contacts_.erase(std::remove_if(contacts_.begin(),contacts_.end(),[id](const Contact&c){return c.a->id_==id||c.b->id_==id;}),contacts_.end());return true;}
bool World::updateCollider(BodyId id, std::size_t index, const ColliderDef& definition) {
    Body* target = findBody(id);
    const auto validated = validatedCollider(definition);
    if (!target || index >= target->colliders_.size() || !validated) return false;
    target->colliders_[index] = *validated;
    updateMass(*target);
    target->setAwake(true);
    contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), [id](const Contact& c) {
        return c.a->id_ == id || c.b->id_ == id;
    }), contacts_.end());
    return true;
}
bool World::setTransform(BodyId id, Vec2 position, float rotation) {
    Body* target = findBody(id);
    if (!target || !finite(position) || !std::isfinite(rotation)) return false;
    target->setTransform(position, rotation);
    contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), [id](const Contact& c) {
        return c.a->id_ == id || c.b->id_ == id;
    }), contacts_.end());
    return true;
}
bool World::setBodyType(BodyId id, BodyType type) {
    Body* target = findBody(id);
    if (!target) return false;
    target->def_.type = type;
    updateMass(*target);
    target->setAwake(type != BodyType::Static);
    if (type == BodyType::Static) { target->def_.velocity = {}; target->def_.angularVelocity = 0; }
    contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), [id](const Contact& c) {
        return c.a->id_ == id || c.b->id_ == id;
    }), contacts_.end());
    return true;
}
bool World::setBodyMass(BodyId id, float mass) {
    Body* target = findBody(id);
    if (!target || !std::isfinite(mass) || mass < 0) return false;
    target->def_.mass = mass;
    updateMass(*target);
    target->setAwake(true);
    return true;
}
bool World::setBodyDamping(BodyId id, float linear, float angular) {
    Body* target = findBody(id);
    if (!target || !std::isfinite(linear) || !std::isfinite(angular) || linear < 0 || angular < 0) return false;
    target->def_.linearDamping = linear;
    target->def_.angularDamping = angular;
    target->setAwake(true);
    return true;
}
bool World::setGravityScale(BodyId id, float scale) {
    Body* target = findBody(id);
    if (!target || !std::isfinite(scale)) return false;
    target->def_.gravityScale = scale;
    target->setAwake(true);
    return true;
}
bool World::setFixedRotation(BodyId id, bool fixed) {
    Body* target = findBody(id);
    if (!target) return false;
    target->def_.fixedRotation = fixed;
    if (fixed) target->def_.angularVelocity = 0;
    updateMass(*target);
    target->setAwake(true);
    return true;
}
bool World::setBullet(BodyId id, bool bullet) {
    Body* target = findBody(id);
    if (!target) return false;
    target->def_.bullet = bullet;
    return true;
}
bool World::setBodyEnabled(BodyId id, bool enabled) {
    Body* target = findBody(id);
    if (!target) return false;
    target->def_.enabled = enabled;
    target->setAwake(enabled);
    contacts_.erase(std::remove_if(contacts_.begin(), contacts_.end(), [id](const Contact& c) {
        return c.a->id_ == id || c.b->id_ == id;
    }), contacts_.end());
    return true;
}
void World::clear() {
    contacts_.clear();
    joints_.clear();
    bodies_.clear();
    events_.clear();
    accumulator_ = 0;
}
std::vector<BodyId> World::bodyIds() const {
    std::vector<BodyId> ids;
    ids.reserve(bodies_.size());
    for (const auto& body : bodies_) ids.push_back(body->id_);
    return ids;
}
std::vector<DebugContact> World::debugContacts() const {
    std::vector<DebugContact> result;
    for (const Contact& contact : contacts_) {
        for (Vec2 point : contact.m.points)
            result.push_back({contact.a->id_, contact.b->id_, point, contact.m.normal, contact.m.penetration, contact.sensor});
    }
    return result;
}
std::vector<DebugJoint> World::debugJoints() const {
    std::vector<DebugJoint> result;
    for (const Joint& joint : joints_) {
        const Body* a = body(joint.revolute ? joint.pivot.bodyA : joint.distance.bodyA);
        const Body* b = body(joint.revolute ? joint.pivot.bodyB : joint.distance.bodyB);
        if (!a || !b) continue;
        const Vec2 localA = joint.revolute ? joint.pivot.localAnchorA : joint.distance.localAnchorA;
        const Vec2 localB = joint.revolute ? joint.pivot.localAnchorB : joint.distance.localAnchorB;
        result.push_back({a->id_, b->id_, a->transform().pointToWorld(localA), b->transform().pointToWorld(localB)});
    }
    return result;
}
JointId World::createDistanceJoint(const DistanceJointDef& d){if(!body(d.bodyA)||!body(d.bodyB)||d.bodyA==d.bodyB)return 0;Joint j{};j.id=nextJointId_++;j.distance=d;if(j.distance.length<0)j.distance.length=distance(body(d.bodyA)->transform().pointToWorld(d.localAnchorA),body(d.bodyB)->transform().pointToWorld(d.localAnchorB));joints_.push_back(j);return j.id;}
JointId World::createRevoluteJoint(const RevoluteJointDef& d){if(!body(d.bodyA)||!body(d.bodyB)||d.bodyA==d.bodyB)return 0;Joint j{};j.id=nextJointId_++;j.revolute=true;j.pivot=d;joints_.push_back(j);return j.id;}
bool World::destroyJoint(JointId id){auto n=joints_.size();joints_.erase(std::remove_if(joints_.begin(),joints_.end(),[&](const Joint& j){return j.id==id;}),joints_.end());return n!=joints_.size();}
void World::clearForces(){for(auto& b:bodies_){b->force_={};b->torque_=0;}}
bool World::setSettings(const WorldSettings& settings) {
    if (!finite(settings.gravity) || !std::isfinite(settings.fixedTimeStep) || settings.fixedTimeStep <= 0
        || !std::isfinite(settings.maxFrameTime) || settings.maxFrameTime <= 0
        || settings.velocityIterations < 1 || settings.positionIterations < 1 || settings.maxSubSteps < 1
        || settings.sleepLinearThreshold < 0 || settings.sleepAngularThreshold < 0 || settings.sleepTime < 0) return false;
    settings_ = settings;
    settings_.maxFrameTime = std::max(settings_.maxFrameTime, settings_.fixedTimeStep);
    accumulator_ = std::min(accumulator_, settings_.fixedTimeStep);
    return true;
}
void World::step(float frameTime){if(!std::isfinite(frameTime)||frameTime<=0)return;accumulator_+=std::min(frameTime,settings_.maxFrameTime);int count=0;while(accumulator_>=settings_.fixedTimeStep&&count<settings_.maxSubSteps){singleStep(settings_.fixedTimeStep);accumulator_-=settings_.fixedTimeStep;++count;}if(count==settings_.maxSubSteps&&accumulator_>=settings_.fixedTimeStep)accumulator_=std::fmod(accumulator_,settings_.fixedTimeStep);}
void World::stepFixed(){singleStep(settings_.fixedTimeStep);}

void World::singleStep(float dt) {
    int substeps = 1;
    for (const auto& ptr : bodies_) {
        const Body& b = *ptr;
        if (!b.def_.bullet || b.def_.type != BodyType::Dynamic || !b.awake_) continue;
        float feature = std::numeric_limits<float>::max();
        for (const auto& c : b.colliders_) {
            if (const auto* circle = std::get_if<Circle>(&c.shape)) feature = std::min(feature, circle->radius);
            else if (const auto* box = std::get_if<Box>(&c.shape)) feature = std::min(feature, std::min(box->width, box->height) * .5f);
        }
        if (feature < std::numeric_limits<float>::max()) {
            const int needed = static_cast<int>(std::ceil(b.def_.velocity.length() * dt / std::max(feature * .5f, .01f)));
            substeps = std::max(substeps, std::min(settings_.maxSubSteps, needed));
        }
    }

    const float h = dt / static_cast<float>(std::max(1, substeps));
    const std::vector<Contact> oldContacts = contacts_;
    for (int sub = 0; sub < substeps; ++sub) {
        // Damped distance joints add spring forces at their anchors.
        for (const Joint& joint : joints_) {
            if (joint.revolute || joint.distance.stiffness <= 0) continue;
            Body* a = body(joint.distance.bodyA);
            Body* b = body(joint.distance.bodyB);
            if (!a || !b) continue;
            const Vec2 pa = a->transform().pointToWorld(joint.distance.localAnchorA);
            const Vec2 pb = b->transform().pointToWorld(joint.distance.localAnchorB);
            const Vec2 delta = pb - pa;
            const float length = delta.length();
            if (length < kEpsilon) continue;
            const Vec2 normal = delta / length;
            const Vec2 ra = pa - a->def_.position;
            const Vec2 rb = pb - b->def_.position;
            const Vec2 relativeVelocity = b->def_.velocity + cross(b->def_.angularVelocity, rb)
                - a->def_.velocity - cross(a->def_.angularVelocity, ra);
            const float magnitude = joint.distance.stiffness * (length - joint.distance.length)
                + joint.distance.damping * dot(relativeVelocity, normal);
            const Vec2 force = normal * magnitude;
            a->applyForce(force, pa);
            b->applyForce(-force, pb);
        }

        for (auto& ptr : bodies_) {
            Body& b = *ptr;
            if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
            if (b.def_.type == BodyType::Dynamic) {
                b.def_.velocity += (settings_.gravity * b.def_.gravityScale + b.force_ * b.invMass_) * h;
                if (!b.def_.fixedRotation) b.def_.angularVelocity += b.torque_ * b.invInertia_ * h;
            }
            b.def_.velocity *= 1.f / (1.f + std::max(0.f, b.def_.linearDamping) * h);
            b.def_.angularVelocity *= 1.f / (1.f + std::max(0.f, b.def_.angularDamping) * h);
        }

        // Advance the whole world to the earliest bullet-circle time of impact,
        // resolve it, then continue with the remaining time. Targets contribute
        // their translational velocity to the relative sweep.
        float remaining = h;
        for (int impact = 0; impact < 8 && remaining > kEpsilon; ++impact) {
            struct Candidate {
                float fraction = 1.f;
                Body* bullet = nullptr;
                Body* target = nullptr;
                std::size_t bulletCollider = 0;
                std::size_t targetCollider = 0;
                Vec2 normal{};
            } best;

            for (auto& bulletPtr : bodies_) {
                Body* moving = bulletPtr.get();
                if (!moving->def_.enabled || moving->type() != BodyType::Dynamic || !moving->bullet() || !moving->awake_) continue;
                for (std::size_t bi = 0; bi < moving->colliders_.size(); ++bi) {
                    const ColliderDef& bulletDef = moving->colliders_[bi];
                    const auto* bulletShape = std::get_if<Circle>(&bulletDef.shape);
                    if (!bulletDef.enabled || bulletDef.sensor || !bulletShape) continue;
                    const auto bulletGeometry = std::get<WCircle>(worldGeometry(*moving, bulletDef));
                    for (auto& targetPtr : bodies_) {
                        Body* target = targetPtr.get();
                        if (target == moving || !target->def_.enabled) continue;
                        for (std::size_t ti = 0; ti < target->colliders_.size(); ++ti) {
                            const ColliderDef& targetDef = target->colliders_[ti];
                            if (!targetDef.enabled || targetDef.sensor || !canCollide(bulletDef, targetDef)) continue;
                            if (target->type() == BodyType::Static && moving->type() == BodyType::Static) continue;
                            const Geometry obstacle = worldGeometry(*target, targetDef);
                            const Vec2 relativeTranslation = (moving->def_.velocity - target->def_.velocity) * remaining;
                            const Vec2 end = bulletGeometry.center + relativeTranslation;
                            const AABB sweepBounds = AABB::united(
                                {{bulletGeometry.center.x - bulletGeometry.radius, bulletGeometry.center.y - bulletGeometry.radius},
                                 {bulletGeometry.center.x + bulletGeometry.radius, bulletGeometry.center.y + bulletGeometry.radius}},
                                {{end.x - bulletGeometry.radius, end.y - bulletGeometry.radius},
                                 {end.x + bulletGeometry.radius, end.y + bulletGeometry.radius}});
                            if (!sweepBounds.overlaps(boundsOf(obstacle))) continue;
                            const auto hit = sweepCircleGeometry(bulletGeometry.center, relativeTranslation, bulletGeometry.radius, obstacle);
                            if (hit && hit->fraction < best.fraction) {
                                best = {hit->fraction, moving, target, bi, ti, hit->normal};
                            }
                        }
                    }
                }
            }

            if (!best.bullet) {
                for (auto& ptr : bodies_) {
                    Body& b = *ptr;
                    if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
                    b.def_.position += b.def_.velocity * remaining;
                    if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * remaining;
                }
                remaining = 0.f;
                break;
            }

            const float travel = remaining * best.fraction;
            for (auto& ptr : bodies_) {
                Body& b = *ptr;
                if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
                b.def_.position += b.def_.velocity * travel;
                if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * travel;
            }
            remaining -= travel;

            const ColliderDef& bulletDef = best.bullet->colliders_[best.bulletCollider];
            const auto bulletGeometry = std::get<WCircle>(worldGeometry(*best.bullet, bulletDef));
            const Vec2 point = bulletGeometry.center - best.normal * bulletGeometry.radius;
            const Vec2 ra = point - best.bullet->def_.position;
            const Vec2 rb = point - best.target->def_.position;
            const Vec2 relativeVelocity = best.bullet->def_.velocity + cross(best.bullet->def_.angularVelocity, ra)
                - best.target->def_.velocity - cross(best.target->def_.angularVelocity, rb);
            const float normalVelocity = dot(relativeVelocity, best.normal);
            const float raN = cross(ra, best.normal);
            const float rbN = cross(rb, best.normal);
            const float denominator = best.bullet->invMass_ + best.target->invMass_
                + raN * raN * best.bullet->invInertia_ + rbN * rbN * best.target->invInertia_;
            if (normalVelocity < 0.f && denominator > kEpsilon) {
                const ColliderDef& targetDef = best.target->colliders_[best.targetCollider];
                const float restitution = std::max(bulletDef.material.restitution, targetDef.material.restitution);
                const float magnitude = -(1.f + restitution) * normalVelocity / denominator;
                const Vec2 impulse = best.normal * magnitude;
                best.bullet->def_.velocity += impulse * best.bullet->invMass_;
                best.bullet->def_.angularVelocity += best.bullet->invInertia_ * cross(ra, impulse);
                best.bullet->setAwake(true);
                if (best.target->type() == BodyType::Dynamic) {
                    best.target->def_.velocity -= impulse * best.target->invMass_;
                    best.target->def_.angularVelocity -= best.target->invInertia_ * cross(rb, impulse);
                    best.target->setAwake(true);
                }
            }
        }
        if (remaining > kEpsilon) {
            for (auto& ptr : bodies_) {
                Body& b = *ptr;
                if (!b.def_.enabled || b.def_.type == BodyType::Static || !b.awake_) continue;
                b.def_.position += b.def_.velocity * remaining;
                if (!b.def_.fixedRotation) b.def_.rotation += b.def_.angularVelocity * remaining;
            }
        }

        std::vector<Proxy> proxies;
        for (auto& ptr : bodies_) {
            Body* b = ptr.get();
            if (!b->def_.enabled) continue;
            for (std::size_t i = 0; i < b->colliders_.size(); ++i) {
                const auto& collider = b->colliders_[i];
                if (!collider.enabled) continue;
                Geometry geometry = worldGeometry(*b, collider);
                proxies.push_back({b, i, geometry, boundsOf(geometry)});
            }
        }
        std::vector<AABB> proxyBounds;
        proxyBounds.reserve(proxies.size());
        for (const Proxy& proxy : proxies) proxyBounds.push_back(proxy.bounds);
        std::vector<Contact> current;
        for (const AabbPair& pair : sweepAndPruneAabbPairs(proxyBounds)) {
            Proxy& a = proxies[pair.first];
            Proxy& b = proxies[pair.second];
            if (a.body == b.body) continue;
            if (a.body->type() == BodyType::Static && b.body->type() == BodyType::Static) continue;
            if (a.body->type() != BodyType::Dynamic && b.body->type() != BodyType::Dynamic
                && !a.body->bullet() && !b.body->bullet()) continue;
            const ColliderDef& ca = a.body->colliders_[a.collider];
            const ColliderDef& cb = b.body->colliders_[b.collider];
            if (!canCollide(ca, cb)) continue;
            Manifold manifold;
            if (!collide(a.geometry, b.geometry, manifold)) continue;
            current.push_back({a.body, b.body, a.collider, b.collider, std::move(manifold),
                std::max(ca.material.restitution, cb.material.restitution),
                std::sqrt(std::max(0.f, ca.material.friction * cb.material.friction)),
                std::sqrt(std::max(0.f, ca.material.staticFriction * cb.material.staticFriction)),
                ca.sensor || cb.sensor, {}, {}, {}});
        }

        // Match nearby contact points with the previous step for warm starting.
        for (Contact& contact : current) {
            contact.normalImpulses.assign(contact.m.points.size(), 0.f);
            contact.tangentImpulses.assign(contact.m.points.size(), 0.f);
            contact.restitutionBiases.assign(contact.m.points.size(), 0.f);
            if (!contact.sensor) {
                for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
                    const Vec2 point = contact.m.points[i];
                    const Vec2 ra = point - contact.a->def_.position;
                    const Vec2 rb = point - contact.b->def_.position;
                    const Vec2 rv = contact.b->def_.velocity + cross(contact.b->def_.angularVelocity, rb)
                        - contact.a->def_.velocity - cross(contact.a->def_.angularVelocity, ra);
                    const float vn = dot(rv, contact.m.normal);
                    if (vn < -1.f) contact.restitutionBiases[i] = contact.restitution * vn;
                }
            }
            if (contact.sensor) continue;
            for (const Contact& cached : contacts_) {
                if (cached.sensor || cached.a->id_ != contact.a->id_ || cached.b->id_ != contact.b->id_
                    || cached.colliderA != contact.colliderA || cached.colliderB != contact.colliderB
                    || dot(cached.m.normal, contact.m.normal) < .9f) continue;
                for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
                    float closestDistance = .05f * .05f;
                    std::size_t closest = cached.m.points.size();
                    for (std::size_t j = 0; j < cached.m.points.size(); ++j) {
                        const float d = (contact.m.points[i] - cached.m.points[j]).lengthSquared();
                        if (d < closestDistance) { closestDistance = d; closest = j; }
                    }
                    if (closest < cached.normalImpulses.size()) {
                        contact.normalImpulses[i] = cached.normalImpulses[closest];
                        contact.tangentImpulses[i] = cached.tangentImpulses[closest];
                    }
                }
                break;
            }
        }

        auto applyContactImpulse = [](Body& a, Body& b, Vec2 ra, Vec2 rb, Vec2 impulse) {
            if (a.type() == BodyType::Dynamic) {
                a.def_.velocity -= impulse * a.invMass_;
                a.def_.angularVelocity -= a.invInertia_ * cross(ra, impulse);
                if (impulse.lengthSquared() > kEpsilon) a.setAwake(true);
            }
            if (b.type() == BodyType::Dynamic) {
                b.def_.velocity += impulse * b.invMass_;
                b.def_.angularVelocity += b.invInertia_ * cross(rb, impulse);
                if (impulse.lengthSquared() > kEpsilon) b.setAwake(true);
            }
        };
        for (Contact& contact : current) {
            if (contact.sensor) continue;
            Body& a = *contact.a;
            Body& b = *contact.b;
            const Vec2 tangent = contact.m.normal.perpendicular();
            for (std::size_t i = 0; i < contact.m.points.size(); ++i) {
                const Vec2 point = contact.m.points[i];
                const Vec2 ra = point - a.def_.position;
                const Vec2 rb = point - b.def_.position;
                applyContactImpulse(a, b, ra, rb,
                    contact.m.normal * contact.normalImpulses[i] + tangent * contact.tangentImpulses[i]);
            }
        }

        // Sequential normal and Coulomb friction impulses.
        for (int iteration = 0; iteration < settings_.velocityIterations; ++iteration) {
            for (Contact& contact : current) {
                if (contact.sensor) continue;
                Body& a = *contact.a;
                Body& b = *contact.b;
                for (std::size_t pointIndex = 0; pointIndex < contact.m.points.size(); ++pointIndex) {
                    const Vec2 point = contact.m.points[pointIndex];
                    const Vec2 ra = point - a.def_.position;
                    const Vec2 rb = point - b.def_.position;
                    Vec2 relativeVelocity = b.def_.velocity + cross(b.def_.angularVelocity, rb)
                        - a.def_.velocity - cross(a.def_.angularVelocity, ra);
                    const float normalVelocity = dot(relativeVelocity, contact.m.normal);
                    const float raN = cross(ra, contact.m.normal);
                    const float rbN = cross(rb, contact.m.normal);
                    const float denominator = a.invMass_ + b.invMass_
                        + raN * raN * a.invInertia_ + rbN * rbN * b.invInertia_;
                    if (denominator < kEpsilon) continue;
                    const float lambda = -(normalVelocity + contact.restitutionBiases[pointIndex]) / denominator
                        / static_cast<float>(contact.m.points.size());
                    const float previousNormalImpulse = contact.normalImpulses[pointIndex];
                    contact.normalImpulses[pointIndex] = std::max(0.f, previousNormalImpulse + lambda);
                    const float normalImpulseDelta = contact.normalImpulses[pointIndex] - previousNormalImpulse;
                    applyContactImpulse(a, b, ra, rb, contact.m.normal * normalImpulseDelta);

                    relativeVelocity = b.def_.velocity + cross(b.def_.angularVelocity, rb)
                        - a.def_.velocity - cross(a.def_.angularVelocity, ra);
                    const Vec2 tangent = contact.m.normal.perpendicular();
                    const float raT = cross(ra, tangent);
                    const float rbT = cross(rb, tangent);
                    const float tangentDenominator = a.invMass_ + b.invMass_
                        + raT * raT * a.invInertia_ + rbT * rbT * b.invInertia_;
                    if (tangentDenominator < kEpsilon) continue;
                    const float tangentLambda = -dot(relativeVelocity, tangent) / tangentDenominator
                        / static_cast<float>(contact.m.points.size());
                    const float previousTangentImpulse = contact.tangentImpulses[pointIndex];
                    float nextTangentImpulse = previousTangentImpulse + tangentLambda;
                    const float staticLimit = contact.staticFriction * contact.normalImpulses[pointIndex];
                    if (std::abs(nextTangentImpulse) > staticLimit) {
                        const float dynamicLimit = contact.friction * contact.normalImpulses[pointIndex];
                        nextTangentImpulse = clamp(nextTangentImpulse, -dynamicLimit, dynamicLimit);
                    }
                    contact.tangentImpulses[pointIndex] = nextTangentImpulse;
                    applyContactImpulse(a, b, ra, rb, tangent * (nextTangentImpulse - previousTangentImpulse));
                }
            }
        }

        // Correct residual overlap and keep joint anchors together.
        for (int iteration = 0; iteration < settings_.positionIterations; ++iteration) {
            for (Contact& contact : current) {
                if (contact.sensor) continue;
                Body& a = *contact.a;
                Body& b = *contact.b;
                const float inverseMass = a.invMass_ + b.invMass_;
                if (inverseMass < kEpsilon) continue;
                const float error = std::max(0.f, contact.m.penetration - .005f);
                const float magnitude = .6f * error / inverseMass;
                const Vec2 correction = contact.m.normal * magnitude;
                if (a.type() == BodyType::Dynamic) a.def_.position -= correction * a.invMass_;
                if (b.type() == BodyType::Dynamic) b.def_.position += correction * b.invMass_;
                contact.m.penetration = std::max(0.f, contact.m.penetration - .6f * error);
            }
            for (const Joint& joint : joints_) {
                Body* a = body(joint.revolute ? joint.pivot.bodyA : joint.distance.bodyA);
                Body* b = body(joint.revolute ? joint.pivot.bodyB : joint.distance.bodyB);
                if (!a || !b || (!joint.revolute && joint.distance.stiffness > 0)) continue;
                const Vec2 localA = joint.revolute ? joint.pivot.localAnchorA : joint.distance.localAnchorA;
                const Vec2 localB = joint.revolute ? joint.pivot.localAnchorB : joint.distance.localAnchorB;
                const Vec2 pa = a->transform().pointToWorld(localA);
                const Vec2 pb = b->transform().pointToWorld(localB);
                const Vec2 delta = pb - pa;
                const float length = delta.length();
                if (length < kEpsilon) continue;
                const float target = joint.revolute ? 0.f : joint.distance.length;
                const float inverseMass = a->invMass_ + b->invMass_;
                if (inverseMass < kEpsilon) continue;
                const Vec2 correction = delta * (clamp(length - target, -.2f, .2f) * .45f / (length * inverseMass));
                if (a->type() == BodyType::Dynamic) a->def_.position += correction * a->invMass_;
                if (b->type() == BodyType::Dynamic) b->def_.position -= correction * b->invMass_;
            }
        }
        contacts_ = std::move(current);
    }

    std::set<std::uint64_t> before, after, sensorBefore, sensorAfter;
    for (const Contact& contact : oldContacts) {
        const auto key = pairKey(contact.a->id_, contact.b->id_);
        before.insert(key);
        if (contact.sensor) sensorBefore.insert(key);
    }
    for (const Contact& contact : contacts_) {
        const auto key = pairKey(contact.a->id_, contact.b->id_);
        after.insert(key);
        if (contact.sensor) sensorAfter.insert(key);
    }
    events_.clear();
    for (auto key : after) if (!before.count(key))
        events_.push_back({ContactEventType::Begin, static_cast<BodyId>(key >> 32), static_cast<BodyId>(key & 0xffffffff), sensorAfter.count(key) > 0});
    for (auto key : before) if (!after.count(key))
        events_.push_back({ContactEventType::End, static_cast<BodyId>(key >> 32), static_cast<BodyId>(key & 0xffffffff), sensorBefore.count(key) > 0});

    for (auto& ptr : bodies_) {
        Body& b = *ptr;
        b.force_ = {};
        b.torque_ = 0;
        if (b.def_.type != BodyType::Dynamic || !b.def_.allowSleep) continue;
        if (b.def_.velocity.lengthSquared() < settings_.sleepLinearThreshold * settings_.sleepLinearThreshold
            && std::abs(b.def_.angularVelocity) < settings_.sleepAngularThreshold) {
            b.sleepTime_ += dt;
            if (b.sleepTime_ >= settings_.sleepTime) b.setAwake(false);
        } else {
            b.sleepTime_ = 0;
        }
    }
}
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
