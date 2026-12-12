#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace physics2d::detail {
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

} // namespace physics2d::detail
