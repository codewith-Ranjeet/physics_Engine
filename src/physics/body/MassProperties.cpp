#include "../internal/PhysicsInternal.hpp"

#include <cmath>

namespace physics2d::detail {
float areaOf(const Shape& s){if(auto*c=std::get_if<Circle>(&s))return kPi*c->radius*c->radius;if(auto*b=std::get_if<Box>(&s))return std::max(0.f,b->width)*std::max(0.f,b->height);if(auto*p=std::get_if<Polygon>(&s)){float a=0;for(size_t i=0;i<p->vertices.size();++i)a+=cross(p->vertices[i],p->vertices[(i+1)%p->vertices.size()]);return std::abs(a)*.5f;}return 0;}
float inertiaAtOrigin(const Shape& s,float mass){if(auto*c=std::get_if<Circle>(&s))return .5f*mass*c->radius*c->radius;if(auto*b=std::get_if<Box>(&s))return mass*(b->width*b->width+b->height*b->height)/12.f;if(auto*p=std::get_if<Polygon>(&s)){float sum=0;for(size_t i=0;i<p->vertices.size();++i){Vec2 a=p->vertices[i],b=p->vertices[(i+1)%p->vertices.size()];sum+=cross(a,b)*(dot(a,a)+dot(a,b)+dot(b,b));}float ar=areaOf(s);return ar>kEpsilon?std::abs(sum)/12.f*(mass/ar):0;}return 0;}

} // namespace physics2d::detail
