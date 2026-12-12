#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>

namespace physics2d::detail {
bool rayCircle(Vec2 o,Vec2 d,const WCircle& c,float maxf,float& f,Vec2& n){Vec2 m=o-c.center;float aa=dot(d,d);if(aa<kEpsilon)return false;float b=dot(m,d),cc=dot(m,m)-c.radius*c.radius;if(cc>0&&b>0)return false;float disc=b*b-aa*cc;if(disc<0)return false;f=std::max(0.f,(-b-std::sqrt(disc))/aa);if(f>maxf)return false;n=(o+d*f-c.center).normalized();return true;}
bool rayPolygon(Vec2 o,Vec2 d,const WPolygon& p,float maxf,float& f,Vec2& n){bool hit=false;float best=maxf;for(size_t i=0;i<p.vertices.size();++i){Vec2 a=p.vertices[i],e=p.vertices[(i+1)%p.vertices.size()]-a;float den=cross(d,e);if(std::abs(den)<kEpsilon)continue;float t=cross(a-o,e)/den,u=cross(a-o,d)/den;if(t>=0&&t<=best&&u>=0&&u<=1){best=t;n=e.perpendicular().normalized();if(dot(n,d)>0)n=-n;hit=true;}}if(hit)f=best;return hit;}
bool raySegment(Vec2 o,Vec2 d,const WSegment& e,float maxf,float& f,Vec2& n){Vec2 edge=e.b-e.a;float den=cross(d,edge);if(std::abs(den)<kEpsilon)return false;float t=cross(e.a-o,edge)/den,u=cross(e.a-o,d)/den;if(t<0||t>maxf||u<0||u>1)return false;f=t;n=edge.perpendicular().normalized();if(dot(n,d)>0)n=-n;return true;}

} // namespace physics2d::detail
