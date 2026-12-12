#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <memory>

namespace physics2d {
using namespace detail;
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

} // namespace physics2d
