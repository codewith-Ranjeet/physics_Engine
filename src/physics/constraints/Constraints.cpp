#include "../internal/PhysicsInternal.hpp"

#include <algorithm>

namespace physics2d {
using namespace detail;

JointId World::createDistanceJoint(const DistanceJointDef& d){if(!body(d.bodyA)||!body(d.bodyB)||d.bodyA==d.bodyB)return 0;Joint j{};j.id=nextJointId_++;j.distance=d;if(j.distance.length<0)j.distance.length=distance(body(d.bodyA)->transform().pointToWorld(d.localAnchorA),body(d.bodyB)->transform().pointToWorld(d.localAnchorB));joints_.push_back(j);return j.id;}
JointId World::createRevoluteJoint(const RevoluteJointDef& d){if(!body(d.bodyA)||!body(d.bodyB)||d.bodyA==d.bodyB)return 0;Joint j{};j.id=nextJointId_++;j.revolute=true;j.pivot=d;joints_.push_back(j);return j.id;}
bool World::destroyJoint(JointId id){auto n=joints_.size();joints_.erase(std::remove_if(joints_.begin(),joints_.end(),[&](const Joint& j){return j.id==id;}),joints_.end());return n!=joints_.size();}

void World::applyJointForces() {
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
}

void World::solveJointPositions() {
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

} // namespace physics2d
