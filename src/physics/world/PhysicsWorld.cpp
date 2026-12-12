#include "../internal/PhysicsInternal.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace physics2d {
using namespace detail;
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

} // namespace physics2d
