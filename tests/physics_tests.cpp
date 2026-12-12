#include "physics2d/Physics.hpp"

#include <cmath>
#include <iostream>
#include <string>

using namespace physics2d;
namespace {
int failed = 0;
void check(bool ok, const char* expression, int line) {
    if (!ok) { ++failed; std::cerr << "FAIL line " << line << ": " << expression << '\n'; }
}
#define CHECK(expr) check(static_cast<bool>(expr), #expr, __LINE__)
bool close(float a, float b, float tolerance = .025f) { return std::abs(a-b) <= tolerance; }
World quietWorld() { WorldSettings s; s.gravity={0,0}; s.sleepTime=1000; return World(s); }
BodyId circle(World& w, Vec2 p, float r=1.f, BodyType type=BodyType::Dynamic) {
    BodyDef d; d.type=type; d.position=p; BodyId id=w.createBody(d); CHECK(w.addCircle(id,r)); return id;
}
void mathTests() {
    Vec2 a{3,4}, b{1,-2}; CHECK(a+b==Vec2(4,2)); CHECK(a-b==Vec2(2,6));
    CHECK(close(dot(a,b),-5)); CHECK(close(cross(a,b),-10)); CHECK(close(a.length(),5));
    CHECK(a.normalized().length()>.999f); CHECK(Vec2{}.normalized()==Vec2{});
    Vec2 q=rotate({1,0},radians(90)); CHECK(close(q.x,0)); CHECK(close(q.y,1));
    CHECK(close((Vec2{0,1}).angle(),radians(90)));CHECK(close(angleBetween({1,0},{0,1}),radians(90)));
    CHECK(close(lerp(2.f,6.f,.25f),3.f));CHECK(sign(-2.f)==-1&&sign(0.f)==0&&sign(2.f)==1);
    CHECK(project({3,4},{0,2})==Vec2(0,4)); CHECK(reflect({1,-1},{0,1})==Vec2(1,1));
    Transform t{{10,5},radians(90)}; Vec2 world=t.pointToWorld({2,0}); CHECK(close(world.x,10)&&close(world.y,7));
    Vec2 local=t.pointToLocal(world); CHECK(close(local.x,2)&&close(local.y,0));
    AABB x{{0,0},{2,2}}, y{{2,1},{4,3}}; CHECK(x.overlaps(y)); CHECK(x.contains({2,2}));
    CHECK(close(AABB::united(x,y).area(),12)); CHECK(!x.expanded(-1.1f).contains({0,0}));
}
void broadPhaseTests() {
    std::vector<AABB> bounds;
    std::uint32_t state = 0xC0FFEEu;
    auto next = [&]() { state = state * 1664525u + 1013904223u; return static_cast<float>((state >> 8) & 0xffffu) / 65535.f; };
    for (int i = 0; i < 160; ++i) {
        const float x = next() * 40.f - 20.f, y = next() * 40.f - 20.f;
        const float w = next() * 4.f + .05f, h = next() * 4.f + .05f;
        bounds.push_back({{x,y},{x+w,y+h}});
    }
    CHECK(sweepAndPruneAabbPairs(bounds) == bruteForceAabbPairs(bounds));
}
void bodyTests() {
    World w=quietWorld(); BodyId id=circle(w,{0,0},1); Body* b=w.body(id); CHECK(b&&close(b->mass(),kPi));
    b->applyForce({b->mass()*10,0}); w.stepFixed(); CHECK(b->velocity().x>0.1f);
    b->setVelocity({0,0}); b->applyImpulse({b->mass()*2,0}); CHECK(close(b->velocity().x,2));
    b->applyForce({0,4},{1,0}); CHECK(b->inverseInertia()>0);w.stepFixed();CHECK(b->angularVelocity()>0);
    BodyDef fixed;fixed.type=BodyType::Static;fixed.position={50,60};BodyId fixedId=w.createBody(fixed);w.addBox(fixedId,4,8);
    w.body(fixedId)->applyForce({100,100});w.stepFixed();CHECK(w.body(fixedId)->position()==Vec2(50,60));
    BodyDef kin;kin.type=BodyType::Kinematic;kin.position={0,0};kin.velocity={3,0};BodyId kid=w.createBody(kin);w.addBox(kid,1,1);w.stepFixed();CHECK(w.body(kid)->position().x>0);
    CHECK(w.destroyBody(fixedId));CHECK(w.body(fixedId)==nullptr);CHECK(!w.destroyBody(fixedId));

    BodyId compound=w.createBody();ColliderDef offset;offset.localTransform.position={1.5f,0};
    CHECK(w.addCircle(compound,1));CHECK(w.addBox(compound,1,2,offset));
    CHECK(w.body(compound)->colliders().size()==2);CHECK(w.body(compound)->mass()>kPi);
    CHECK(w.destroyCollider(compound,1));CHECK(w.body(compound)->colliders().size()==1);

    BodyDef locked;locked.fixedRotation=true;BodyId lockedId=w.createBody(locked);w.addCircle(lockedId,1);
    w.body(lockedId)->applyImpulseLocal({0,10},{1,0});CHECK(close(w.body(lockedId)->angularVelocity(),0));
    BodyDef damped;damped.position={100,0};damped.linearDamping=2;damped.velocity={10,0};BodyId dampedId=w.createBody(damped);w.addCircle(dampedId,.2f);w.step(1.f);CHECK(w.body(dampedId)->velocity().x<10);

    World push=quietWorld();BodyDef movingKinematic;movingKinematic.type=BodyType::Kinematic;movingKinematic.position={-2,0};movingKinematic.velocity={60,0};BodyId kinematicId=push.createBody(movingKinematic);push.addBox(kinematicId,1,1);BodyId pushed=circle(push,{0,0},.5f);push.stepFixed();CHECK(push.body(pushed)->velocity().x>0);
}
void collisionTests() {
    World w=quietWorld(); BodyId left=circle(w,{0,0}); BodyId right=circle(w,{1.5f,0});
    w.body(left)->setVelocity({1,0});w.body(right)->setVelocity({-1,0});w.stepFixed();
    CHECK(w.body(left)->velocity().x <= w.body(right)->velocity().x + .01f);
    CHECK(w.body(right)->position().x-w.body(left)->position().x>1.45f);

    World floor=quietWorld();BodyDef edgeDef;edgeDef.type=BodyType::Static;BodyId edge=floor.createBody(edgeDef);floor.addSegment(edge,{-20,0},{20,0});BodyId ball=circle(floor,{0,-5},1);
    floor.setGravity({0,30});for(int i=0;i<180;++i)floor.stepFixed();CHECK(std::abs(floor.body(ball)->position().y+1)<.08f);

    World polygons=quietWorld();BodyId p1=polygons.createBody();polygons.addBox(p1,2,2);BodyDef pd;pd.position={1.4f,0};BodyId p2=polygons.createBody(pd);polygons.addBox(p2,2,2);polygons.stepFixed();
    CHECK(polygons.body(p1)->position().x<0);CHECK(polygons.body(p2)->position().x>1.4f);

    World mixed=quietWorld();BodyDef box;box.type=BodyType::Static;box.rotation=radians(25);BodyId bx=mixed.createBody(box);mixed.addBox(bx,4,.4f);BodyId round=mixed.createBody(BodyDef{});mixed.body(round)->setTransform({0,-.2f},0);mixed.addCircle(round,.5f);mixed.stepFixed();CHECK(mixed.body(round)->position().length()>.05f);
    CHECK(!mixed.addPolygon(bx,{{0,0},{1,1},{0,1},{1,0}}));
}
void materialsAndAdvancedContacts() {
    World bounce = quietWorld();
    BodyDef wallDef; wallDef.type = BodyType::Static;
    BodyId wall = bounce.createBody(wallDef);
    ColliderDef elastic; elastic.material.restitution = 1.f;
    bounce.addCircle(wall, 1.f, elastic);
    BodyDef moving; moving.position = {-3.f, 0.f}; moving.velocity = {10.f, 0.f};
    BodyId ball = bounce.createBody(moving); bounce.addCircle(ball, 1.f, elastic);
    for (int i = 0; i < 20; ++i) bounce.stepFixed();
    CHECK(bounce.body(ball)->velocity().x < -1.f);

    World friction; WorldSettings fs; fs.gravity={0,30}; fs.sleepTime=1000; friction=World(fs);
    BodyDef floorDef; floorDef.type=BodyType::Static; BodyId floor=friction.createBody(floorDef);
    friction.addSegment(floor,{-20,0},{20,0}); BodyDef sliding; sliding.position={0,-1}; sliding.velocity={8,0};
    BodyId slider=friction.createBody(sliding); friction.addCircle(slider,1);
    for(int i=0;i<120;++i)friction.stepFixed();
    CHECK(std::abs(friction.body(slider)->velocity().x)<8.f);
    CHECK(std::abs(friction.body(slider)->angularVelocity())>0.01f);

    World edgePoly=quietWorld();BodyDef edge;edge.type=BodyType::Static;BodyId ground=edgePoly.createBody(edge);edgePoly.addSegment(ground,{-10,0},{10,0});BodyDef box;box.position={0,-.3f};BodyId boxId=edgePoly.createBody(box);edgePoly.addBox(boxId,2,1);for(int i=0;i<5;++i)edgePoly.stepFixed();CHECK(edgePoly.body(boxId)->position().y<-.45f);

    World stack;WorldSettings stackSettings;stackSettings.gravity={0,30};stackSettings.sleepTime=1000;stack=World(stackSettings);
    BodyDef base;base.type=BodyType::Static;BodyId baseId=stack.createBody(base);stack.addSegment(baseId,{-20,0},{20,0});
    BodyDef lower;lower.position={0,-1};BodyId lowerId=stack.createBody(lower);stack.addBox(lowerId,2,2);
    BodyDef upper;upper.position={0,-3};BodyId upperId=stack.createBody(upper);stack.addBox(upperId,2,2);
    for(int i=0;i<600;++i)stack.stepFixed();
    CHECK(std::isfinite(stack.body(lowerId)->position().y)&&stack.body(lowerId)->position().y<-.8f);
    CHECK(std::isfinite(stack.body(upperId)->position().y)&&stack.body(upperId)->position().y<-2.5f);
}
void worldAndQueryTests() {
    World w=quietWorld();BodyId a=circle(w,{0,0});BodyDef filteredBody;filteredBody.position={1.5f,0};BodyId b=w.createBody(filteredBody);ColliderDef filtered;filtered.filter.maskBits=0;w.addCircle(b,1,filtered);
    CHECK(w.queryAABB({{-.4f,-.4f},{.4f,.4f}}).size()==1);
    CHECK(w.queryPoint({-.9f,0}).size()==1);CHECK(w.queryPoint({.9f,.9f}).empty());
    CHECK(w.overlapCircle({0,0},.1f).size()==1);CHECK(w.overlapCircle({20,20},1).empty());
    auto hit=w.raycast({-4,0},{10,0});CHECK(hit.has_value());CHECK(hit->body==a);CHECK(close(hit->fraction,.3f));
    World edgeRay=quietWorld();BodyDef edgeDef;edgeDef.type=BodyType::Static;BodyId segment=edgeRay.createBody(edgeDef);edgeRay.addSegment(segment,{-2,1},{2,1});auto segmentHit=edgeRay.raycast({0,0},{0,2});CHECK(segmentHit.has_value()&&segmentHit->body==segment);CHECK(segmentHit&&close(segmentHit->fraction,.5f));
    w.stepFixed();
    CHECK(w.contactEvents().empty());

    World sensor=quietWorld();BodyDef staticSensor;staticSensor.type=BodyType::Static;BodyId s=sensor.createBody(staticSensor);ColliderDef sensorDef;sensorDef.sensor=true;sensor.addCircle(s,2,sensorDef);
    BodyId mover=circle(sensor,{-4,0},.5f);sensor.body(mover)->setVelocity({60,0});
    sensor.step(1.f/30.f);CHECK(!sensor.contactEvents().empty());
    if(!sensor.contactEvents().empty())CHECK(sensor.contactEvents().front().type==ContactEventType::Begin);
    bool sawEnd=false;for(int i=0;i<20;++i){sensor.stepFixed();for(const auto& event:sensor.contactEvents())if(event.type==ContactEventType::End)sawEnd=true;}CHECK(sawEnd);

    World joint=quietWorld();BodyDef d;BodyId j1=joint.createBody(d);joint.addCircle(j1,.5f);d.position={5,0};BodyId j2=joint.createBody(d);joint.addCircle(j2,.5f);DistanceJointDef jd;jd.bodyA=j1;jd.bodyB=j2;jd.length=2;CHECK(joint.createDistanceJoint(jd)!=0);for(int i=0;i<120;++i)joint.stepFixed();CHECK(distance(joint.body(j1)->position(),joint.body(j2)->position())<2.2f);

    World spring=quietWorld();BodyDef anchor;anchor.type=BodyType::Static;BodyId anchorId=spring.createBody(anchor);BodyId springBody=circle(spring,{4,0},.25f);DistanceJointDef springDef;springDef.bodyA=anchorId;springDef.bodyB=springBody;springDef.length=1;springDef.stiffness=40;springDef.damping=8;CHECK(spring.createDistanceJoint(springDef)!=0);for(int i=0;i<240;++i)spring.stepFixed();CHECK(distance(spring.body(anchorId)->position(),spring.body(springBody)->position())<2.5f);

    World pivot=quietWorld();BodyDef fixedAnchor;fixedAnchor.type=BodyType::Static;BodyId pivotA=pivot.createBody(fixedAnchor);BodyDef movingArm;movingArm.position={2,0};movingArm.velocity={1,0};BodyId pivotB=pivot.createBody(movingArm);pivot.addCircle(pivotB,.25f);RevoluteJointDef revolute;revolute.bodyA=pivotA;revolute.bodyB=pivotB;revolute.localAnchorA={2,0};CHECK(pivot.createRevoluteJoint(revolute)!=0);for(int i=0;i<60;++i)pivot.stepFixed();CHECK(distance(pivot.body(pivotA)->transform().pointToWorld(revolute.localAnchorA),pivot.body(pivotB)->transform().pointToWorld(revolute.localAnchorB))<.1f);

    World ccd=quietWorld();BodyDef vertical;vertical.type=BodyType::Static;BodyId barrier=ccd.createBody(vertical);ccd.addSegment(barrier,{0,-5},{0,5});BodyDef fast;fast.position={-.25f,0};fast.velocity={30,0};fast.bullet=true;BodyId projectile=ccd.createBody(fast);ccd.addCircle(projectile,.05f);ccd.stepFixed();CHECK(ccd.body(projectile)->position().x<0.f);
}
void editorMutationApiTests() {
    World world = quietWorld();
    BodyDef definition; definition.position = {3.f, 4.f};
    const BodyId id = world.createBody(definition);
    CHECK(id != kInvalidBodyId);
    CHECK(world.addCircle(id, 2.f));
    CHECK(world.bodyCount() == 1 && world.bodyIds().front() == id);

    CHECK(world.setTransform(id, {8.f, -3.f}, radians(30.f)));
    CHECK(world.body(id)->position() == Vec2(8.f, -3.f));
    CHECK(close(world.body(id)->rotation(), radians(30.f)));
    CHECK(world.setBodyMass(id, 25.f)); CHECK(close(world.body(id)->mass(), 25.f));
    CHECK(world.setBodyMass(id, 0.f)); CHECK(close(world.body(id)->mass(), 4.f * kPi));
    CHECK(world.setBodyDamping(id, 0.4f, 0.7f));
    CHECK(close(world.body(id)->linearDamping(), 0.4f) && close(world.body(id)->angularDamping(), 0.7f));
    CHECK(world.setGravityScale(id, -0.5f)); CHECK(close(world.body(id)->gravityScale(), -0.5f));

    CHECK(world.setFixedRotation(id, true)); CHECK(close(world.body(id)->inverseInertia(), 0.f));
    CHECK(world.setFixedRotation(id, false)); CHECK(world.body(id)->inverseInertia() > 0.f);
    CHECK(world.setBullet(id, true)); CHECK(world.body(id)->bullet());
    ColliderDef collider = world.body(id)->colliders().front();
    collider.shape = Circle{3.f}; collider.sensor = true; collider.material.restitution = 0.8f;
    CHECK(world.updateCollider(id, 0, collider));
    CHECK(std::get<Circle>(world.body(id)->colliders().front().shape).radius == 3.f);
    CHECK(world.body(id)->colliders().front().sensor);
    CHECK(close(world.body(id)->colliders().front().material.restitution, 0.8f));

    CHECK(world.setBodyType(id, BodyType::Kinematic)); CHECK(close(world.body(id)->mass(), 0.f));
    world.body(id)->setVelocity({5.f, 0.f}); world.stepFixed(); CHECK(world.body(id)->position().x > 8.f);
    CHECK(world.setBodyType(id, BodyType::Dynamic)); CHECK(world.body(id)->mass() > 0.f);
    world.body(id)->setVelocity({}); world.body(id)->applyImpulse({world.body(id)->mass(), 0.f});
    CHECK(close(world.body(id)->velocity().x, 1.f));
    world.body(id)->setVelocity({}); world.body(id)->applyForce({world.body(id)->mass() * 120.f, 0.f});
    world.stepFixed(); CHECK(world.body(id)->velocity().x > 0.9f);

    CHECK(world.setBodyEnabled(id, false)); CHECK(!world.body(id)->enabled());
    CHECK(world.queryPoint(world.body(id)->position()).empty());
    CHECK(world.setBodyEnabled(id, true)); CHECK(world.body(id)->enabled());
    CHECK(!world.queryPoint(world.body(id)->position()).empty());
    CHECK(!world.setBodyMass(999999u, 1.f));
    CHECK(!world.setBodyDamping(id, -1.f, 0.f));

    world.clear(); CHECK(world.bodyCount() == 0); CHECK(world.debugContacts().empty());
    const BodyId afterClear = world.createBody(); CHECK(afterClear != id);

    World longStep = quietWorld();
    WorldSettings settings = longStep.settings(); settings.fixedTimeStep = 0.5f;
    CHECK(longStep.setSettings(settings)); CHECK(close(longStep.settings().maxFrameTime, 0.5f));
    BodyDef runner; runner.velocity = {1.f, 0.f}; const BodyId runnerId = longStep.createBody(runner);
    longStep.step(0.5f); CHECK(close(longStep.body(runnerId)->position().x, 0.5f));
}

void timingAndSleepTests() {
    World a=quietWorld(),b=quietWorld();BodyId x=circle(a,{0,0}),y=circle(b,{0,0});a.body(x)->setVelocity({3,0});b.body(y)->setVelocity({3,0});a.step(1.f/30.f);b.stepFixed();b.stepFixed();CHECK(close(a.body(x)->position().x,b.body(y)->position().x));
    WorldSettings s;s.gravity={0,0};s.sleepTime=.08f;World sleeper(s);BodyId id=circle(sleeper,{0,0});for(int i=0;i<20;++i)sleeper.stepFixed();CHECK(!sleeper.body(id)->awake());sleeper.body(id)->applyImpulse({1,0});CHECK(sleeper.body(id)->awake());
}
void continuousCollisionTests() {
    WorldSettings settings; settings.gravity={0,0}; settings.fixedTimeStep=.05f; settings.maxSubSteps=1;
    {
        World world(settings); BodyDef wall; wall.type=BodyType::Static; BodyId wallId=world.createBody(wall);
        world.addSegment(wallId,{0,-4},{0,4}); BodyDef fast; fast.position={-3,0}; fast.velocity={500,0}; fast.bullet=true;
        BodyId shot=world.createBody(fast); world.addCircle(shot,.025f); world.stepFixed();
        CHECK(world.body(shot)->position().x<0.f); CHECK(world.body(shot)->velocity().x<1.f);
    }
    {
        World world(settings); BodyDef wall; wall.type=BodyType::Static;
        BodyId wallId=world.createBody(wall); world.addBox(wallId,8,.025f);
        BodyDef fast; fast.position={-5,-2}; fast.velocity={600,240}; fast.bullet=true;
        BodyId shot=world.createBody(fast); world.addCircle(shot,.04f); world.stepFixed();
        CHECK(world.body(shot)->velocity().length()<650.f);
        CHECK(world.body(shot)->position().y<2.f);
    }
    {
        World world(settings); BodyDef target; target.position={1,0}; target.velocity={-20,0};
        BodyId targetId=world.createBody(target); world.addCircle(targetId,.2f);
        BodyDef fast; fast.position={-3,0}; fast.velocity={100,0}; fast.bullet=true;
        BodyId shot=world.createBody(fast); world.addCircle(shot,.1f); world.stepFixed();
        CHECK(world.body(targetId)->velocity().x>-20.f); CHECK(world.body(shot)->velocity().x<100.f);
    }
}
void sidedSegmentTests() {
    WorldSettings settings; settings.gravity={0,0}; settings.fixedTimeStep=.05f; settings.maxSubSteps=1;
    BodyDef edge; edge.type=BodyType::Static;
    World fromFront(settings); BodyId edgeId=fromFront.createBody(edge);
    fromFront.addSegment(edgeId,{-5,0},{5,0},{},SegmentSidedness::FrontFace);
    BodyDef frontShot; frontShot.position={0,-1}; frontShot.velocity={0,30}; frontShot.bullet=true;
    BodyId ball=fromFront.createBody(frontShot); fromFront.addCircle(ball,.25f); fromFront.stepFixed();
    CHECK(fromFront.body(ball)->position().y<0.f); CHECK(fromFront.body(ball)->velocity().y<=0.f);

    World fromBack(settings); edgeId=fromBack.createBody(edge);
    fromBack.addSegment(edgeId,{-5,0},{5,0},{},SegmentSidedness::FrontFace);
    BodyDef backShot; backShot.position={0,1}; backShot.velocity={0,-30}; backShot.bullet=true;
    BodyId back=fromBack.createBody(backShot); fromBack.addCircle(back,.25f); fromBack.stepFixed();
    CHECK(fromBack.body(back)->position().y<0.f); CHECK(fromBack.body(back)->velocity().y<0.f);
}
}
int main() {
    mathTests(); broadPhaseTests(); bodyTests(); collisionTests(); materialsAndAdvancedContacts(); worldAndQueryTests(); editorMutationApiTests(); timingAndSleepTests();
    continuousCollisionTests(); sidedSegmentTests();
    if (failed) { std::cerr << failed << " test(s) failed\n"; return 1; }
    std::cout << "All physics tests passed.\n"; return 0;
}
