#pragma once

#include <cstdint>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <variant>
#include <vector>

namespace physics2d {

constexpr float kEpsilon = 1.0e-6f;
constexpr float kPi = 3.14159265358979323846f;

struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
    constexpr Vec2() = default;
    constexpr Vec2(float xValue, float yValue) : x(xValue), y(yValue) {}
    constexpr Vec2 operator+() const { return *this; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
    constexpr Vec2 operator+(Vec2 r) const { return {x + r.x, y + r.y}; }
    constexpr Vec2 operator-(Vec2 r) const { return {x - r.x, y - r.y}; }
    constexpr Vec2 operator*(float s) const { return {x * s, y * s}; }
    constexpr Vec2 operator/(float s) const { return s == 0 ? Vec2{} : Vec2{x / s, y / s}; }
    Vec2& operator+=(Vec2 r) { x += r.x; y += r.y; return *this; }
    Vec2& operator-=(Vec2 r) { x -= r.x; y -= r.y; return *this; }
    Vec2& operator*=(float s) { x *= s; y *= s; return *this; }
    Vec2& operator/=(float s) { if (s != 0) { x /= s; y /= s; } return *this; }
    constexpr bool operator==(Vec2 r) const { return x == r.x && y == r.y; }
    constexpr bool operator!=(Vec2 r) const { return !(*this == r); }
    float lengthSquared() const { return x * x + y * y; }
    float length() const;
    Vec2 normalized() const;
    float angle() const;
    Vec2 perpendicular() const { return {-y, x}; }
};
constexpr Vec2 operator*(float s, Vec2 v) { return v * s; }
float dot(Vec2 a, Vec2 b);
float cross(Vec2 a, Vec2 b);
Vec2 cross(float angularVelocity, Vec2 radius);
Vec2 rotate(Vec2 v, float radians);
float distance(Vec2 a, Vec2 b);
float angleBetween(Vec2 a, Vec2 b);
Vec2 lerp(Vec2 a, Vec2 b, float t);
float lerp(float a, float b, float t);
Vec2 project(Vec2 v, Vec2 onto);
Vec2 reflect(Vec2 v, Vec2 normal);
float clamp(float value, float low, float high);
float min(float a, float b);
float max(float a, float b);
float sign(float value);
float radians(float degrees);
float degrees(float radiansValue);
bool nearlyEqual(float a, float b, float tolerance = 1.0e-5f);

struct Transform {
    Vec2 position{};
    float rotation = 0.0f;
    Vec2 pointToWorld(Vec2 local) const { return position + rotate(local, rotation); }
    Vec2 pointToLocal(Vec2 world) const { return rotate(world - position, -rotation); }
};

struct AABB {
    Vec2 min{};
    Vec2 max{};
    float width() const { return max.x - min.x; }
    float height() const { return max.y - min.y; }
    float area() const { return width() * height(); }
    float perimeter() const { return 2.0f * (width() + height()); }
    bool contains(Vec2 p) const;
    bool overlaps(const AABB& other) const;
    AABB expanded(float amount) const;
    AABB translated(Vec2 delta) const;
    static AABB united(const AABB& a, const AABB& b);
};
using AabbPair = std::pair<std::size_t, std::size_t>;
std::vector<AabbPair> bruteForceAabbPairs(const std::vector<AABB>& bounds);
std::vector<AabbPair> sweepAndPruneAabbPairs(const std::vector<AABB>& bounds);

enum class BodyType { Static, Dynamic, Kinematic };
enum class SegmentSidedness { TwoSided, FrontFace };

struct Circle { float radius = 0.5f; };
struct Box { float width = 1.0f; float height = 1.0f; };
struct Polygon { std::vector<Vec2> vertices; };
struct Segment { Vec2 a{}; Vec2 b{}; SegmentSidedness sidedness = SegmentSidedness::TwoSided; };
using Shape = std::variant<Circle, Box, Polygon, Segment>;

struct Material {
    float density = 1.0f;
    float restitution = 0.0f;
    float friction = 0.5f;
    float staticFriction = 0.6f;
};
struct CollisionFilter {
    std::uint32_t categoryBits = 0x0001;
    std::uint32_t maskBits = 0xFFFFFFFF;
    std::int16_t groupIndex = 0;
};
struct ColliderDef {
    Shape shape = Circle{};
    Transform localTransform{};
    Material material{};
    CollisionFilter filter{};
    bool sensor = false;
    bool enabled = true;
};
using BodyId = std::uint32_t;
constexpr BodyId kInvalidBodyId = 0;

struct BodyDef {
    BodyType type = BodyType::Dynamic;
    Vec2 position{};
    float rotation = 0.0f;
    Vec2 velocity{};
    float angularVelocity = 0.0f;
    float mass = 0.0f; // 0 derives mass and inertia from collider density.
    float linearDamping = 0.0f;
    float angularDamping = 0.0f;
    float gravityScale = 1.0f;
    bool fixedRotation = false;
    bool bullet = false;
    bool allowSleep = true;
    bool enabled = true;
    std::uint64_t userData = 0;
};

struct RaycastHit {
    BodyId body = kInvalidBodyId;
    std::size_t colliderIndex = 0;
    Vec2 point{};
    Vec2 normal{};
    float fraction = 0.0f;
};
enum class ContactEventType { Begin, End };
struct ContactEvent {
    ContactEventType type = ContactEventType::Begin;
    BodyId bodyA = kInvalidBodyId;
    BodyId bodyB = kInvalidBodyId;
    bool sensor = false;
};
struct DebugContact {
    BodyId bodyA = kInvalidBodyId;
    BodyId bodyB = kInvalidBodyId;
    Vec2 point{};
    Vec2 normal{};
    float penetration = 0.0f;
    bool sensor = false;
};
struct DebugJoint {
    BodyId bodyA = kInvalidBodyId;
    BodyId bodyB = kInvalidBodyId;
    Vec2 anchorA{};
    Vec2 anchorB{};
};

struct DistanceJointDef {
    BodyId bodyA = kInvalidBodyId;
    BodyId bodyB = kInvalidBodyId;
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    float length = -1.0f;
    float stiffness = 0.0f; // 0 means rigid distance constraint.
    float damping = 0.0f;
};
struct RevoluteJointDef {
    BodyId bodyA = kInvalidBodyId;
    BodyId bodyB = kInvalidBodyId;
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
};
using JointId = std::uint32_t;

class Body {
public:
    BodyId id() const { return id_; }
    BodyType type() const { return def_.type; }
    Vec2 position() const { return def_.position; }
    float rotation() const { return def_.rotation; }
    Vec2 velocity() const { return def_.velocity; }
    float angularVelocity() const { return def_.angularVelocity; }
    float mass() const { return mass_; }
    float inverseMass() const { return invMass_; }
    float inertia() const { return inertia_; }
    float inverseInertia() const { return invInertia_; }
    bool awake() const { return awake_; }
    bool enabled() const { return def_.enabled; }
    bool bullet() const { return def_.bullet; }
    bool fixedRotation() const { return def_.fixedRotation; }
    float linearDamping() const { return def_.linearDamping; }
    float angularDamping() const { return def_.angularDamping; }
    float gravityScale() const { return def_.gravityScale; }
    Vec2 accumulatedForce() const { return force_; }
    float accumulatedTorque() const { return torque_; }
    std::uint64_t userData() const { return def_.userData; }
    const std::vector<ColliderDef>& colliders() const { return colliders_; }
    Transform transform() const { return {def_.position, def_.rotation}; }
    void setTransform(Vec2 position, float rotation);
    void setVelocity(Vec2 velocity);
    void setAngularVelocity(float velocity);
    void applyForce(Vec2 force);
    void applyForce(Vec2 force, Vec2 worldPoint);
    void applyForceLocal(Vec2 force, Vec2 localPoint);
    void applyImpulse(Vec2 impulse);
    void applyImpulse(Vec2 impulse, Vec2 worldPoint);
    void applyImpulseLocal(Vec2 impulse, Vec2 localPoint);
    void applyTorque(float torque);
    void setAwake(bool awake);
private:
    friend class World;
    BodyId id_ = kInvalidBodyId;
    BodyDef def_{};
    std::vector<ColliderDef> colliders_;
    float mass_ = 1.0f, invMass_ = 1.0f, inertia_ = 1.0f, invInertia_ = 1.0f;
    Vec2 force_{};
    float torque_ = 0.0f;
    float sleepTime_ = 0.0f;
    bool awake_ = true;
};

struct WorldSettings {
    Vec2 gravity{0.0f, 9.8f};
    float fixedTimeStep = 1.0f / 60.0f;
    int velocityIterations = 8;
    int positionIterations = 3;
    int maxSubSteps = 8;
    float maxFrameTime = 0.25f;
    float sleepLinearThreshold = 0.05f;
    float sleepAngularThreshold = 0.05f;
    float sleepTime = 0.5f;
};

class World {
public:
    explicit World(WorldSettings settings = {});
    ~World();
    World(World&&) noexcept;
    World& operator=(World&&) noexcept;
    World(const World&) = delete;
    World& operator=(const World&) = delete;
    BodyId createBody(const BodyDef& definition = {});
    bool destroyBody(BodyId id);
    Body* body(BodyId id);
    const Body* body(BodyId id) const;
    bool addCollider(BodyId id, const ColliderDef& definition);
    bool addCircle(BodyId id, float radius, const ColliderDef& properties = {});
    bool addBox(BodyId id, float width, float height, const ColliderDef& properties = {});
    bool addPolygon(BodyId id, const std::vector<Vec2>& vertices, const ColliderDef& properties = {});
    bool addSegment(BodyId id, Vec2 a, Vec2 b, const ColliderDef& properties = {}, SegmentSidedness sidedness = SegmentSidedness::TwoSided);
    bool destroyCollider(BodyId id, std::size_t index);
    bool updateCollider(BodyId id, std::size_t index, const ColliderDef& definition);
    bool setTransform(BodyId id, Vec2 position, float rotation);
    bool setBodyType(BodyId id, BodyType type);
    bool setBodyMass(BodyId id, float mass);
    bool setBodyDamping(BodyId id, float linear, float angular);
    bool setGravityScale(BodyId id, float scale);
    bool setFixedRotation(BodyId id, bool fixed);
    bool setBullet(BodyId id, bool bullet);
    bool setBodyEnabled(BodyId id, bool enabled);
    void clear();
    JointId createDistanceJoint(const DistanceJointDef& definition);
    JointId createRevoluteJoint(const RevoluteJointDef& definition);
    bool destroyJoint(JointId id);
    void step(float frameTime);
    void stepFixed();
    void clearForces();
    std::vector<BodyId> queryAABB(const AABB& bounds) const;
    std::vector<BodyId> queryPoint(Vec2 point) const;
    std::vector<BodyId> overlapCircle(Vec2 center, float radius) const;
    std::optional<RaycastHit> raycast(Vec2 origin, Vec2 translation, float maxFraction = 1.0f) const;
    const std::vector<ContactEvent>& contactEvents() const { return events_; }
    const WorldSettings& settings() const { return settings_; }
    void setGravity(Vec2 gravity) { settings_.gravity = gravity; }
    bool setSettings(const WorldSettings& settings);
    std::size_t bodyCount() const { return bodies_.size(); }
    std::vector<BodyId> bodyIds() const;
    std::vector<DebugContact> debugContacts() const;
    std::vector<DebugJoint> debugJoints() const;
    float interpolationAlpha() const { return accumulator_ / settings_.fixedTimeStep; }
private:
    struct Joint;
    struct Contact;
    void singleStep(float dt);
    void applyJointForces();
    void integrateVelocities(float step);
    void advanceContinuousBodies(float step);
    std::vector<Contact> detectContacts() const;
    void warmStartContacts(std::vector<Contact>& current) const;
    void solveContacts(std::vector<Contact>& current);
    void solveJointPositions();
    void updateContactEvents(const std::vector<Contact>& previous);
    void updateSleeping(float dt);
    void updateMass(Body& body);
    Body* findBody(BodyId id);
    const Body* findBody(BodyId id) const;
    WorldSettings settings_;
    std::vector<std::unique_ptr<Body>> bodies_;
    std::vector<Joint> joints_;
    std::vector<Contact> contacts_;
    std::vector<ContactEvent> events_;
    BodyId nextBodyId_ = 1;
    JointId nextJointId_ = 1;
    float accumulator_ = 0.0f;
};

} // namespace physics2d
