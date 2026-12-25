// SPDX-License-Identifier: MIT OR Apache-2.0
<*
 Fluxion Physics 3D for C3: rigid bodies in space, through the Zig library's
 C API (../fluxion_physics3d.h). Link the static library (`zig build native`
 -> zig-out/lib/fluxion_physics3d_static.lib or libfluxion_physics3d_static.a)
 or the shared one.

 ```c3
 import fluxion::physics3d;

 physics3d::World world = physics3d::create()!;
 defer world.destroy();
 physics3d::BodyDef ground = physics3d::body_def();
 ground.type = physics3d::STATIC;
 world.add_shape(world.add_body(ground)!, physics3d::shape_def(physics3d::box({ 10, 0.5, 10 })))!;
 physics3d::BodyDef ball = physics3d::body_def();
 ball.position = { 0, 5, 0 };
 physics3d::Body b = world.add_body(ball)!;
 world.add_shape(b, physics3d::shape_def(physics3d::sphere(0.5)))!;
 for (int i = 0; i < 60; i++) world.step(1.0f / 60)!;
 ```

 Metres, kilograms and seconds; gravity pulls towards -y.
*>
module fluxion::physics3d;

// ------------------------------------------------------------------- C ABI

const uint ABI_VERSION = 1;

<* index in the low 32 bits, generation in the high; 0 is none. *>
alias Body = ulong;
alias Shape = ulong;
alias Joint = ulong;
const ulong NONE = 0;

constset Status : inline CInt
{
	OK = 0, OUT_OF_MEMORY, NO_SUCH_BODY, SAME_BODY, MESH_ON_MOVING_BODY, FLAT_HULL, BAD_MESH,
}

excuse OUT_OF_MEMORY, NO_SUCH_BODY, SAME_BODY, MESH_ON_MOVING_BODY, FLAT_HULL, BAD_MESH, ABI_MISMATCH;

<* The fault for a status that is not OK. *>
fn fault status_fault(Status status)
{
	switch (status)
	{
		case Status.OUT_OF_MEMORY: return OUT_OF_MEMORY;
		case Status.NO_SUCH_BODY: return NO_SUCH_BODY;
		case Status.SAME_BODY: return SAME_BODY;
		case Status.MESH_ON_MOVING_BODY: return MESH_ON_MOVING_BODY;
		case Status.FLAT_HULL: return FLAT_HULL;
		default: return BAD_MESH;
	}
}

fn void? check(Status status)
{
	if (status != Status.OK) return status_fault(status)~;
}

struct Vec3 { float x, y, z; }
struct Quat { float x, y, z, w; }
struct Transform { Vec3 position; Quat rotation; }
struct Aabb { Vec3 min, max; }

const Quat IDENTITY = { 0, 0, 0, 1 };

typedef World = void*;
typedef Hull = void*;
typedef Mesh = void*;

const CInt SPHERE = 0;
const CInt BOX = 1;
const CInt CAPSULE = 2;
const CInt CYLINDER = 3;
const CInt HULL = 4;
const CInt MESH = 5;

struct Round { float half_height, radius; }

struct Geometry
{
	CInt type;
	union
	{
		float radius;
		Vec3 half;
		Round round;
		Hull hull;
		Mesh mesh;
	}
}

const CInt FILTER_BOTH = 0;
const CInt FILTER_EITHER = 1;

const CInt MIX_GEOMETRIC_MEAN = 0;
const CInt MIX_AVERAGE = 1;
const CInt MIX_MINIMUM = 2;
const CInt MIX_MAXIMUM = 3;
const CInt MIX_MULTIPLY = 4;
const CInt MIX_SUM_CLAMPED = 5;

struct Settings
{
	Vec3 gravity;
	uint substeps;
	float linear_slop, speculative_distance, aabb_margin;
	float contact_hertz, contact_damping_ratio, joint_hertz, joint_damping_ratio;
	float max_limit_turn, max_push_speed, restitution_threshold, max_speed;
	float sleep_threshold, angular_sleep_threshold, time_to_sleep;
	bool enable_sleep;
	CInt filter_rule, friction_mix, restitution_mix;
}

const CInt STATIC = 0;
const CInt KINEMATIC = 1;
const CInt DYNAMIC = 2;

struct BodyDef
{
	CInt type;
	Vec3 position;
	Quat rotation;
	Vec3 linear_velocity, angular_velocity;
	float linear_damping, angular_damping, gravity_scale;
	bool lock_rotation, allow_sleep;
	ulong user_data;
}

struct BodyState
{
	Transform transform;
	Vec3 center, local_center;
	Vec3 linear_velocity, angular_velocity;
	float mass, inv_mass;
	CInt type;
	uint shape_count;
	bool awake;
	ulong user_data;
}

struct Material { float friction, restitution, density; }
struct Filter { uint layer, mask; }

struct ShapeDef
{
	Geometry geometry;
	Transform offset;
	Material material;
	Filter filter;
	bool sensor;
	ulong user_data;
}

const CInt BALL = 0;
const CInt HINGE = 1;

struct Range { float lower, upper; }

struct JointDef
{
	Body body_a, body_b;
	Transform frame_a, frame_b;
	CInt kind;
	bool limit_swing, limit_twist, collide;
	float swing;
	Range twist;
}

struct ContactEvent { Shape shape_a, shape_b; Body body_a, body_b; bool sensor; }
struct QueryFilter { uint mask; bool sensors; float margin; Body ignore; }
struct RayHit { Shape shape; Body body; Vec3 point, normal; float fraction; }
struct ShapeHit { Shape shape; Body body; Vec3 point, normal; float fraction; bool initially_overlapping; }
struct Penetration { Shape shape; Body body; Vec3 normal, point; float depth; }

extern fn uint abi_version() @cname("fx_physics3d_abi_version");
extern fn Status fx_physics3d_hull_create(Vec3* points, usz count, Hull* out);
extern fn Status fx_physics3d_mesh_create(Vec3* vertices, usz vertex_count, uint* indices, usz index_count, Mesh* out);
extern fn void fx_physics3d_settings_init(Settings* settings);
extern fn Status fx_physics3d_world_create(Settings* settings, World* out);
extern fn Status fx_physics3d_world_step(World w, float dt);
extern fn void fx_physics3d_body_def_init(BodyDef* def);
extern fn Status fx_physics3d_body_create(World w, BodyDef* def, Body* out);
extern fn bool fx_physics3d_body_get(World w, Body body, BodyState* out);
extern fn usz fx_physics3d_body_transforms(World w, Body* bodies, usz count, Transform* out);
extern fn Status fx_physics3d_collision_exception_add(World w, Body a, Body b);
extern fn void fx_physics3d_shape_def_init(ShapeDef* def, Geometry geometry);
extern fn Status fx_physics3d_shape_add(World w, Body body, ShapeDef* def, Shape* out);
extern fn bool fx_physics3d_shape_get(World w, Shape shape, ShapeDef* def, Body* body, Transform* placed);
extern fn void fx_physics3d_joint_def_init(JointDef* def, Body a, Body b);
extern fn void fx_physics3d_frames_at(Transform a, Transform b, Transform at, Transform* frame_a, Transform* frame_b);
extern fn Status fx_physics3d_joint_create(World w, JointDef* def, Joint* out);
extern fn ContactEvent* fx_physics3d_begin_events(World w, usz* count);
extern fn ContactEvent* fx_physics3d_end_events(World w, usz* count);
extern fn void fx_physics3d_query_filter_init(QueryFilter* filter);
extern fn bool fx_physics3d_cast_ray(World w, Vec3 origin, Vec3 translation, QueryFilter* filter, RayHit* out);
extern fn usz fx_physics3d_cast_ray_all(World w, Vec3 origin, Vec3 translation, QueryFilter* filter, RayHit* out, usz capacity);
extern fn bool fx_physics3d_cast_shape(World w, Geometry* g, Transform xf, Vec3 translation, QueryFilter* filter, ShapeHit* out);
extern fn usz fx_physics3d_overlap_shape(World w, Geometry* g, Transform xf, QueryFilter* filter, Shape* out, usz capacity);
extern fn usz fx_physics3d_penetrations(World w, Geometry* g, Transform xf, QueryFilter* filter, Penetration* out, usz capacity);
extern fn usz fx_physics3d_overlap_point(World w, Vec3 point, QueryFilter* filter, Shape* out, usz capacity);
extern fn usz fx_physics3d_overlap_aabb(World w, Aabb box, QueryFilter* filter, Shape* out, usz capacity);
extern fn usz fx_physics3d_body_shapes(World w, Body body, Shape* out, usz capacity);

// ------------------------------------------------------------------- Shapes

fn Geometry sphere(float radius) => { .type = SPHERE, .radius = radius };
<* Half its size each way. *>
fn Geometry box(Vec3 half) => { .type = BOX, .half = half };
<* Every point within the radius of the segment from -half_height to half_height along y. *>
fn Geometry capsule(float half_height, float radius) => { .type = CAPSULE, .round = { half_height, radius } };
fn Geometry cylinder(float half_height, float radius) => { .type = CYLINDER, .round = { half_height, radius } };
fn Geometry Hull.geometry(self) => { .type = HULL, .hull = self };
fn Geometry Mesh.geometry(self) => { .type = MESH, .mesh = self };

<* A convex solid round any points, at least four and not in one plane. Keep it while a shape uses it. *>
fn Hull? hull(Vec3[] points)
{
	Hull h;
	check(fx_physics3d_hull_create(points.ptr, points.len, &h))!;
	return h;
}

<* Triangles for what never moves, three indices a triangle; both are copied. *>
fn Mesh? mesh(Vec3[] vertices, uint[] indices)
{
	Mesh m;
	check(fx_physics3d_mesh_create(vertices.ptr, vertices.len, indices.ptr, indices.len, &m))!;
	return m;
}

extern fn void Hull.destroy(self) @cname("fx_physics3d_hull_destroy");
extern fn void Mesh.destroy(self) @cname("fx_physics3d_mesh_destroy");

<* Its corners, and its faces as triangles wound outwards, three indices each: how many it has, as many written as
   `capacity` takes; a null `out` asks only how many. *>
extern fn usz Hull.vertices(self, Vec3* out, usz capacity) @cname("fx_physics3d_hull_vertices");
extern fn usz Hull.triangles(self, uint* out, usz capacity) @cname("fx_physics3d_hull_triangles");
extern fn usz Mesh.vertices(self, Vec3* out, usz capacity) @cname("fx_physics3d_mesh_vertices");
extern fn usz Mesh.triangles(self, uint* out, usz capacity) @cname("fx_physics3d_mesh_triangles");

fn ShapeDef shape_def(Geometry geometry)
{
	ShapeDef d;
	fx_physics3d_shape_def_init(&d, geometry);
	return d;
}

fn Settings settings()
{
	Settings s;
	fx_physics3d_settings_init(&s);
	return s;
}

fn BodyDef body_def()
{
	BodyDef d;
	fx_physics3d_body_def_init(&d);
	return d;
}

<* A free ball between a and b at their origins. *>
fn JointDef joint_def(Body a, Body b)
{
	JointDef d;
	fx_physics3d_joint_def_init(&d, a, b);
	return d;
}

<* The two frames of a joint placed at `at` in the world, the bodies' pose now its rest. *>
fn Transform[2] frames_at(Transform a, Transform b, Transform at)
{
	Transform[2] f;
	fx_physics3d_frames_at(a, b, at, &f[0], &f[1]);
	return f;
}

fn QueryFilter query_filter()
{
	QueryFilter f;
	fx_physics3d_query_filter_init(&f);
	return f;
}

// ------------------------------------------------------------------- World

fn World? create(Settings settings = settings())
{
	if (abi_version() != ABI_VERSION) return ABI_MISMATCH~;
	World w;
	check(fx_physics3d_world_create(&settings, &w))!;
	return w;
}

extern fn void World.destroy(self) @cname("fx_physics3d_world_destroy");
extern fn usz World.body_count(self) @cname("fx_physics3d_body_count");
extern fn usz World.shape_count(self) @cname("fx_physics3d_shape_count");
extern fn usz World.joint_count(self) @cname("fx_physics3d_joint_count");
extern fn usz World.awake_count(self) @cname("fx_physics3d_awake_count");
extern fn usz World.touching_count(self) @cname("fx_physics3d_touching_count");

fn void? World.step(self, float dt) => check(fx_physics3d_world_step(self, dt));

<* Which way and how hard bodies fall, in metres a second each second. *>
extern fn void World.settings(self, Settings* out) @cname("fx_physics3d_world_settings");
<* All but the gravity, from the next step on. *>
extern fn void World.set_settings(self, Settings* settings) @cname("fx_physics3d_world_set_settings");
extern fn Vec3 World.gravity(self) @cname("fx_physics3d_world_gravity");
extern fn void World.set_gravity(self, Vec3 gravity) @cname("fx_physics3d_world_set_gravity");

fn Body? World.add_body(self, BodyDef def)
{
	Body b;
	check(fx_physics3d_body_create(self, &def, &b))!;
	return b;
}

<* Its shapes and joints go with it. *>
extern fn void World.destroy_body(self, Body body) @cname("fx_physics3d_body_destroy");

<* The body as it is now, or false when the handle is stale. *>
fn bool World.body(self, Body body, BodyState* state) => fx_physics3d_body_get(self, body, state);

<*
 Each body's transform into `out`; a stale handle's is left. The number alive.
 @require out.len >= bodies.len
*>
fn usz World.transforms(self, Body[] bodies, Transform[] out)
	=> fx_physics3d_body_transforms(self, bodies.ptr, bodies.len, out.ptr);

extern fn void World.set_transform(self, Body body, Vec3 position, Quat rotation) @cname("fx_physics3d_body_set_transform");
extern fn void World.set_linear_velocity(self, Body body, Vec3 v) @cname("fx_physics3d_body_set_linear_velocity");
extern fn void World.set_angular_velocity(self, Body body, Vec3 w) @cname("fx_physics3d_body_set_angular_velocity");
extern fn void World.apply_force(self, Body body, Vec3 force, Vec3 point) @cname("fx_physics3d_body_apply_force");
extern fn void World.apply_force_to_center(self, Body body, Vec3 force) @cname("fx_physics3d_body_apply_force_to_center");
extern fn void World.apply_torque(self, Body body, Vec3 torque) @cname("fx_physics3d_body_apply_torque");
extern fn void World.apply_impulse(self, Body body, Vec3 impulse, Vec3 point) @cname("fx_physics3d_body_apply_impulse");
extern fn void World.apply_impulse_to_center(self, Body body, Vec3 impulse) @cname("fx_physics3d_body_apply_impulse_to_center");
extern fn void World.apply_angular_impulse(self, Body body, Vec3 impulse) @cname("fx_physics3d_body_apply_angular_impulse");
extern fn void World.wake(self, Body body) @cname("fx_physics3d_body_wake");
extern fn void World.update_mass(self, Body body) @cname("fx_physics3d_body_update_mass");
<* What a body was made with, changed after: each wakes it but the damping. *>
extern fn void World.set_damping(self, Body body, float linear, float angular) @cname("fx_physics3d_body_set_damping");
extern fn void World.set_gravity_scale(self, Body body, float scale) @cname("fx_physics3d_body_set_gravity_scale");
extern fn void World.set_allow_sleep(self, Body body, bool allow) @cname("fx_physics3d_body_set_allow_sleep");
<* Its mass is worked out again; locked, it stops turning. *>
extern fn void World.set_lock_rotation(self, Body body, bool lock) @cname("fx_physics3d_body_set_lock_rotation");
<* Its shapes, the last added first, as many as `out` holds: the number written. *>
fn usz World.shapes_of(self, Body body, Shape[] out) => fx_physics3d_body_shapes(self, body, out.ptr, out.len);

fn void? World.add_exception(self, Body a, Body b) => check(fx_physics3d_collision_exception_add(self, a, b));
extern fn void World.remove_exception(self, Body a, Body b) @cname("fx_physics3d_collision_exception_remove");

fn Shape? World.add_shape(self, Body body, ShapeDef def)
{
	Shape s;
	check(fx_physics3d_shape_add(self, body, &def, &s))!;
	return s;
}

extern fn void World.remove_shape(self, Shape shape) @cname("fx_physics3d_shape_remove");
<* What a shape was made from, its body and where it is; any may be null. *>
fn bool World.shape(self, Shape shape, ShapeDef* def, Body* body = null, Transform* placed = null)
	=> fx_physics3d_shape_get(self, shape, def, body, placed);

fn Joint? World.add_joint(self, JointDef def)
{
	Joint j;
	check(fx_physics3d_joint_create(self, &def, &j))!;
	return j;
}

extern fn void World.destroy_joint(self, Joint joint) @cname("fx_physics3d_joint_destroy");

<* The pairs that began touching in the last step; good until the next. *>
fn ContactEvent[] World.begin_events(self)
{
	usz n;
	ContactEvent* e = fx_physics3d_begin_events(self, &n);
	return e[:n];
}

fn ContactEvent[] World.end_events(self)
{
	usz n;
	ContactEvent* e = fx_physics3d_end_events(self, &n);
	return e[:n];
}

// ------------------------------------------------------------------- Queries

<* The first shape along origin + t * translation, t in [0, 1]. *>
fn bool World.cast_ray(self, Vec3 origin, Vec3 translation, RayHit* hit, QueryFilter filter = query_filter())
	=> fx_physics3d_cast_ray(self, origin, translation, &filter, hit);

<* Every shape along it, nearest first, as many as `found` holds. *>
fn RayHit[] World.cast_ray_all(self, Vec3 origin, Vec3 translation, RayHit[] found, QueryFilter filter = query_filter())
	=> found[:fx_physics3d_cast_ray_all(self, origin, translation, &filter, found.ptr, found.len)];

<* Where `g` at `xf`, carried along `translation`, first touches a shape. *>
fn bool World.cast_shape(self, Geometry g, Transform xf, Vec3 translation, ShapeHit* hit, QueryFilter filter = query_filter())
	=> fx_physics3d_cast_shape(self, &g, xf, translation, &filter, hit);

fn Shape[] World.overlap_shape(self, Geometry g, Transform xf, Shape[] found, QueryFilter filter = query_filter())
	=> found[:fx_physics3d_overlap_shape(self, &g, xf, &filter, found.ptr, found.len)];

<* How deep `g` at `xf` is in each solid it overlaps, and the way out. *>
fn Penetration[] World.penetrations(self, Geometry g, Transform xf, Penetration[] found, QueryFilter filter = query_filter())
	=> found[:fx_physics3d_penetrations(self, &g, xf, &filter, found.ptr, found.len)];

fn Shape[] World.overlap_point(self, Vec3 point, Shape[] found, QueryFilter filter = query_filter())
	=> found[:fx_physics3d_overlap_point(self, point, &filter, found.ptr, found.len)];

fn Shape[] World.overlap_aabb(self, Aabb box, Shape[] found, QueryFilter filter = query_filter())
	=> found[:fx_physics3d_overlap_aabb(self, box, &filter, found.ptr, found.len)];
