// SPDX-License-Identifier: MIT OR Apache-2.0
// The C3 module against the library's C API: layouts, a ball on a mesh
// floor, a hull, a hinge, events and queries. Run with
// `zig build test-c3 -Dc3c=<path to c3c>`.
module fluxion::physics3d::tests;
import fluxion::physics3d;
import std::core::test;
import std::math;

const float DT = 1.0f / 60;

// sizeof and offsetof of the C header's types, on a 64-bit target.
$assert physics3d::Geometry::size == 24 && physics3d::Transform::size == 28 && physics3d::Settings::size == 88;
$assert physics3d::BodyDef::size == 80 && physics3d::BodyState::size == 104 && physics3d::ShapeDef::size == 88;
$assert physics3d::JointDef::size == 96 && physics3d::ContactEvent::size == 40 && physics3d::QueryFilter::size == 24;
$assert physics3d::RayHit::size == 48 && physics3d::ShapeHit::size == 48 && physics3d::Penetration::size == 48;

fn physics3d::Body add(physics3d::World w, CInt type, physics3d::Vec3 at, physics3d::Geometry g)
{
	physics3d::BodyDef d = physics3d::body_def();
	d.type = type;
	d.position = at;
	physics3d::Body b = w.add_body(d)!!;
	w.add_shape(b, physics3d::shape_def(g))!!;
	return b;
}

fn void a_ball_rests_on_a_mesh() @test
{
	physics3d::World w = physics3d::create()!!;
	defer w.destroy();
	physics3d::Vec3[4] corners = { { -10, 0, -10 }, { 10, 0, -10 }, { 10, 0, 10 }, { -10, 0, 10 } };
	uint[6] triangles = { 0, 2, 1, 0, 3, 2 };
	assert(@catch(physics3d::mesh(&corners, triangles[:5])) == physics3d::BAD_MESH);
	physics3d::Mesh floor_mesh = physics3d::mesh(&corners, &triangles)!!;
	defer floor_mesh.destroy();
	physics3d::Body floor = add(w, physics3d::STATIC, { 0, 0, 0 }, floor_mesh.geometry());
	physics3d::Body ball = add(w, physics3d::DYNAMIC, { 0, 3, 0 }, physics3d::sphere(0.5f));
	assert(@catch(w.add_shape(ball, physics3d::shape_def(floor_mesh.geometry()))) == physics3d::MESH_ON_MOVING_BODY);

	usz began;
	for (int i = 0; i < 180; i++)
	{
		w.step(DT)!!;
		began += w.begin_events().len;
	}
	assert(began == 1);
	physics3d::BodyState s;
	assert(w.body(ball, &s));
	assert(math::abs(s.transform.position.y - 0.5f) < 0.02f);
	physics3d::Transform[2] places;
	assert(w.transforms({ floor, ball }, &places) == 2);
	assert(places[1].position.y == s.transform.position.y);

	physics3d::RayHit hit;
	assert(w.cast_ray({ 0, 5, 0 }, { 0, -10, 0 }, &hit));
	assert(hit.body == ball && math::abs(hit.point.y - 1) < 0.02f);
	physics3d::QueryFilter through = physics3d::query_filter();
	through.ignore = ball;
	assert(w.cast_ray({ 0, 5, 0 }, { 0, -10, 0 }, &hit, through) && hit.body == floor);
	physics3d::RayHit[4] all;
	assert(w.cast_ray_all({ 0, 5, 0 }, { 0, -10, 0 }, &all).len == 2);
}

fn void a_hull_a_hinge_and_queries() @test
{
	physics3d::World w = physics3d::create()!!;
	defer w.destroy();
	physics3d::Vec3[4] flat = { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 0, 1 }, { 1, 0, 1 } };
	assert(@catch(physics3d::hull(&flat)) == physics3d::FLAT_HULL);
	physics3d::Vec3[4] tetra = { { -0.5f, 0, -0.5f }, { 0.5f, 0, -0.5f }, { 0, 0, 0.5f }, { 0, 0.8f, 0 } };
	physics3d::Hull rock_hull = physics3d::hull(&tetra)!!;
	defer rock_hull.destroy();
	assert(rock_hull.vertices(null, 0) == 4 && rock_hull.triangles(null, 0) == 12);

	add(w, physics3d::STATIC, { 0, -0.5f, 0 }, physics3d::box({ 20, 0.5f, 20 }));
	physics3d::Body rock = add(w, physics3d::DYNAMIC, { -3, 2, 0 }, rock_hull.geometry());
	physics3d::Body crate = add(w, physics3d::DYNAMIC, { 3, 2, 0 }, physics3d::box({ 0.5f, 0.5f, 0.5f }));
	physics3d::Body arm = add(w, physics3d::DYNAMIC, { 0, 2, 4 }, physics3d::capsule(0.4f, 0.2f));
	physics3d::Body hand = add(w, physics3d::DYNAMIC, { 1, 2, 4 }, physics3d::cylinder(0.4f, 0.2f));

	assert(@catch(w.add_joint(physics3d::joint_def(arm, arm))) == physics3d::SAME_BODY);
	physics3d::JointDef j = physics3d::joint_def(arm, hand);
	physics3d::BodyState sa;
	physics3d::BodyState sb;
	assert(w.body(arm, &sa) && w.body(hand, &sb));
	physics3d::Transform[2] frames = physics3d::frames_at(sa.transform, sb.transform, { { 0.5f, 2, 4 }, physics3d::IDENTITY });
	j.frame_a = frames[0];
	j.frame_b = frames[1];
	j.kind = physics3d::HINGE;
	j.limit_twist = true;
	j.twist = { -0.5f, 0.5f };
	physics3d::Joint hinge = w.add_joint(j)!!;
	assert(w.joint_count() == 1);

	for (int i = 0; i < 120; i++) w.step(DT)!!;
	assert(w.touching_count() >= 3);
	w.apply_impulse_to_center(crate, { 0, 5, 0 });
	w.step(DT)!!;
	physics3d::BodyState s;
	assert(w.body(crate, &s) && s.linear_velocity.y > 0 && s.awake);

	physics3d::Shape[8] found;
	physics3d::Transform in_crate = { { 3, 0.5f, 0 }, physics3d::IDENTITY };
	w.set_transform(crate, { 3, 0.5f, 0 }, physics3d::IDENTITY);
	assert(w.overlap_shape(physics3d::sphere(0.25f), in_crate, &found).len == 1);
	physics3d::Penetration[4] deep;
	assert(w.penetrations(physics3d::sphere(0.25f), in_crate, &deep)[0].depth > 0);
	assert(w.overlap_point({ 3, 0.5f, 0 }, &found).len == 1);
	physics3d::ShapeDef def;
	physics3d::Body owner;
	assert(w.shape(found[0], &def, &owner) && owner == crate && def.geometry.type == physics3d::BOX);
	physics3d::ShapeHit sh;
	assert(w.cast_shape(physics3d::sphere(0.25f), { { 3, 4, 0 }, physics3d::IDENTITY }, { 0, -5, 0 }, &sh) && sh.body == crate);
	assert(w.overlap_aabb({ { -20, -2, -20 }, { 20, 10, 20 } }, &found).len == 5);

	w.destroy_joint(hinge);
	w.destroy_body(rock);
	assert(w.joint_count() == 0 && w.body_count() == 4 && !w.body(rock, &s));
}
