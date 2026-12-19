/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* The header from C: a ball dropped on a floor, a hull, a mesh and a hinge,
 * the events, and every query. */
#include <math.h>
#include <stdio.h>

#include "fluxion_physics3d.h"

static int failures;
#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); failures++; } } while (0)

static fx_physics3d_vec3 v3(float x, float y, float z) {
    fx_physics3d_vec3 v = { x, y, z };
    return v;
}

static fx_physics3d_body body_at(fx_physics3d_world *w, fx_physics3d_body_type type, fx_physics3d_vec3 at, fx_physics3d_geometry g) {
    fx_physics3d_body_def def;
    fx_physics3d_body_def_init(&def);
    def.type = type;
    def.position = at;
    fx_physics3d_body b = 0;
    CHECK(fx_physics3d_body_create(w, &def, &b) == FX_PHYSICS3D_OK);
    fx_physics3d_shape_def sd;
    fx_physics3d_shape_def_init(&sd, g);
    CHECK(fx_physics3d_shape_add(w, b, &sd, NULL) == FX_PHYSICS3D_OK);
    return b;
}

int main(void) {
    CHECK(fx_physics3d_abi_version() == FX_PHYSICS3D_ABI_VERSION);

    fx_physics3d_settings settings;
    fx_physics3d_settings_init(&settings);
    CHECK(settings.gravity.y < -9.8f && settings.substeps == 4 && settings.enable_sleep);
    CHECK(settings.friction_mix == FX_PHYSICS3D_MIX_GEOMETRIC_MEAN && settings.restitution_mix == FX_PHYSICS3D_MIX_MAXIMUM);
    fx_physics3d_world *w = NULL;
    CHECK(fx_physics3d_world_create(&settings, &w) == FX_PHYSICS3D_OK);

    /* A floor of two triangles, and a ball, a box and a hull over it. */
    const fx_physics3d_vec3 corners[] = { { -10, 0, -10 }, { 10, 0, -10 }, { 10, 0, 10 }, { -10, 0, 10 } };
    const uint32_t triangles[] = { 0, 2, 1, 0, 3, 2 };
    fx_physics3d_mesh *mesh = NULL;
    CHECK(fx_physics3d_mesh_create(corners, 4, triangles, 5, &mesh) == FX_PHYSICS3D_BAD_MESH);
    CHECK(fx_physics3d_mesh_create(corners, 4, triangles, 6, &mesh) == FX_PHYSICS3D_OK);
    fx_physics3d_hull *hull = NULL;
    CHECK(fx_physics3d_hull_create(corners, 4, &hull) == FX_PHYSICS3D_FLAT_HULL);
    const fx_physics3d_vec3 tetra[] = { { -0.5f, 0, -0.5f }, { 0.5f, 0, -0.5f }, { 0, 0, 0.5f }, { 0, 0.8f, 0 } };
    CHECK(fx_physics3d_hull_create(tetra, 4, &hull) == FX_PHYSICS3D_OK);
    /* Its four corners and four faces, three indices a triangle; a mesh's own. */
    CHECK(fx_physics3d_hull_vertices(hull, NULL, 0) == 4 && fx_physics3d_hull_triangles(hull, NULL, 0) == 12);
    uint32_t read[6] = { 0 };
    CHECK(fx_physics3d_mesh_triangles(mesh, read, 6) == 6 && read[1] == 2 && read[5] == 2);

    fx_physics3d_body floor = body_at(w, FX_PHYSICS3D_STATIC, v3(0, 0, 0), fx_physics3d_mesh_geometry(mesh));
    fx_physics3d_body ball = body_at(w, FX_PHYSICS3D_DYNAMIC, v3(0, 3, 0), fx_physics3d_sphere(0.5f));
    fx_physics3d_body crate = body_at(w, FX_PHYSICS3D_DYNAMIC, v3(3, 2, 0), fx_physics3d_box(v3(0.5f, 0.5f, 0.5f)));
    fx_physics3d_body rock = body_at(w, FX_PHYSICS3D_DYNAMIC, v3(-3, 2, 0), fx_physics3d_hull_geometry(hull));
    CHECK(fx_physics3d_body_count(w) == 4 && fx_physics3d_shape_count(w) == 4);

    /* A mesh is for what never moves. */
    fx_physics3d_shape_def sd;
    fx_physics3d_shape_def_init(&sd, fx_physics3d_mesh_geometry(mesh));
    CHECK(fx_physics3d_shape_add(w, ball, &sd, NULL) == FX_PHYSICS3D_MESH_ON_MOVING_BODY);

    /* Two capsules on a hinge, the second turning within half a radian. */
    fx_physics3d_body arm = body_at(w, FX_PHYSICS3D_DYNAMIC, v3(0, 2, 4), fx_physics3d_capsule(0.4f, 0.2f));
    fx_physics3d_body hand = body_at(w, FX_PHYSICS3D_DYNAMIC, v3(1, 2, 4), fx_physics3d_capsule(0.4f, 0.2f));
    fx_physics3d_joint_def jd;
    fx_physics3d_joint_def_init(&jd, arm, arm);
    fx_physics3d_joint joint = 0;
    CHECK(fx_physics3d_joint_create(w, &jd, &joint) == FX_PHYSICS3D_SAME_BODY);
    fx_physics3d_joint_def_init(&jd, arm, hand);
    fx_physics3d_body_state sa, sb;
    CHECK(fx_physics3d_body_get(w, arm, &sa) && fx_physics3d_body_get(w, hand, &sb));
    fx_physics3d_transform at = { v3(0.5f, 2, 4), { 0, 0, 0, 1 } };
    fx_physics3d_frames_at(sa.transform, sb.transform, at, &jd.frame_a, &jd.frame_b);
    CHECK(jd.frame_a.position.x == 0.5f && jd.frame_b.position.x == -0.5f);
    jd.kind = FX_PHYSICS3D_HINGE;
    jd.limit_twist = true;
    jd.twist.lower = -0.5f;
    jd.twist.upper = 0.5f;
    CHECK(fx_physics3d_joint_create(w, &jd, &joint) == FX_PHYSICS3D_OK);
    CHECK(fx_physics3d_joint_count(w) == 1);

    size_t began = 0, n = 0;
    for (int i = 0; i < 180; i++) {
        CHECK(fx_physics3d_world_step(w, 1.0f / 60.0f) == FX_PHYSICS3D_OK);
        const fx_physics3d_contact_event *events = fx_physics3d_begin_events(w, &n);
        for (size_t k = 0; k < n; k++) CHECK(events[k].body_a != 0 && events[k].body_b != 0 && !events[k].sensor);
        began += n;
    }
    CHECK(began >= 3);
    CHECK(fx_physics3d_touching_count(w) >= 3);

    /* The ball rests on the floor: its centre a radius up. */
    fx_physics3d_body_state s;
    CHECK(fx_physics3d_body_get(w, ball, &s));
    CHECK(fabsf(s.transform.position.y - 0.5f) < 0.02f && s.type == FX_PHYSICS3D_DYNAMIC && s.mass > 0);
    fx_physics3d_body all[] = { floor, ball, crate, rock, arm, hand, 0 };
    fx_physics3d_transform places[7];
    CHECK(fx_physics3d_body_transforms(w, all, 7, places) == 6);
    CHECK(places[1].position.y == s.transform.position.y);

    /* A push wakes it and moves it. */
    fx_physics3d_body_apply_impulse_to_center(w, ball, v3(2, 0, 0));
    fx_physics3d_world_step(w, 1.0f / 60.0f);
    CHECK(fx_physics3d_body_get(w, ball, &s) && s.linear_velocity.x > 0 && s.awake);

    /* Queries. */
    fx_physics3d_query_filter filter;
    fx_physics3d_query_filter_init(&filter);
    CHECK(filter.mask == 0xFFFFFFFFu && !filter.sensors && filter.ignore == 0);
    fx_physics3d_ray_hit hit;
    CHECK(fx_physics3d_cast_ray(w, v3(3, 5, 0), v3(0, -10, 0), &filter, &hit));
    CHECK(hit.body == crate && fabsf(hit.point.y - 1) < 0.02f && hit.normal.y > 0.99f);
    fx_physics3d_ray_hit hits[4];
    CHECK(fx_physics3d_cast_ray_all(w, v3(3, 5, 0), v3(0, -10, 0), NULL, hits, 4) == 2);
    CHECK(hits[0].body == crate && hits[1].body == floor && hits[0].fraction < hits[1].fraction);
    filter.ignore = crate;
    CHECK(fx_physics3d_cast_ray(w, v3(3, 5, 0), v3(0, -10, 0), &filter, &hit) && hit.body == floor);

    fx_physics3d_geometry probe = fx_physics3d_sphere(0.25f);
    fx_physics3d_transform above = { v3(3, 4, 0), { 0, 0, 0, 1 } };
    fx_physics3d_shape_hit shape_hit;
    CHECK(fx_physics3d_cast_shape(w, &probe, above, v3(0, -5, 0), NULL, &shape_hit));
    CHECK(shape_hit.body == crate && !shape_hit.initially_overlapping);

    fx_physics3d_shape found[8];
    fx_physics3d_transform in_crate = { v3(3, 0.5f, 0), { 0, 0, 0, 1 } };
    CHECK(fx_physics3d_overlap_shape(w, &probe, in_crate, NULL, found, 8) == 1);
    fx_physics3d_penetration deep[4];
    CHECK(fx_physics3d_penetrations(w, &probe, in_crate, NULL, deep, 4) >= 1 && deep[0].depth > 0);
    CHECK(fx_physics3d_overlap_point(w, v3(3, 0.5f, 0), NULL, found, 8) == 1);
    fx_physics3d_body owner = 0;
    fx_physics3d_shape_def got;
    fx_physics3d_transform placed;
    CHECK(fx_physics3d_shape_get(w, found[0], &got, &owner, &placed) && owner == crate);
    CHECK(got.geometry.type == FX_PHYSICS3D_BOX && got.geometry.half.x == 0.5f && got.material.friction == 0.6f);
    fx_physics3d_aabb box = { v3(-20, -1, -20), v3(20, 10, 20) };
    CHECK(fx_physics3d_overlap_aabb(w, box, NULL, found, 8) == 6);
    CHECK(fx_physics3d_overlap_aabb(w, box, NULL, found, 2) == 2);

    /* What a body was made with, changed after, and its shapes listed. */
    fx_physics3d_world_set_gravity(w, v3(0, -1, 0));
    CHECK(fx_physics3d_world_gravity(w).y == -1);
    fx_physics3d_shape listed[4];
    CHECK(fx_physics3d_body_shapes(w, crate, listed, 4) == 1 && fx_physics3d_shape_get(w, listed[0], NULL, &owner, NULL) && owner == crate);
    CHECK(fx_physics3d_body_shapes(w, crate, listed, 0) == 0);
    fx_physics3d_body_set_gravity_scale(w, crate, 0);
    fx_physics3d_body_set_damping(w, crate, 0.5f, 0.5f);
    fx_physics3d_body_set_allow_sleep(w, crate, false);
    fx_physics3d_body_set_angular_velocity(w, crate, v3(0, 2, 0));
    fx_physics3d_body_set_lock_rotation(w, crate, true);
    CHECK(fx_physics3d_body_get(w, crate, &s) && s.angular_velocity.y == 0 && s.awake);

    /* What is destroyed is gone, and its handle names nothing. */
    fx_physics3d_body_destroy(w, rock);
    CHECK(!fx_physics3d_body_get(w, rock, &s) && fx_physics3d_body_count(w) == 5);
    fx_physics3d_joint_destroy(w, joint);
    CHECK(fx_physics3d_joint_count(w) == 0);

    fx_physics3d_world_destroy(w);
    fx_physics3d_hull_destroy(hull);
    fx_physics3d_mesh_destroy(mesh);
    if (failures) return 1;
    puts("fluxion-physics3d: C API ok");
    return 0;
}
