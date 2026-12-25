/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Fluxion Physics 3D, from C: rigid bodies in space - balls, boxes,
 * capsules, cylinders, hulls and meshes - with ball and hinge joints, queries
 * and contact events. The library is the Zig one (src/), exported through
 * this header; a C3 module and a C# layer sit on it.
 *
 * Units are metres, kilograms and seconds; gravity pulls towards -y.
 *
 * Nothing here is thread-safe: a world is changed from one thread, between
 * steps. A hull or a mesh is the caller's, and must outlive every shape made
 * of it.
 */
#ifndef FLUXION_PHYSICS3D_H
#define FLUXION_PHYSICS3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "fluxion_basics.h"
#include "fluxion_math.h"

#if !defined(FX_PHYSICS3D_SHARED)
# define FX_PHYSICS3D_API
#elif defined(FX_PHYSICS3D_BUILD)
# define FX_PHYSICS3D_API FX_EXPORT
#else
# define FX_PHYSICS3D_API FX_IMPORT
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define FX_PHYSICS3D_ABI_VERSION 1u

typedef enum fx_physics3d_status {
    FX_PHYSICS3D_OK = 0,
    FX_PHYSICS3D_OUT_OF_MEMORY = 1,
    /* A body handle that names nothing alive. */
    FX_PHYSICS3D_NO_SUCH_BODY = 2,
    /* A joint between a body and itself. */
    FX_PHYSICS3D_SAME_BODY = 3,
    /* A mesh is for a static body. */
    FX_PHYSICS3D_MESH_ON_MOVING_BODY = 4,
    /* fx_physics3d_hull_create: fewer than four points, or all in one plane. */
    FX_PHYSICS3D_FLAT_HULL = 5,
    /* fx_physics3d_mesh_create: an index past the last vertex, or not three a triangle. */
    FX_PHYSICS3D_BAD_MESH = 6,
} fx_physics3d_status;

FX_PHYSICS3D_API uint32_t fx_physics3d_abi_version(void);

/* ---- Geometry ------------------------------------------------------------ */

typedef fx_math_vec3 fx_physics3d_vec3;
typedef fx_math_quat fx_physics3d_quat;
/* Where an origin is and how it is turned. */
typedef struct fx_physics3d_transform { fx_physics3d_vec3 position; fx_physics3d_quat rotation; } fx_physics3d_transform;
typedef struct fx_physics3d_aabb { fx_physics3d_vec3 min, max; } fx_physics3d_aabb;

/* Generational handles (Fluxion Id): 0 is none, and one to something
 * destroyed names nothing for ever. */
typedef uint64_t fx_physics3d_body;
typedef uint64_t fx_physics3d_shape;
typedef uint64_t fx_physics3d_joint;

typedef struct fx_physics3d_world fx_physics3d_world;
/* A convex solid from any points; a mesh of triangles for what never moves. */
typedef struct fx_physics3d_hull fx_physics3d_hull;
typedef struct fx_physics3d_mesh fx_physics3d_mesh;

FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_hull_create(const fx_physics3d_vec3 *points, size_t count,
                                                              fx_physics3d_hull **out);
FX_PHYSICS3D_API void fx_physics3d_hull_destroy(fx_physics3d_hull *hull);
/* Three indices a triangle; both arrays are copied. */
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_mesh_create(const fx_physics3d_vec3 *vertices, size_t vertex_count,
                                                              const uint32_t *indices, size_t index_count,
                                                              fx_physics3d_mesh **out);
FX_PHYSICS3D_API void fx_physics3d_mesh_destroy(fx_physics3d_mesh *mesh);
/* A hull's corners, and its faces cut into triangles wound counter-clockwise seen from outside, three corner
 * indices each; a mesh's the same. Each says how many it has and writes as many as `capacity` takes: a null
 * `out` asks only how many. */
FX_PHYSICS3D_API size_t fx_physics3d_hull_vertices(const fx_physics3d_hull *hull, fx_physics3d_vec3 *out, size_t capacity);
FX_PHYSICS3D_API size_t fx_physics3d_hull_triangles(const fx_physics3d_hull *hull, uint32_t *out, size_t capacity);
FX_PHYSICS3D_API size_t fx_physics3d_mesh_vertices(const fx_physics3d_mesh *mesh, fx_physics3d_vec3 *out, size_t capacity);
FX_PHYSICS3D_API size_t fx_physics3d_mesh_triangles(const fx_physics3d_mesh *mesh, uint32_t *out, size_t capacity);

typedef enum fx_physics3d_geometry_type {
    FX_PHYSICS3D_SPHERE = 0,
    FX_PHYSICS3D_BOX = 1,
    /* Every point within the radius of the segment from -half_height to half_height along y. */
    FX_PHYSICS3D_CAPSULE = 2,
    /* Round about y, flat at -half_height and half_height. */
    FX_PHYSICS3D_CYLINDER = 3,
    FX_PHYSICS3D_HULL = 4,
    FX_PHYSICS3D_MESH = 5,
} fx_physics3d_geometry_type;

typedef struct fx_physics3d_round { float half_height, radius; } fx_physics3d_round;

typedef struct fx_physics3d_geometry {
    fx_physics3d_geometry_type type;
    union {
        float radius;               /* a sphere */
        fx_physics3d_vec3 half;     /* a box: half its size each way */
        fx_physics3d_round round;   /* a capsule or a cylinder */
        const fx_physics3d_hull *hull;
        const fx_physics3d_mesh *mesh;
    };
} fx_physics3d_geometry;

static inline fx_physics3d_geometry fx_physics3d_sphere(float radius) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_SPHERE, { .radius = radius } };
    return g;
}
static inline fx_physics3d_geometry fx_physics3d_box(fx_physics3d_vec3 half) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_BOX, { .half = half } };
    return g;
}
static inline fx_physics3d_geometry fx_physics3d_capsule(float half_height, float radius) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_CAPSULE, { .round = { half_height, radius } } };
    return g;
}
static inline fx_physics3d_geometry fx_physics3d_cylinder(float half_height, float radius) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_CYLINDER, { .round = { half_height, radius } } };
    return g;
}
static inline fx_physics3d_geometry fx_physics3d_hull_geometry(const fx_physics3d_hull *hull) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_HULL, { .hull = hull } };
    return g;
}
static inline fx_physics3d_geometry fx_physics3d_mesh_geometry(const fx_physics3d_mesh *mesh) {
    fx_physics3d_geometry g = { FX_PHYSICS3D_MESH, { .mesh = mesh } };
    return g;
}

/* ---- A world --------------------------------------------------------------- */

typedef enum fx_physics3d_filter_rule {
    /* Each one's mask has the other's layer. */
    FX_PHYSICS3D_FILTER_BOTH = 0,
    /* Either one's mask has the other's layer. */
    FX_PHYSICS3D_FILTER_EITHER = 1,
} fx_physics3d_filter_rule;

/* How two surfaces' numbers make the pair's. */
typedef enum fx_physics3d_mix {
    FX_PHYSICS3D_MIX_GEOMETRIC_MEAN = 0,
    FX_PHYSICS3D_MIX_AVERAGE = 1,
    FX_PHYSICS3D_MIX_MINIMUM = 2,
    FX_PHYSICS3D_MIX_MAXIMUM = 3,
    FX_PHYSICS3D_MIX_MULTIPLY = 4,
    /* The two added, no more than one. */
    FX_PHYSICS3D_MIX_SUM_CLAMPED = 5,
} fx_physics3d_mix;

typedef struct fx_physics3d_settings {
    fx_physics3d_vec3 gravity;
    uint32_t substeps;
    float linear_slop, speculative_distance, aabb_margin;
    float contact_hertz, contact_damping_ratio, joint_hertz, joint_damping_ratio;
    float max_limit_turn, max_push_speed, restitution_threshold, max_speed;
    float sleep_threshold, angular_sleep_threshold, time_to_sleep;
    bool enable_sleep;
    fx_physics3d_filter_rule filter_rule;
    fx_physics3d_mix friction_mix, restitution_mix;
} fx_physics3d_settings;

/* The Zig library's defaults: 9.81 down, four substeps, sleeping on. */
FX_PHYSICS3D_API void fx_physics3d_settings_init(fx_physics3d_settings *settings);
/* settings may be NULL: the defaults. */
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_world_create(const fx_physics3d_settings *settings,
                                                               fx_physics3d_world **out);
FX_PHYSICS3D_API void fx_physics3d_world_destroy(fx_physics3d_world *world);
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_world_step(fx_physics3d_world *world, float dt);
/* What it steps with. Set, everything but the gravity holds from the next step on, and what is in the world
 * stays in it. */
FX_PHYSICS3D_API void fx_physics3d_world_settings(const fx_physics3d_world *world, fx_physics3d_settings *out);
FX_PHYSICS3D_API void fx_physics3d_world_set_settings(fx_physics3d_world *world, const fx_physics3d_settings *settings);
/* Which way and how hard bodies fall, in metres a second each second. */
FX_PHYSICS3D_API fx_physics3d_vec3 fx_physics3d_world_gravity(const fx_physics3d_world *world);
FX_PHYSICS3D_API void fx_physics3d_world_set_gravity(fx_physics3d_world *world, fx_physics3d_vec3 gravity);

/* ---- Bodies -------------------------------------------------------------- */

typedef enum fx_physics3d_body_type {
    FX_PHYSICS3D_STATIC = 0,
    FX_PHYSICS3D_KINEMATIC = 1,
    FX_PHYSICS3D_DYNAMIC = 2,
} fx_physics3d_body_type;

typedef struct fx_physics3d_body_def {
    fx_physics3d_body_type type;
    fx_physics3d_vec3 position;
    fx_physics3d_quat rotation;
    fx_physics3d_vec3 linear_velocity;
    fx_physics3d_vec3 angular_velocity; /* radians a second about each axis */
    float linear_damping, angular_damping;
    float gravity_scale;
    bool lock_rotation; /* it moves but never turns: a character standing up */
    bool allow_sleep;
    uint64_t user_data;
} fx_physics3d_body_def;

/* Dynamic, at the origin, unturned, gravity_scale 1, allowed to sleep. */
FX_PHYSICS3D_API void fx_physics3d_body_def_init(fx_physics3d_body_def *def);
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_body_create(fx_physics3d_world *world, const fx_physics3d_body_def *def,
                                                              fx_physics3d_body *out);
/* Its shapes and joints go with it, and its contacts end. */
FX_PHYSICS3D_API void fx_physics3d_body_destroy(fx_physics3d_world *world, fx_physics3d_body body);
FX_PHYSICS3D_API size_t fx_physics3d_body_count(const fx_physics3d_world *world);

/* A body as it is now. It moves about its centre of mass, which is where its
 * shapes put it; the transform is its origin's. */
typedef struct fx_physics3d_body_state {
    fx_physics3d_transform transform;
    fx_physics3d_vec3 center, local_center;
    fx_physics3d_vec3 linear_velocity, angular_velocity;
    float mass, inv_mass;
    fx_physics3d_body_type type;
    uint32_t shape_count;
    bool awake;
    uint64_t user_data;
} fx_physics3d_body_state;

/* false: the handle names nothing alive. */
FX_PHYSICS3D_API bool fx_physics3d_body_get(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_body_state *out);
/* Every body's transform at once, for a game copying them out after a step;
 * a dead handle's is left as it was. The number alive. */
FX_PHYSICS3D_API size_t fx_physics3d_body_transforms(fx_physics3d_world *world, const fx_physics3d_body *bodies,
                                                     size_t count, fx_physics3d_transform *out);
/* Moved there at once: it wakes, and what it overlaps is pushed out next step. */
FX_PHYSICS3D_API void fx_physics3d_body_set_transform(fx_physics3d_world *world, fx_physics3d_body body,
                                                      fx_physics3d_vec3 position, fx_physics3d_quat rotation);
FX_PHYSICS3D_API void fx_physics3d_body_set_linear_velocity(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 v);
FX_PHYSICS3D_API void fx_physics3d_body_set_angular_velocity(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 w);
/* For the next step, at a point in the world. */
FX_PHYSICS3D_API void fx_physics3d_body_apply_force(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 force,
                                                    fx_physics3d_vec3 point);
FX_PHYSICS3D_API void fx_physics3d_body_apply_force_to_center(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 force);
FX_PHYSICS3D_API void fx_physics3d_body_apply_torque(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 torque);
/* At once, at a point in the world. */
FX_PHYSICS3D_API void fx_physics3d_body_apply_impulse(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 impulse,
                                                      fx_physics3d_vec3 point);
FX_PHYSICS3D_API void fx_physics3d_body_apply_impulse_to_center(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 impulse);
FX_PHYSICS3D_API void fx_physics3d_body_apply_angular_impulse(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_vec3 impulse);
FX_PHYSICS3D_API void fx_physics3d_body_wake(fx_physics3d_world *world, fx_physics3d_body body);
/* Mass, centre and inertia worked out again from its shapes' densities. */
FX_PHYSICS3D_API void fx_physics3d_body_update_mass(fx_physics3d_world *world, fx_physics3d_body body);
/* What a body was made with, changed after: each wakes it but the damping. */
FX_PHYSICS3D_API void fx_physics3d_body_set_damping(fx_physics3d_world *world, fx_physics3d_body body, float linear, float angular);
FX_PHYSICS3D_API void fx_physics3d_body_set_gravity_scale(fx_physics3d_world *world, fx_physics3d_body body, float scale);
FX_PHYSICS3D_API void fx_physics3d_body_set_allow_sleep(fx_physics3d_world *world, fx_physics3d_body body, bool allow);
/* Its mass is worked out again; locked, it stops turning. */
FX_PHYSICS3D_API void fx_physics3d_body_set_lock_rotation(fx_physics3d_world *world, fx_physics3d_body body, bool lock);
/* Its shapes, the last added first, as many as out holds: the number written. */
FX_PHYSICS3D_API size_t fx_physics3d_body_shapes(fx_physics3d_world *world, fx_physics3d_body body, fx_physics3d_shape *out,
                                                 size_t capacity);

/* Two bodies that never collide, whatever their filters. */
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_collision_exception_add(fx_physics3d_world *world, fx_physics3d_body a,
                                                                          fx_physics3d_body b);
FX_PHYSICS3D_API void fx_physics3d_collision_exception_remove(fx_physics3d_world *world, fx_physics3d_body a, fx_physics3d_body b);

/* ---- Shapes -------------------------------------------------------------- */

typedef struct fx_physics3d_material {
    float friction;    /* 0.6: nought is ice */
    float restitution; /* 0: how much of the speed a hit gives back */
    float density;     /* 1: mass a cubic metre */
} fx_physics3d_material;

/* Two shapes touch when the world's rule says their layers and masks agree. */
typedef struct fx_physics3d_filter { uint32_t layer, mask; } fx_physics3d_filter;

typedef struct fx_physics3d_shape_def {
    fx_physics3d_geometry geometry;
    fx_physics3d_transform offset; /* where it sits on its body */
    fx_physics3d_material material;
    fx_physics3d_filter filter;
    bool sensor; /* says what overlaps it and pushes nothing */
    uint64_t user_data;
} fx_physics3d_shape_def;

/* Unmoved on its body, friction 0.6, density 1, layer 1, every mask bit. */
FX_PHYSICS3D_API void fx_physics3d_shape_def_init(fx_physics3d_shape_def *def, fx_physics3d_geometry geometry);
/* The body's mass is worked out again; out may be NULL. */
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_shape_add(fx_physics3d_world *world, fx_physics3d_body body,
                                                            const fx_physics3d_shape_def *def, fx_physics3d_shape *out);
FX_PHYSICS3D_API void fx_physics3d_shape_remove(fx_physics3d_world *world, fx_physics3d_shape shape);
FX_PHYSICS3D_API size_t fx_physics3d_shape_count(const fx_physics3d_world *world);
/* What it was made from, its body and where it is in the world; any may be NULL. */
FX_PHYSICS3D_API bool fx_physics3d_shape_get(fx_physics3d_world *world, fx_physics3d_shape shape, fx_physics3d_shape_def *def,
                                             fx_physics3d_body *body, fx_physics3d_transform *placed);

/* ---- Joints -------------------------------------------------------------- */

typedef enum fx_physics3d_joint_kind {
    /* The frames' origins together; a cone their x axes swing in, and a twist about it. */
    FX_PHYSICS3D_BALL = 0,
    /* The origins together and the z axes in line; a turn about z. */
    FX_PHYSICS3D_HINGE = 1,
} fx_physics3d_joint_kind;

/* Radians. */
typedef struct fx_physics3d_range { float lower, upper; } fx_physics3d_range;

typedef struct fx_physics3d_joint_def {
    fx_physics3d_body body_a, body_b;
    /* The joint on each body, in its own space: at rest where the two are one. */
    fx_physics3d_transform frame_a, frame_b;
    fx_physics3d_joint_kind kind;
    bool limit_swing, limit_twist;
    bool collide; /* whether the two bodies still collide */
    float swing;  /* a ball's cone, if limit_swing */
    fx_physics3d_range twist; /* a ball's turn about x or a hinge's about z, if limit_twist */
} fx_physics3d_joint_def;

/* A free ball at both bodies' origins. */
FX_PHYSICS3D_API void fx_physics3d_joint_def_init(fx_physics3d_joint_def *def, fx_physics3d_body a, fx_physics3d_body b);
/* The two frames of a joint placed at `at` in the world, on bodies placed at
 * a and b: the pose they are in now its rest. */
FX_PHYSICS3D_API void fx_physics3d_frames_at(fx_physics3d_transform a, fx_physics3d_transform b, fx_physics3d_transform at,
                                             fx_physics3d_transform *frame_a, fx_physics3d_transform *frame_b);
FX_PHYSICS3D_API fx_physics3d_status fx_physics3d_joint_create(fx_physics3d_world *world, const fx_physics3d_joint_def *def,
                                                               fx_physics3d_joint *out);
FX_PHYSICS3D_API void fx_physics3d_joint_destroy(fx_physics3d_world *world, fx_physics3d_joint joint);
FX_PHYSICS3D_API size_t fx_physics3d_joint_count(const fx_physics3d_world *world);

/* ---- What a step says ------------------------------------------------------ */

typedef struct fx_physics3d_contact_event {
    fx_physics3d_shape shape_a, shape_b;
    fx_physics3d_body body_a, body_b;
    bool sensor;
} fx_physics3d_contact_event;

/* The pairs that began and stopped touching in the last step; good until the next. */
FX_PHYSICS3D_API const fx_physics3d_contact_event *fx_physics3d_begin_events(fx_physics3d_world *world, size_t *count);
FX_PHYSICS3D_API const fx_physics3d_contact_event *fx_physics3d_end_events(fx_physics3d_world *world, size_t *count);
FX_PHYSICS3D_API size_t fx_physics3d_touching_count(const fx_physics3d_world *world);
FX_PHYSICS3D_API size_t fx_physics3d_awake_count(fx_physics3d_world *world);

/* ---- Queries --------------------------------------------------------------- */

typedef struct fx_physics3d_query_filter {
    uint32_t mask;            /* the layers it sees: every bit */
    bool sensors;             /* sensors too: false */
    float margin;             /* how near counts: 0 */
    fx_physics3d_body ignore; /* a body it looks through: none */
} fx_physics3d_query_filter;

typedef struct fx_physics3d_ray_hit {
    fx_physics3d_shape shape;
    fx_physics3d_body body;
    fx_physics3d_vec3 point, normal;
    float fraction;
} fx_physics3d_ray_hit;

typedef struct fx_physics3d_shape_hit {
    fx_physics3d_shape shape;
    fx_physics3d_body body;
    fx_physics3d_vec3 point, normal;
    float fraction;
    bool initially_overlapping;
} fx_physics3d_shape_hit;

typedef struct fx_physics3d_penetration {
    fx_physics3d_shape shape;
    fx_physics3d_body body;
    fx_physics3d_vec3 normal, point;
    float depth;
} fx_physics3d_penetration;

FX_PHYSICS3D_API void fx_physics3d_query_filter_init(fx_physics3d_query_filter *filter);

/* filter may be NULL: everything solid. A query that fills an array returns
 * how many it wrote, no more than capacity. */
FX_PHYSICS3D_API bool fx_physics3d_cast_ray(fx_physics3d_world *world, fx_physics3d_vec3 origin, fx_physics3d_vec3 translation,
                                            const fx_physics3d_query_filter *filter, fx_physics3d_ray_hit *out);
/* Every shape along it, nearest first. */
FX_PHYSICS3D_API size_t fx_physics3d_cast_ray_all(fx_physics3d_world *world, fx_physics3d_vec3 origin, fx_physics3d_vec3 translation,
                                                  const fx_physics3d_query_filter *filter, fx_physics3d_ray_hit *out, size_t capacity);
/* Where g, placed by xf and moved along translation, first touches a shape. */
FX_PHYSICS3D_API bool fx_physics3d_cast_shape(fx_physics3d_world *world, const fx_physics3d_geometry *g, fx_physics3d_transform xf,
                                              fx_physics3d_vec3 translation, const fx_physics3d_query_filter *filter,
                                              fx_physics3d_shape_hit *out);
FX_PHYSICS3D_API size_t fx_physics3d_overlap_shape(fx_physics3d_world *world, const fx_physics3d_geometry *g, fx_physics3d_transform xf,
                                                   const fx_physics3d_query_filter *filter, fx_physics3d_shape *out, size_t capacity);
/* How deep g is in each solid it overlaps, and the way out. */
FX_PHYSICS3D_API size_t fx_physics3d_penetrations(fx_physics3d_world *world, const fx_physics3d_geometry *g, fx_physics3d_transform xf,
                                                  const fx_physics3d_query_filter *filter, fx_physics3d_penetration *out,
                                                  size_t capacity);
FX_PHYSICS3D_API size_t fx_physics3d_overlap_point(fx_physics3d_world *world, fx_physics3d_vec3 point,
                                                   const fx_physics3d_query_filter *filter, fx_physics3d_shape *out, size_t capacity);
FX_PHYSICS3D_API size_t fx_physics3d_overlap_aabb(fx_physics3d_world *world, fx_physics3d_aabb box,
                                                  const fx_physics3d_query_filter *filter, fx_physics3d_shape *out, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif
