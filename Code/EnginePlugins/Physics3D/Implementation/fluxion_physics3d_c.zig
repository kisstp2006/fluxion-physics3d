// SPDX-License-Identifier: MIT OR Apache-2.0

//! The C API of fluxion_physics3d.h: the Zig library, exported. Each type
//! the header declares is mirrored here as an extern struct and turned into
//! the library's own at the call, so the library keeps its Zig types and a
//! C, C3 or C# caller gets the C ABI's.

const std = @import("std");
const builtin = @import("builtin");
const p = @import("fluxion_physics3d");

const gpa = if (builtin.link_libc) std.heap.c_allocator else std.heap.wasm_allocator;

// A panic says what and stops (in a browser, only stops): no stack trace,
// whose module tracking would tie a C3 or C program linking the static
// library to more of ntdll.
pub const panic = if (builtin.os.tag == .freestanding) std.debug.no_panic else std.debug.simple_panic;

// ---- The header's types --------------------------------------------------

const Vec3 = p.Vec3;
const Quat = extern struct { x: f32, y: f32, z: f32, w: f32 };
const Transform = extern struct { position: Vec3, rotation: Quat };
const Aabb = extern struct { min: Vec3, max: Vec3 };

const Status = enum(c_int) { ok, out_of_memory, no_such_body, same_body, mesh_on_moving_body, flat_hull, bad_mesh };

const Geometry = extern struct {
    type: enum(c_int) { sphere, box, capsule, cylinder, hull, mesh },
    u: extern union {
        radius: f32,
        half: Vec3,
        round: extern struct { half_height: f32, radius: f32 },
        hull: *const p.Hull,
        mesh: *const p.Mesh,
    },
};

const Settings = extern struct {
    gravity: Vec3,
    substeps: u32,
    linear_slop: f32,
    speculative_distance: f32,
    aabb_margin: f32,
    contact_hertz: f32,
    contact_damping_ratio: f32,
    joint_hertz: f32,
    joint_damping_ratio: f32,
    max_limit_turn: f32,
    max_push_speed: f32,
    restitution_threshold: f32,
    max_speed: f32,
    sleep_threshold: f32,
    angular_sleep_threshold: f32,
    time_to_sleep: f32,
    enable_sleep: bool,
    filter_rule: c_int,
    friction_mix: c_int,
    restitution_mix: c_int,
};

const BodyDef = extern struct {
    type: c_int,
    position: Vec3,
    rotation: Quat,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
    linear_damping: f32,
    angular_damping: f32,
    gravity_scale: f32,
    lock_rotation: bool,
    allow_sleep: bool,
    user_data: u64,
};

const BodyState = extern struct {
    transform: Transform,
    center: Vec3,
    local_center: Vec3,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
    mass: f32,
    inv_mass: f32,
    type: c_int,
    shape_count: u32,
    awake: bool,
    user_data: u64,
};

const ShapeDef = extern struct {
    geometry: Geometry,
    offset: Transform,
    material: extern struct { friction: f32, restitution: f32, density: f32 },
    filter: extern struct { layer: u32, mask: u32 },
    sensor: bool,
    user_data: u64,
};

const JointDef = extern struct {
    body_a: p.BodyId,
    body_b: p.BodyId,
    frame_a: Transform,
    frame_b: Transform,
    kind: c_int,
    limit_swing: bool,
    limit_twist: bool,
    collide: bool,
    swing: f32,
    twist: extern struct { lower: f32, upper: f32 },
};

const ContactEvent = extern struct { shape_a: p.ShapeId, shape_b: p.ShapeId, body_a: p.BodyId, body_b: p.BodyId, sensor: bool };

const QueryFilter = extern struct { mask: u32, sensors: bool, margin: f32, ignore: p.BodyId };
const RayHit = extern struct { shape: p.ShapeId, body: p.BodyId, point: Vec3, normal: Vec3, fraction: f32 };
const ShapeHit = extern struct { shape: p.ShapeId, body: p.BodyId, point: Vec3, normal: Vec3, fraction: f32, initially_overlapping: bool };
const Penetration = extern struct { shape: p.ShapeId, body: p.BodyId, normal: Vec3, point: Vec3, depth: f32 };

/// A world, and what its C callers are handed back: the events as the header
/// lays them out, and the library's own hits before they are.
const World = struct {
    world: p.World,
    begin: std.ArrayList(ContactEvent) = .empty,
    end: std.ArrayList(ContactEvent) = .empty,
    events_of: u64 = std.math.maxInt(u64),
    ray_hits: std.ArrayList(p.RayHit) = .empty,
    penetrations: std.ArrayList(p.Penetration) = .empty,
};

// ---- Between the two ------------------------------------------------------

fn quat(q: Quat) p.Quat {
    return .{ .x = q.x, .y = q.y, .z = q.z, .w = q.w };
}

fn cQuat(q: p.Quat) Quat {
    return .{ .x = q.x, .y = q.y, .z = q.z, .w = q.w };
}

fn transform(t: Transform) p.Transform {
    return .{ .position = t.position, .rotation = quat(t.rotation) };
}

fn cTransform(t: p.Transform) Transform {
    return .{ .position = t.position, .rotation = cQuat(t.rotation) };
}

fn geometry(g: Geometry) p.Geometry {
    return switch (g.type) {
        .sphere => .{ .sphere = .{ .radius = g.u.radius } },
        .box => .{ .box = .{ .half = g.u.half } },
        .capsule => .{ .capsule = .{ .half_height = g.u.round.half_height, .radius = g.u.round.radius } },
        .cylinder => .{ .cylinder = .{ .half_height = g.u.round.half_height, .radius = g.u.round.radius } },
        .hull => .{ .hull = g.u.hull },
        .mesh => .{ .mesh = g.u.mesh },
    };
}

fn cGeometry(g: p.Geometry) Geometry {
    return switch (g) {
        .sphere => |s| .{ .type = .sphere, .u = .{ .radius = s.radius } },
        .box => |b| .{ .type = .box, .u = .{ .half = b.half } },
        .capsule => |c| .{ .type = .capsule, .u = .{ .round = .{ .half_height = c.half_height, .radius = c.radius } } },
        .cylinder => |c| .{ .type = .cylinder, .u = .{ .round = .{ .half_height = c.half_height, .radius = c.radius } } },
        .hull => |h| .{ .type = .hull, .u = .{ .hull = h } },
        .mesh => |m| .{ .type = .mesh, .u = .{ .mesh = m } },
    };
}

fn queryFilter(f: ?*const QueryFilter) p.QueryFilter {
    const q = f orelse return .{};
    return .{ .mask = q.mask, .ignore = q.ignore, .sensors = q.sensors, .margin = q.margin };
}

fn status(err: anyerror) Status {
    return switch (err) {
        error.OutOfMemory => .out_of_memory,
        error.NoSuchBody => .no_such_body,
        error.SameBody => .same_body,
        error.MeshOnMovingBody => .mesh_on_moving_body,
        error.FlatHull => .flat_hull,
        error.BadMesh => .bad_mesh,
        else => unreachable,
    };
}

fn rayHit(h: p.RayHit) RayHit {
    return .{ .shape = h.shape, .body = h.body, .point = h.point, .normal = h.normal, .fraction = h.fraction };
}

// ---- Exports ----------------------------------------------------------------

export fn fx_physics3d_abi_version() u32 {
    return 1;
}

export fn fx_physics3d_hull_create(points: [*]const Vec3, count: usize, out: **p.Hull) Status {
    const hull = gpa.create(p.Hull) catch return .out_of_memory;
    hull.* = p.Hull.init(gpa, points[0..count]) catch |err| {
        gpa.destroy(hull);
        return status(err);
    };
    out.* = hull;
    return .ok;
}

export fn fx_physics3d_hull_destroy(hull: ?*p.Hull) void {
    const h = hull orelse return;
    h.deinit(gpa);
    gpa.destroy(h);
}

export fn fx_physics3d_mesh_create(vertices: [*]const Vec3, vertex_count: usize, indices: [*]const u32, index_count: usize, out: **p.Mesh) Status {
    const mesh = gpa.create(p.Mesh) catch return .out_of_memory;
    mesh.* = p.Mesh.init(gpa, vertices[0..vertex_count], indices[0..index_count]) catch |err| {
        gpa.destroy(mesh);
        return status(err);
    };
    out.* = mesh;
    return .ok;
}

export fn fx_physics3d_mesh_destroy(mesh: ?*p.Mesh) void {
    const m = mesh orelse return;
    m.deinit(gpa);
    gpa.destroy(m);
}

/// A hull's corners: how many it has, as many written as `capacity` takes.
export fn fx_physics3d_hull_vertices(hull: *const p.Hull, out: ?[*]Vec3, capacity: usize) usize {
    if (out) |into| {
        const written = @min(capacity, hull.vertices.len);
        @memcpy(into[0..written], hull.vertices[0..written]);
    }
    return hull.vertices.len;
}

/// A hull's faces cut into triangles, wound counter-clockwise seen from
/// outside, three corner indices each: how many indices it has, as many
/// written as `capacity` takes.
export fn fx_physics3d_hull_triangles(hull: *const p.Hull, out: ?[*]u32, capacity: usize) usize {
    var count: usize = 0;
    for (hull.faces) |face| {
        const corners = hull.face_vertices[face.first..][0..face.count];
        for (1..corners.len -| 1) |second| {
            for ([3]u16{ corners[0], corners[second], corners[second + 1] }) |corner| {
                if (out) |into| {
                    if (count < capacity) into[count] = corner;
                }
                count += 1;
            }
        }
    }
    return count;
}

/// A mesh's corners: how many it has, as many written as `capacity` takes.
export fn fx_physics3d_mesh_vertices(mesh: *const p.Mesh, out: ?[*]Vec3, capacity: usize) usize {
    if (out) |into| {
        const written = @min(capacity, mesh.vertices.len);
        @memcpy(into[0..written], mesh.vertices[0..written]);
    }
    return mesh.vertices.len;
}

/// A mesh's triangles, three corner indices each: how many indices it has,
/// as many written as `capacity` takes.
export fn fx_physics3d_mesh_triangles(mesh: *const p.Mesh, out: ?[*]u32, capacity: usize) usize {
    const count = mesh.triangles.len * 3;
    if (out) |into| {
        const written = @min(capacity, count);
        for (0..written) |index| into[index] = mesh.triangles[index / 3][index % 3];
    }
    return count;
}

fn toC(s: p.Settings) Settings {
    return .{
        .gravity = s.gravity,
        .substeps = s.substeps,
        .linear_slop = s.linear_slop,
        .speculative_distance = s.speculative_distance,
        .aabb_margin = s.aabb_margin,
        .contact_hertz = s.contact_hertz,
        .contact_damping_ratio = s.contact_damping_ratio,
        .joint_hertz = s.joint_hertz,
        .joint_damping_ratio = s.joint_damping_ratio,
        .max_limit_turn = s.max_limit_turn,
        .max_push_speed = s.max_push_speed,
        .restitution_threshold = s.restitution_threshold,
        .max_speed = s.max_speed,
        .sleep_threshold = s.sleep_threshold,
        .angular_sleep_threshold = s.angular_sleep_threshold,
        .time_to_sleep = s.time_to_sleep,
        .enable_sleep = s.enable_sleep,
        .filter_rule = @backingInt(s.filter_rule),
        .friction_mix = @backingInt(s.friction_mix),
        .restitution_mix = @backingInt(s.restitution_mix),
    };
}

export fn fx_physics3d_settings_init(out: *Settings) void {
    out.* = toC(.{});
}

fn fromC(c: *const Settings) p.Settings {
    return .{
        .gravity = c.gravity,
        .substeps = c.substeps,
        .linear_slop = c.linear_slop,
        .speculative_distance = c.speculative_distance,
        .aabb_margin = c.aabb_margin,
        .contact_hertz = c.contact_hertz,
        .contact_damping_ratio = c.contact_damping_ratio,
        .joint_hertz = c.joint_hertz,
        .joint_damping_ratio = c.joint_damping_ratio,
        .max_limit_turn = c.max_limit_turn,
        .max_push_speed = c.max_push_speed,
        .restitution_threshold = c.restitution_threshold,
        .max_speed = c.max_speed,
        .enable_sleep = c.enable_sleep,
        .sleep_threshold = c.sleep_threshold,
        .angular_sleep_threshold = c.angular_sleep_threshold,
        .time_to_sleep = c.time_to_sleep,
        .filter_rule = @fromBackingInt(@intCast(c.filter_rule)),
        .friction_mix = @fromBackingInt(@intCast(c.friction_mix)),
        .restitution_mix = @fromBackingInt(@intCast(c.restitution_mix)),
    };
}

export fn fx_physics3d_world_create(settings: ?*const Settings, out: **World) Status {
    const s: p.Settings = if (settings) |c| fromC(c) else .{};
    const w = gpa.create(World) catch return .out_of_memory;
    w.* = .{ .world = .init(gpa, s) };
    out.* = w;
    return .ok;
}

export fn fx_physics3d_world_destroy(world: ?*World) void {
    const w = world orelse return;
    w.world.deinit();
    w.begin.deinit(gpa);
    w.end.deinit(gpa);
    w.ray_hits.deinit(gpa);
    w.penetrations.deinit(gpa);
    gpa.destroy(w);
}

export fn fx_physics3d_world_step(w: *World, dt: f32) Status {
    w.world.step(dt) catch |err| return status(err);
    return .ok;
}

export fn fx_physics3d_world_settings(world: *const World, out: *Settings) void {
    out.* = toC(world.world.settings);
}

export fn fx_physics3d_world_set_settings(world: *World, settings: *const Settings) void {
    const gravity = world.world.settings.gravity;
    world.world.settings = fromC(settings);
    world.world.settings.gravity = gravity;
}

export fn fx_physics3d_world_gravity(world: *const World) Vec3 {
    return world.world.settings.gravity;
}

export fn fx_physics3d_world_set_gravity(world: *World, gravity: Vec3) void {
    world.world.settings.gravity = gravity;
}

export fn fx_physics3d_body_def_init(out: *BodyDef) void {
    const d: p.BodyDef = .{};
    out.* = .{
        .type = @backingInt(d.type),
        .position = d.position,
        .rotation = cQuat(d.rotation),
        .linear_velocity = d.linear_velocity,
        .angular_velocity = d.angular_velocity,
        .linear_damping = d.linear_damping,
        .angular_damping = d.angular_damping,
        .gravity_scale = d.gravity_scale,
        .lock_rotation = d.lock_rotation,
        .allow_sleep = d.allow_sleep,
        .user_data = d.user_data,
    };
}

export fn fx_physics3d_body_create(w: *World, def: *const BodyDef, out: *p.BodyId) Status {
    out.* = w.world.createBody(.{
        .type = @fromBackingInt(@intCast(def.type)),
        .position = def.position,
        .rotation = quat(def.rotation),
        .linear_velocity = def.linear_velocity,
        .angular_velocity = def.angular_velocity,
        .linear_damping = def.linear_damping,
        .angular_damping = def.angular_damping,
        .gravity_scale = def.gravity_scale,
        .lock_rotation = def.lock_rotation,
        .allow_sleep = def.allow_sleep,
        .user_data = def.user_data,
    }) catch |err| return status(err);
    return .ok;
}

export fn fx_physics3d_body_destroy(w: *World, body: p.BodyId) void {
    w.world.destroyBody(body);
}

export fn fx_physics3d_body_count(w: *const World) usize {
    return w.world.bodyCount();
}

export fn fx_physics3d_body_get(w: *World, body: p.BodyId, out: *BodyState) bool {
    const b = w.world.body(body) orelse return false;
    out.* = .{
        .transform = cTransform(b.transform),
        .center = b.center,
        .local_center = b.local_center,
        .linear_velocity = b.linear_velocity,
        .angular_velocity = b.angular_velocity,
        .mass = b.mass,
        .inv_mass = b.inv_mass,
        .type = @backingInt(b.type),
        .shape_count = b.shape_count,
        .awake = b.awake,
        .user_data = b.user_data,
    };
    return true;
}

export fn fx_physics3d_body_transforms(w: *World, bodies: [*]const p.BodyId, count: usize, out: [*]Transform) usize {
    var alive: usize = 0;
    for (bodies[0..count], out[0..count]) |handle, *t| {
        const b = w.world.body(handle) orelse continue;
        t.* = cTransform(b.transform);
        alive += 1;
    }
    return alive;
}

export fn fx_physics3d_body_set_transform(w: *World, body: p.BodyId, position: Vec3, rotation: Quat) void {
    w.world.setTransform(body, position, quat(rotation));
}

/// The body a handle names, for the calls that change one.
fn live(w: *World, body: p.BodyId) ?*p.Body {
    return w.world.body(body);
}

export fn fx_physics3d_body_set_linear_velocity(w: *World, body: p.BodyId, v: Vec3) void {
    if (live(w, body)) |b| b.setLinearVelocity(v);
}

export fn fx_physics3d_body_set_angular_velocity(w: *World, body: p.BodyId, v: Vec3) void {
    if (live(w, body)) |b| b.setAngularVelocity(v);
}

export fn fx_physics3d_body_apply_force(w: *World, body: p.BodyId, force: Vec3, point: Vec3) void {
    if (live(w, body)) |b| b.applyForce(force, point);
}

export fn fx_physics3d_body_apply_force_to_center(w: *World, body: p.BodyId, force: Vec3) void {
    if (live(w, body)) |b| b.applyForceToCenter(force);
}

export fn fx_physics3d_body_apply_torque(w: *World, body: p.BodyId, torque: Vec3) void {
    if (live(w, body)) |b| b.applyTorque(torque);
}

export fn fx_physics3d_body_apply_impulse(w: *World, body: p.BodyId, impulse: Vec3, point: Vec3) void {
    if (live(w, body)) |b| b.applyImpulse(impulse, point);
}

export fn fx_physics3d_body_apply_impulse_to_center(w: *World, body: p.BodyId, impulse: Vec3) void {
    if (live(w, body)) |b| b.applyImpulseToCenter(impulse);
}

export fn fx_physics3d_body_apply_angular_impulse(w: *World, body: p.BodyId, impulse: Vec3) void {
    if (live(w, body)) |b| b.applyAngularImpulse(impulse);
}

export fn fx_physics3d_body_wake(w: *World, body: p.BodyId) void {
    if (live(w, body)) |b| b.wake();
}

export fn fx_physics3d_body_update_mass(w: *World, body: p.BodyId) void {
    w.world.updateMass(body);
}

export fn fx_physics3d_body_set_damping(world: *World, body: p.BodyId, linear: f32, angular: f32) void {
    const held = live(world, body) orelse return;
    held.linear_damping = linear;
    held.angular_damping = angular;
}

export fn fx_physics3d_body_set_gravity_scale(world: *World, body: p.BodyId, scale: f32) void {
    const held = live(world, body) orelse return;
    held.gravity_scale = scale;
    held.wake();
}

export fn fx_physics3d_body_set_allow_sleep(world: *World, body: p.BodyId, allow: bool) void {
    const held = live(world, body) orelse return;
    held.allow_sleep = allow;
    held.wake();
}

export fn fx_physics3d_body_set_lock_rotation(world: *World, body: p.BodyId, lock: bool) void {
    const held = live(world, body) orelse return;
    held.lock_rotation = lock;
    if (lock) held.angular_velocity = .zero;
    world.world.updateMass(body);
    held.wake();
}

export fn fx_physics3d_body_shapes(world: *World, body: p.BodyId, out: [*]p.ShapeId, capacity: usize) usize {
    const held = live(world, body) orelse return 0;
    var written: usize = 0;
    var cursor = held.first_shape;
    while (written < capacity) {
        const entry = world.world.shape(cursor) orelse break;
        out[written] = cursor;
        written += 1;
        cursor = entry.next;
    }
    return written;
}

export fn fx_physics3d_collision_exception_add(w: *World, a: p.BodyId, b: p.BodyId) Status {
    w.world.addCollisionException(a, b) catch |err| return status(err);
    return .ok;
}

export fn fx_physics3d_collision_exception_remove(w: *World, a: p.BodyId, b: p.BodyId) void {
    w.world.removeCollisionException(a, b);
}

export fn fx_physics3d_shape_def_init(out: *ShapeDef, g: Geometry) void {
    const s: p.Shape = .{ .geometry = geometry(g) };
    out.* = .{
        .geometry = g,
        .offset = cTransform(s.offset),
        .material = .{ .friction = s.material.friction, .restitution = s.material.restitution, .density = s.material.density },
        .filter = .{ .layer = s.filter.layer, .mask = s.filter.mask },
        .sensor = s.sensor,
        .user_data = s.user_data,
    };
}

export fn fx_physics3d_shape_add(w: *World, body: p.BodyId, def: *const ShapeDef, out: ?*p.ShapeId) Status {
    const handle = w.world.addShape(body, .{
        .geometry = geometry(def.geometry),
        .offset = transform(def.offset),
        .material = .{ .friction = def.material.friction, .restitution = def.material.restitution, .density = def.material.density },
        .filter = .{ .layer = def.filter.layer, .mask = def.filter.mask },
        .sensor = def.sensor,
        .user_data = def.user_data,
    }) catch |err| return status(err);
    if (out) |o| o.* = handle;
    return .ok;
}

export fn fx_physics3d_shape_remove(w: *World, shape: p.ShapeId) void {
    w.world.removeShape(shape);
}

export fn fx_physics3d_shape_count(w: *const World) usize {
    return w.world.shapeCount();
}

export fn fx_physics3d_shape_get(w: *World, shape: p.ShapeId, def: ?*ShapeDef, body: ?*p.BodyId, placed: ?*Transform) bool {
    const e = w.world.shape(shape) orelse return false;
    const s = e.def;
    if (def) |d| d.* = .{
        .geometry = cGeometry(s.geometry),
        .offset = cTransform(s.offset),
        .material = .{ .friction = s.material.friction, .restitution = s.material.restitution, .density = s.material.density },
        .filter = .{ .layer = s.filter.layer, .mask = s.filter.mask },
        .sensor = s.sensor,
        .user_data = s.user_data,
    };
    if (body) |b| b.* = e.body;
    if (placed) |t| t.* = cTransform(w.world.shapeTransform(e));
    return true;
}

export fn fx_physics3d_joint_def_init(out: *JointDef, a: p.BodyId, b: p.BodyId) void {
    const d: p.JointDef = .{ .body_a = a, .body_b = b };
    const free: p.joint.Range = .{};
    out.* = .{
        .body_a = a,
        .body_b = b,
        .frame_a = cTransform(d.frame_a),
        .frame_b = cTransform(d.frame_b),
        .kind = @backingInt(d.kind),
        .limit_swing = d.swing != null,
        .limit_twist = d.twist != null,
        .collide = d.collide,
        .swing = std.math.pi,
        .twist = .{ .lower = free.lower, .upper = free.upper },
    };
}

export fn fx_physics3d_frames_at(a: Transform, b: Transform, at: Transform, frame_a: *Transform, frame_b: *Transform) void {
    const frames = p.joint.framesAt(transform(a), transform(b), transform(at));
    frame_a.* = cTransform(frames[0]);
    frame_b.* = cTransform(frames[1]);
}

export fn fx_physics3d_joint_create(w: *World, def: *const JointDef, out: *p.JointId) Status {
    out.* = w.world.createJoint(.{
        .body_a = def.body_a,
        .body_b = def.body_b,
        .frame_a = transform(def.frame_a),
        .frame_b = transform(def.frame_b),
        .kind = @fromBackingInt(@intCast(def.kind)),
        .swing = if (def.limit_swing) def.swing else null,
        .twist = if (def.limit_twist) .{ .lower = def.twist.lower, .upper = def.twist.upper } else null,
        .collide = def.collide,
    }) catch |err| return status(err);
    return .ok;
}

export fn fx_physics3d_joint_destroy(w: *World, joint: p.JointId) void {
    w.world.destroyJoint(joint);
}

export fn fx_physics3d_joint_count(w: *const World) usize {
    return w.world.jointCount();
}

/// The last step's events, laid out for C once a step.
fn events(w: *World) void {
    if (w.events_of == w.world.step_count) return;
    for ([_]struct { []const p.ContactEvent, *std.ArrayList(ContactEvent) }{
        .{ w.world.beginEvents(), &w.begin },
        .{ w.world.endEvents(), &w.end },
    }) |pair| {
        pair[1].clearRetainingCapacity();
        // Out of memory, the list is empty: the events are said only once.
        pair[1].ensureTotalCapacity(gpa, pair[0].len) catch continue;
        for (pair[0]) |e| pair[1].appendAssumeCapacity(.{ .shape_a = e.shape_a, .shape_b = e.shape_b, .body_a = e.body_a, .body_b = e.body_b, .sensor = e.sensor });
    }
    w.events_of = w.world.step_count;
}

export fn fx_physics3d_begin_events(w: *World, count: *usize) [*]const ContactEvent {
    events(w);
    count.* = w.begin.items.len;
    return w.begin.items.ptr;
}

export fn fx_physics3d_end_events(w: *World, count: *usize) [*]const ContactEvent {
    events(w);
    count.* = w.end.items.len;
    return w.end.items.ptr;
}

export fn fx_physics3d_touching_count(w: *const World) usize {
    return w.world.touchingCount();
}

export fn fx_physics3d_awake_count(w: *World) usize {
    return w.world.awakeCount();
}

export fn fx_physics3d_query_filter_init(out: *QueryFilter) void {
    const f: p.QueryFilter = .{};
    out.* = .{ .mask = f.mask, .sensors = f.sensors, .margin = f.margin, .ignore = f.ignore };
}

export fn fx_physics3d_cast_ray(w: *World, origin: Vec3, translation: Vec3, filter: ?*const QueryFilter, out: ?*RayHit) bool {
    const hit = w.world.castRay(origin, translation, queryFilter(filter)) orelse return false;
    if (out) |o| o.* = rayHit(hit);
    return true;
}

export fn fx_physics3d_cast_ray_all(w: *World, origin: Vec3, translation: Vec3, filter: ?*const QueryFilter, out: [*]RayHit, capacity: usize) usize {
    w.ray_hits.resize(gpa, capacity) catch return 0;
    const found = w.world.castRayAll(origin, translation, queryFilter(filter), w.ray_hits.items);
    for (found, out) |h, *o| o.* = rayHit(h);
    return found.len;
}

export fn fx_physics3d_cast_shape(w: *World, g: *const Geometry, xf: Transform, translation: Vec3, filter: ?*const QueryFilter, out: ?*ShapeHit) bool {
    const hit = w.world.castShape(geometry(g.*), transform(xf), translation, queryFilter(filter)) orelse return false;
    if (out) |o| o.* = .{ .shape = hit.shape, .body = hit.body, .point = hit.point, .normal = hit.normal, .fraction = hit.fraction, .initially_overlapping = hit.initially_overlapping };
    return true;
}

export fn fx_physics3d_overlap_shape(w: *World, g: *const Geometry, xf: Transform, filter: ?*const QueryFilter, out: [*]p.ShapeId, capacity: usize) usize {
    return w.world.overlapShape(geometry(g.*), transform(xf), queryFilter(filter), out[0..capacity]).len;
}

export fn fx_physics3d_penetrations(w: *World, g: *const Geometry, xf: Transform, filter: ?*const QueryFilter, out: [*]Penetration, capacity: usize) usize {
    w.penetrations.resize(gpa, capacity) catch return 0;
    const found = w.world.penetrations(geometry(g.*), transform(xf), queryFilter(filter), w.penetrations.items);
    for (found, out) |h, *o| o.* = .{ .shape = h.shape, .body = h.body, .normal = h.normal, .point = h.point, .depth = h.depth };
    return found.len;
}

export fn fx_physics3d_overlap_point(w: *World, point: Vec3, filter: ?*const QueryFilter, out: [*]p.ShapeId, capacity: usize) usize {
    return w.world.overlapPoint(point, queryFilter(filter), out[0..capacity]).len;
}

export fn fx_physics3d_overlap_aabb(w: *World, box: Aabb, filter: ?*const QueryFilter, out: [*]p.ShapeId, capacity: usize) usize {
    return w.world.overlapAabb(.{ .min = box.min, .max = box.max }, queryFilter(filter), out[0..capacity]).len;
}

// ---- Tests ----------------------------------------------------------------

const testing = std.testing;

fn ok(s: anytype) !void {
    try testing.expect(s == 0);
}

test "the mirrors are the header's layouts" {
    const h = @import("fluxion_physics3d_h");
    inline for (.{
        .{ Transform, h.fx_physics3d_transform },      .{ Aabb, h.fx_physics3d_aabb },
        .{ Settings, h.fx_physics3d_settings },        .{ BodyDef, h.fx_physics3d_body_def },
        .{ BodyState, h.fx_physics3d_body_state },     .{ ShapeDef, h.fx_physics3d_shape_def },
        .{ JointDef, h.fx_physics3d_joint_def },       .{ ContactEvent, h.fx_physics3d_contact_event },
        .{ QueryFilter, h.fx_physics3d_query_filter }, .{ RayHit, h.fx_physics3d_ray_hit },
        .{ ShapeHit, h.fx_physics3d_shape_hit },       .{ Penetration, h.fx_physics3d_penetration },
    }) |pair| {
        try testing.expectEqual(@sizeOf(pair[1]), @sizeOf(pair[0]));
        inline for (@typeInfo(pair[0]).@"struct".field_names) |name| try testing.expectEqual(@offsetOf(pair[1], name), @offsetOf(pair[0], name));
    }
    // Its union is anonymous in C.
    try testing.expectEqual(@sizeOf(h.fx_physics3d_geometry), @sizeOf(Geometry));
    try testing.expectEqual(@sizeOf(h.fx_physics3d_geometry) - @sizeOf(@TypeOf(@as(Geometry, undefined).u)), @offsetOf(Geometry, "u"));
}

// A heap of crates, a ball, a capsule and a hull on a ground, two of them
// on a hinge, stepped through the header and through the Zig API: every
// body's place, to the bit, and what a ray finds.
test "the C API steps as the Zig one does" {
    const h = @import("fluxion_physics3d_h");
    const corners = [_]Vec3{ .init(-0.4, -0.3, -0.4), .init(0.4, -0.3, -0.4), .init(0, -0.3, 0.5), .init(0, 0.5, 0) };
    const hull: *p.Hull = blk: {
        var out: ?*h.fx_physics3d_hull = null;
        try ok(h.fx_physics3d_hull_create(@ptrCast(&corners), corners.len, &out));
        break :blk @ptrCast(@alignCast(out.?));
    };
    defer fx_physics3d_hull_destroy(hull);

    const Place = struct { p: Vec3, half: Vec3 };
    var places: [12]Place = undefined;
    for (&places, 0..) |*pl, i| pl.* = .{
        .p = .init(@as(f32, @floatFromInt(i % 3)) * 1.1 - 1.1, 0.6 + @as(f32, @floatFromInt(i / 3)) * 1.05, @as(f32, @floatFromInt(i % 2)) * 0.2),
        .half = .init(0.5, 0.5, 0.5),
    };

    // Through the header.
    var cw: ?*h.fx_physics3d_world = null;
    try ok(h.fx_physics3d_world_create(null, &cw));
    defer h.fx_physics3d_world_destroy(cw);
    var cbodies: [16]h.fx_physics3d_body = undefined;
    var def: h.fx_physics3d_body_def = undefined;
    h.fx_physics3d_body_def_init(&def);
    def.type = h.FX_PHYSICS3D_STATIC;
    var ground: h.fx_physics3d_body = 0;
    try ok(h.fx_physics3d_body_create(cw, &def, &ground));
    var sd: h.fx_physics3d_shape_def = undefined;
    h.fx_physics3d_shape_def_init(&sd, h.fx_physics3d_box(.{ .x = 20, .y = 0.1, .z = 20 }));
    try ok(h.fx_physics3d_shape_add(cw, ground, &sd, null));
    def.type = h.FX_PHYSICS3D_DYNAMIC;
    for (places, 0..) |pl, i| {
        def.position = .{ .x = pl.p.x, .y = pl.p.y, .z = pl.p.z };
        try ok(h.fx_physics3d_body_create(cw, &def, &cbodies[i]));
        h.fx_physics3d_shape_def_init(&sd, h.fx_physics3d_box(.{ .x = pl.half.x, .y = pl.half.y, .z = pl.half.z }));
        try ok(h.fx_physics3d_shape_add(cw, cbodies[i], &sd, null));
    }
    const extras = [_]h.fx_physics3d_geometry{ h.fx_physics3d_sphere(0.4), h.fx_physics3d_capsule(0.3, 0.25), h.fx_physics3d_hull_geometry(@ptrCast(hull)), h.fx_physics3d_cylinder(0.3, 0.3) };
    for (extras, 12..) |g, i| {
        def.position = .{ .x = 3 + @as(f32, @floatFromInt(i - 12)) * 1.2, .y = 2, .z = 0 };
        def.angular_velocity = .{ .x = 0.5, .y = 1, .z = 0 };
        try ok(h.fx_physics3d_body_create(cw, &def, &cbodies[i]));
        h.fx_physics3d_shape_def_init(&sd, g);
        sd.material.restitution = 0.3;
        try ok(h.fx_physics3d_shape_add(cw, cbodies[i], &sd, null));
    }
    var jd: h.fx_physics3d_joint_def = undefined;
    h.fx_physics3d_joint_def_init(&jd, cbodies[14], cbodies[15]);
    jd.kind = h.FX_PHYSICS3D_HINGE;
    jd.frame_a.position = .{ .x = 0.6, .y = 0, .z = 0 };
    jd.frame_b.position = .{ .x = -0.6, .y = 0, .z = 0 };
    jd.limit_twist = true;
    jd.twist = .{ .lower = -0.5, .upper = 0.5 };
    var cjoint: h.fx_physics3d_joint = 0;
    try ok(h.fx_physics3d_joint_create(cw, &jd, &cjoint));

    // Through Zig.
    var zw: p.World = .init(testing.allocator, .{});
    defer zw.deinit();
    var zbodies: [16]p.BodyId = undefined;
    const zground = try zw.createBody(.{ .type = .static });
    _ = try zw.addShape(zground, .box(.init(20, 0.1, 20)));
    for (places, 0..) |pl, i| {
        zbodies[i] = try zw.createBody(.{ .position = pl.p });
        _ = try zw.addShape(zbodies[i], .box(pl.half));
    }
    for (extras, 12..) |g, i| {
        zbodies[i] = try zw.createBody(.{ .position = .init(3 + @as(f32, @floatFromInt(i - 12)) * 1.2, 2, 0), .angular_velocity = .init(0.5, 1, 0) });
        _ = try zw.addShape(zbodies[i], .{ .geometry = geometry(@as(*const Geometry, @ptrCast(&g)).*), .material = .{ .restitution = 0.3 } });
    }
    _ = try zw.createJoint(.{ .body_a = zbodies[14], .body_b = zbodies[15], .kind = .hinge, .frame_a = .at(.init(0.6, 0, 0)), .frame_b = .at(.init(-0.6, 0, 0)), .twist = .{ .lower = -0.5, .upper = 0.5 } });

    var began: usize = 0;
    for (0..240) |_| {
        try ok(h.fx_physics3d_world_step(cw, 1.0 / 60.0));
        try zw.step(1.0 / 60.0);
        var n: usize = 0;
        _ = h.fx_physics3d_begin_events(cw, &n);
        try testing.expectEqual(zw.beginEvents().len, n);
        began += n;
    }
    try testing.expect(began > 0);
    var placed: [16]h.fx_physics3d_transform = undefined;
    try testing.expectEqual(16, h.fx_physics3d_body_transforms(cw, &cbodies, 16, &placed));
    for (zbodies, placed) |zb, c| {
        try testing.expectEqual(cTransform(zw.body(zb).?.transform), @as(*const Transform, @ptrCast(&c)).*);
    }
    try testing.expectEqual(zw.awakeCount(), h.fx_physics3d_awake_count(cw));
    try testing.expectEqual(zw.touchingCount(), h.fx_physics3d_touching_count(cw));

    var hit: h.fx_physics3d_ray_hit = undefined;
    try testing.expect(h.fx_physics3d_cast_ray(cw, .{ .x = 0, .y = 10, .z = 0 }, .{ .x = 0, .y = -20, .z = 0 }, null, &hit));
    const zhit = zw.castRay(.init(0, 10, 0), .init(0, -20, 0), .{}).?;
    try testing.expectEqual(rayHit(zhit), @as(*const RayHit, @ptrCast(&hit)).*);
}
