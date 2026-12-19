// SPDX-License-Identifier: MIT OR Apache-2.0

//! Space, timed: a step at a hundred, a thousand and ten thousand bodies;
//! the broad phase and the narrow phase of the same heaps on their own;
//! rays, shape casts and penetrations against a level of triangles; and
//! stacks, for how long they take and whether they stand.
//!
//!   zig build bench                              timings, printed
//!   zig build bench -- --out physics3d.json      and written as fluxion-bench-v1
//!   zig build bench -- --only step --rounds 5    some of them, fewer times
//!
//! Every scene is built from a fixed seed. A heap is let fall and settle
//! once; every round builds it again where it settled, steps it a few times
//! untimed so the contacts have their impulses, and times a run of steps -
//! the figure is per step. Each round repeats until it has taken at least
//! 30 ms; median and 95th percentile of the rounds. A step runs on the
//! calling thread: this library has no workers.

const std = @import("std");
const builtin = @import("builtin");
const physics = @import("fluxion_physics3d");

const Allocator = std.mem.Allocator;
const Io = std.Io;
const World = physics.World;
const Vec3 = physics.Vec3;
const Quat = physics.Quat;
const Transform = physics.Transform;
const Aabb = physics.Aabb;
const Geometry = physics.Geometry;
const collide = physics.collide;

const dt: f32 = 1.0 / 60.0;
const seed = 0x5eed_3d;
/// Steps a heap falls and settles, once.
const settle_steps = 180;
/// Steps before the clock starts, from the settled places.
const warm_steps = 5;
/// Steps timed per operation.
const timed_steps = 10;

pub fn main(init: std.process.Init) !void {
    const gpa = init.gpa;
    const io = init.io;
    const arena = init.arena.allocator();
    const args = try init.minimal.args.toSlice(arena);

    var options: Options = .{};
    var out_path: ?[]const u8 = null;
    var i: usize = 1;
    while (i < args.len) : (i += 1) {
        const a = args[i];
        const value = if (i + 1 < args.len) args[i + 1] else "";
        if (std.mem.eql(u8, a, "--out")) {
            out_path = value;
            i += 1;
        } else if (std.mem.eql(u8, a, "--only")) {
            options.only = value;
            i += 1;
        } else if (std.mem.eql(u8, a, "--rounds")) {
            options.rounds = std.math.clamp(try std.fmt.parseInt(usize, value, 10), 1, max_rounds);
            i += 1;
        } else if (std.mem.eql(u8, a, "--quick")) {
            options.rounds = 5;
        } else {
            std.debug.print("unknown argument: {s}\n", .{a});
            return error.BadArgument;
        }
    }

    var stdout_buffer: [4096]u8 = undefined;
    var stdout: Io.File.Writer = .init(.stdout(), io, &stdout_buffer);
    const out = &stdout.interface;
    defer out.flush() catch {};

    var report: Report = .{ .gpa = arena, .out = out, .options = options };
    try out.print("{s:<34}{s:>12}{s:>12}{s:>8}  {s}\n", .{ "case", "median", "p95", "spread", "figures" });

    // ------------------------------------------------------------- steps
    // Boxes, balls, capsules and cylinders heaped in a bin, never asleep.
    const sizes = [_]struct { n: usize, label: []const u8 }{
        .{ .n = 100, .label = "100" }, .{ .n = 1000, .label = "1k" }, .{ .n = 10_000, .label = "10k" },
    };
    var settled: [sizes.len][]const BodyState = undefined;
    for (sizes, &settled) |size, *states| {
        const wanted = report.wants(try std.fmt.allocPrint(arena, "step-pile-{s}", .{size.label})) or
            report.wants(try std.fmt.allocPrint(arena, "broadphase-tree-{s}", .{size.label})) or
            report.wants(try std.fmt.allocPrint(arena, "narrowphase-pairs-{s}", .{size.label}));
        states.* = if (wanted) try settle(arena, gpa, size.n) else &.{};
    }

    for (sizes, settled) |size, states| {
        const name = try std.fmt.allocPrint(arena, "step-pile-{s}", .{size.label});
        if (!report.wants(name)) continue;
        const initial: StepCase = .{ .gpa = gpa, .scene = .{ .pile = states } };
        const t = perStep(try timeWithSetup(io, options.rounds, initial, StepCase.setup, StepCase.run, StepCase.teardown), timed_steps);
        const facts = try sceneFacts(gpa, initial.scene);
        try report.add(name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"touching\": {d}, \"steps_per_s\": {d:.1}, \"ns_per_body\": {d:.1}", .{
            size.n, facts.touching, perSecond(t, 1), nsPer(t, size.n),
        }));
    }

    // The broad phase and the narrow phase of the same heaps, on their own:
    // each moving shape's box asked of a tree of all of them, as a step
    // does, and every pair found put through the same pairing.
    for (sizes[1..], settled[1..]) |size, states| {
        const broad_name = try std.fmt.allocPrint(arena, "broadphase-tree-{s}", .{size.label});
        const narrow_name = try std.fmt.allocPrint(arena, "narrowphase-pairs-{s}", .{size.label});
        if (!report.wants(broad_name) and !report.wants(narrow_name)) continue;
        var phases = try Phases.init(gpa, states);
        defer phases.deinit();
        if (report.wants(broad_name)) {
            const t = try timeRepeated(io, options.rounds, &phases, Phases.broad);
            try report.add(broad_name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"shapes\": {d}, \"pairs\": {d}, \"tree_height\": {d}, \"ns_per_shape\": {d:.1}", .{
                size.n, phases.boxes.len, phases.pairs.items.len, phases.tree.height(), nsPer(t, phases.boxes.len),
            }));
        }
        if (report.wants(narrow_name)) {
            const t = try timeRepeated(io, options.rounds, &phases, Phases.narrow);
            try report.add(narrow_name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"pairs\": {d}, \"touching\": {d}, \"ns_per_pair\": {d:.1}", .{
                size.n, phases.pairs.items.len, phases.touching, nsPer(t, phases.pairs.items.len),
            }));
        }
    }

    // ------------------------------------------------------------- the level
    // A rolling floor of 32768 triangles, 256 metres across, with 300
    // boxes, balls and capsules landed on it.
    {
        const level = try Level.init(gpa);
        defer level.deinit();

        if (report.wants("step-level-mesh-300")) {
            const initial: StepCase = .{ .gpa = gpa, .scene = .{ .level = &level.mesh } };
            const t = perStep(try timeWithSetup(io, options.rounds, initial, StepCase.setup, StepCase.run, StepCase.teardown), timed_steps);
            try report.add("step-level-mesh-300", t, 0, try std.fmt.allocPrint(arena, "\"triangles\": {d}, \"moving\": {d}, \"steps_per_s\": {d:.1}", .{
                level_triangles, level_movers, perSecond(t, 1),
            }));
        }
        if (report.wants("raycast-level-1000")) {
            const t = try timeRepeated(io, options.rounds, level, Level.rays);
            try report.add("raycast-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"hits\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
        if (report.wants("shapecast-level-1000")) {
            const t = try timeRepeated(io, options.rounds, level, Level.casts);
            try report.add("shapecast-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"hits\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
        if (report.wants("penetrations-level-1000")) {
            const t = try timeRepeated(io, options.rounds, level, Level.penetrations);
            try report.add("penetrations-level-1000", t, 0, try std.fmt.allocPrint(arena, "\"queries\": {d}, \"found\": {d}, \"ns_per_query\": {d:.1}, \"queries_per_s\": {d:.0}", .{
                level_queries, level.hits, nsPer(t, level_queries), perSecond(t, level_queries),
            }));
        }
    }

    // ------------------------------------------------------------- stacks
    // Five seconds of a pyramid and of a tower of boxes, from the start.
    for ([_]Stack{ .{ .kind = .pyramid, .size = 10 }, .{ .kind = .tower, .size = 20 } }) |stack| {
        const name = try std.fmt.allocPrint(arena, "stack-{s}-{d}", .{ @tagName(stack.kind), stack.size });
        if (!report.wants(name)) continue;
        const initial: StackCase = .{ .gpa = gpa, .stack = stack };
        const t = perStep(try timeWithSetup(io, options.rounds, initial, StackCase.setup, StackCase.run, StackCase.teardown), StackCase.steps);
        var probe = initial;
        try probe.setup();
        try probe.run();
        const outcome = probe.outcome();
        probe.teardown();
        try report.add(name, t, 0, try std.fmt.allocPrint(arena, "\"bodies\": {d}, \"steps\": {d}, \"top_drift_m\": {d:.4}, \"top_sink_m\": {d:.4}, \"awake_at_end\": {d}, \"steps_per_s\": {d:.1}", .{
            stack.bodies(), StackCase.steps, outcome.drift, outcome.sink, outcome.awake, perSecond(t, 1),
        }));
    }

    if (out_path) |path| try report.write(io, path, "physics3d");
}

// -------------------------------------------------------------------------
// Scenes
// -------------------------------------------------------------------------

const Scene = union(enum) {
    /// A heap in a bin, its bodies where they settled.
    pile: []const BodyState,
    /// The level's floor, and its bodies dropped on it.
    level: *const physics.Mesh,
};

const BodyState = struct {
    position: Vec3,
    rotation: Quat,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
};

fn randomAxis(random: std.Random) Vec3 {
    return Vec3.init(random.float(f32) * 2 - 1, random.float(f32) * 2 - 1, random.float(f32) * 2 - 1).add(.init(0, 0.01, 0)).norm();
}

/// A bin as wide as the heap needs, and the heap above it in layers: boxes,
/// balls, capsules and cylinders in turn, sizes and turns from the seed -
/// or, given `states`, each body where that says instead.
fn buildPile(world: *World, n: usize, states: ?[]const BodyState, ids: ?[]physics.BodyId) !void {
    const across: usize = @max(4, @as(usize, @intFromFloat(@ceil(std.math.cbrt(@as(f32, @floatFromInt(n))) * 1.6))));
    const half_width = @as(f32, @floatFromInt(across)) * 0.5;
    const floor = try world.createBody(.{ .type = .static, .position = .init(0, -0.5, 0) });
    _ = try world.addShape(floor, .box(.init(half_width + 2, 0.5, half_width + 2)));
    const layers = (n + across * across - 1) / (across * across);
    const height = @as(f32, @floatFromInt(layers)) * 1.0 + 4;
    for ([_][2]f32{ .{ -1, 0 }, .{ 1, 0 }, .{ 0, -1 }, .{ 0, 1 } }) |side| {
        const wall = try world.createBody(.{ .type = .static, .position = .init(side[0] * (half_width + 0.5), height / 2, side[1] * (half_width + 0.5)) });
        const half: Vec3 = if (side[0] != 0) .init(0.5, height / 2, half_width + 1) else .init(half_width + 1, height / 2, 0.5);
        _ = try world.addShape(wall, .box(half));
    }

    var prng: std.Random.DefaultPrng = .init(seed);
    const random = prng.random();
    for (0..n) |k| {
        const layer = k / (across * across);
        const row = (k / across) % across;
        const column = k % across;
        var def: physics.BodyDef = .{
            .position = .init(
                (@as(f32, @floatFromInt(column)) - @as(f32, @floatFromInt(across)) / 2 + 0.5) * 1.0 + random.float(f32) * 0.1,
                1 + @as(f32, @floatFromInt(layer)) * 1.0,
                (@as(f32, @floatFromInt(row)) - @as(f32, @floatFromInt(across)) / 2 + 0.5) * 1.0 + random.float(f32) * 0.1,
            ),
            .rotation = .fromAxisAngle(randomAxis(random), random.float(f32) * 3),
        };
        if (states) |all| {
            def.position = all[k].position;
            def.rotation = all[k].rotation;
            def.linear_velocity = all[k].linear_velocity;
            def.angular_velocity = all[k].angular_velocity;
        }
        const b = try world.createBody(def);
        if (ids) |out| out[k] = b;
        const size = 0.25 + random.float(f32) * 0.15;
        switch (k % 4) {
            0 => _ = try world.addShape(b, .box(.init(size, size * 0.8, size * 0.9))),
            1 => _ = try world.addShape(b, .sphere(size)),
            2 => _ = try world.addShape(b, .capsule(size * 0.6, size * 0.6)),
            else => _ = try world.addShape(b, .cylinder(size * 0.7, size)),
        }
    }
}

/// A heap of `n` let fall into its bin and settle, with sleep off; its
/// bodies' states at the end, in the order they were made.
fn settle(arena: Allocator, gpa: Allocator, n: usize) ![]const BodyState {
    var world: World = .init(gpa, .{ .enable_sleep = false });
    defer world.deinit();
    const ids = try gpa.alloc(physics.BodyId, n);
    defer gpa.free(ids);
    try buildPile(&world, n, null, ids);
    for (0..settle_steps) |_| try world.step(dt);
    const states = try arena.alloc(BodyState, n);
    for (states, ids) |*state, id| {
        const b = world.body(id).?;
        state.* = .{ .position = b.position(), .rotation = b.rotation(), .linear_velocity = b.linear_velocity, .angular_velocity = b.angular_velocity };
    }
    return states;
}

const level_quads = 128;
const level_spacing = 2.0;
const level_triangles = level_quads * level_quads * 2;
const level_movers = 300;
const level_queries = 1000;

fn levelHeight(x: f32, z: f32) f32 {
    return 1.5 * @sin(x * 0.07) * @cos(z * 0.05) + 0.5 * @sin((x + z) * 0.21);
}

/// A rolling floor of triangles, 256 metres across, centred on nought.
fn buildFloor(gpa: Allocator) !physics.Mesh {
    const side = level_quads + 1;
    const vertices = try gpa.alloc(Vec3, side * side);
    defer gpa.free(vertices);
    const origin = -@as(f32, level_quads) * level_spacing / 2;
    for (0..side) |zi| for (0..side) |xi| {
        const x = origin + @as(f32, @floatFromInt(xi)) * level_spacing;
        const z = origin + @as(f32, @floatFromInt(zi)) * level_spacing;
        vertices[zi * side + xi] = .init(x, levelHeight(x, z), z);
    };
    const indices = try gpa.alloc(u32, level_triangles * 3);
    defer gpa.free(indices);
    var k: usize = 0;
    for (0..level_quads) |zi| for (0..level_quads) |xi| {
        const a: u32 = @intCast(zi * side + xi);
        const b = a + 1;
        const c = a + side;
        const d = c + 1;
        for ([_]u32{ a, c, b, b, c, d }) |v| {
            indices[k] = v;
            k += 1;
        }
    };
    return physics.Mesh.init(gpa, vertices, indices);
}

fn buildLevel(world: *World, floor: *const physics.Mesh) !void {
    const ground = try world.createBody(.{ .type = .static });
    _ = try world.addShape(ground, .{ .geometry = .{ .mesh = floor } });
    var prng: std.Random.DefaultPrng = .init(seed + 1);
    const random = prng.random();
    for (0..level_movers) |k| {
        const x = (random.float(f32) - 0.5) * 200;
        const z = (random.float(f32) - 0.5) * 200;
        const b = try world.createBody(.{ .position = .init(x, levelHeight(x, z) + 1 + random.float(f32), z), .rotation = .fromAxisAngle(randomAxis(random), random.float(f32) * 3) });
        switch (k % 3) {
            0 => _ = try world.addShape(b, .box(.init(0.4, 0.4, 0.4))),
            1 => _ = try world.addShape(b, .sphere(0.4)),
            else => _ = try world.addShape(b, .capsule(0.5, 0.3)),
        }
    }
}

fn buildScene(world: *World, scene: Scene) !void {
    switch (scene) {
        .pile => |states| try buildPile(world, states.len, states, null),
        .level => |floor| try buildLevel(world, floor),
    }
}

/// Every scene's step: built, stepped a little untimed, timed.
const StepCase = struct {
    gpa: Allocator,
    scene: Scene,
    world: World = undefined,

    fn setup(self: *StepCase) !void {
        self.world = .init(self.gpa, .{ .enable_sleep = false });
        try buildScene(&self.world, self.scene);
        const warm: usize = if (self.scene == .level) 60 else warm_steps;
        for (0..warm) |_| try self.world.step(dt);
    }

    fn run(self: *StepCase) !void {
        for (0..timed_steps) |_| try self.world.step(dt);
        std.mem.doNotOptimizeAway(self.world.touchingCount());
    }

    fn teardown(self: *StepCase) void {
        self.world.deinit();
    }
};

fn sceneFacts(gpa: Allocator, scene: Scene) !struct { touching: usize } {
    var probe: StepCase = .{ .gpa = gpa, .scene = scene };
    try probe.setup();
    defer probe.teardown();
    try probe.run();
    return .{ .touching = probe.world.touchingCount() };
}

/// A heap where the timed steps would start, taken apart: every moving
/// shape's geometry, place and box, a tree of their boxes grown as the
/// world grows them, and the pairs a query of each finds.
const Phases = struct {
    gpa: Allocator,
    boxes: []Aabb,
    geometries: []Geometry,
    transforms: []Transform,
    tree: physics.Tree = .empty,
    pairs: std.ArrayList([2]u32) = .empty,
    touching: usize = 0,

    fn init(gpa: Allocator, states: []const BodyState) !Phases {
        var world: World = .init(gpa, .{ .enable_sleep = false });
        defer world.deinit();
        try buildPile(&world, states.len, states, null);
        for (0..warm_steps) |_| try world.step(dt);

        var boxes: std.ArrayList(Aabb) = .empty;
        var geometries: std.ArrayList(Geometry) = .empty;
        var transforms: std.ArrayList(Transform) = .empty;
        for (world.shapes.slots.items) |*slot| {
            const entry = &(slot.value orelse continue);
            if (world.bodyConst(entry.body).?.type != .dynamic) continue;
            const xf = world.shapeTransform(entry);
            try boxes.append(gpa, entry.def.geometry.aabb(xf).grow(world.settings.speculative_distance));
            try geometries.append(gpa, entry.def.geometry);
            try transforms.append(gpa, xf);
        }
        var self: Phases = .{
            .gpa = gpa,
            .boxes = try boxes.toOwnedSlice(gpa),
            .geometries = try geometries.toOwnedSlice(gpa),
            .transforms = try transforms.toOwnedSlice(gpa),
        };
        for (self.boxes, 0..) |box, k| _ = try self.tree.insert(gpa, box.grow(world.settings.aabb_margin), @intCast(k));
        try self.broad();
        return self;
    }

    fn deinit(self: *Phases) void {
        self.tree.deinit(self.gpa);
        self.pairs.deinit(self.gpa);
        self.gpa.free(self.boxes);
        self.gpa.free(self.geometries);
        self.gpa.free(self.transforms);
    }

    const Finder = struct {
        phases: *Phases,
        shape: u32,
        failed: bool = false,

        fn visit(self: *Finder, other: u32) bool {
            if (other <= self.shape) return true;
            if (!self.phases.boxes[self.shape].overlaps(self.phases.boxes[other])) return true;
            self.phases.pairs.append(self.phases.gpa, .{ self.shape, other }) catch {
                self.failed = true;
                return false;
            };
            return true;
        }
    };

    fn broad(self: *Phases) !void {
        self.pairs.clearRetainingCapacity();
        for (self.boxes, 0..) |box, k| {
            var finder: Finder = .{ .phases = self, .shape = @intCast(k) };
            self.tree.query(box, &finder, Finder.visit);
            if (finder.failed) return error.OutOfMemory;
        }
        std.mem.doNotOptimizeAway(self.pairs.items.ptr);
    }

    fn narrow(self: *Phases) !void {
        var touching: usize = 0;
        for (self.pairs.items) |pair| {
            var store_a: collide.Storage = .{};
            var store_b: collide.Storage = .{};
            const sa = collide.solidOf(self.geometries[pair[0]], self.transforms[pair[0]], &store_a).?;
            const sb = collide.solidOf(self.geometries[pair[1]], self.transforms[pair[1]], &store_b).?;
            const m = collide.collide(sa, sb, 0.04);
            touching += @intFromBool(m.count != 0);
            std.mem.doNotOptimizeAway(m);
        }
        self.touching = touching;
    }
};

/// The level, landed, and a thousand queries from the seed.
const Level = struct {
    gpa: Allocator,
    mesh: physics.Mesh,
    world: World,
    origins: [level_queries]Vec3 = undefined,
    paths: [level_queries]Vec3 = undefined,
    hits: usize = 0,

    /// Made in place: the world keeps a pointer to the mesh.
    fn init(gpa: Allocator) !*Level {
        const self = try gpa.create(Level);
        errdefer gpa.destroy(self);
        self.* = .{ .gpa = gpa, .mesh = try buildFloor(gpa), .world = .init(gpa, .{}) };
        try buildLevel(&self.world, &self.mesh);
        for (0..60) |_| try self.world.step(dt);
        var prng: std.Random.DefaultPrng = .init(seed + 2);
        const random = prng.random();
        for (&self.origins, &self.paths) |*o, *p| {
            const x = (random.float(f32) - 0.5) * 200;
            const z = (random.float(f32) - 0.5) * 200;
            o.* = .init(x, levelHeight(x, z) + 2 + random.float(f32) * 3, z);
            p.* = .init((random.float(f32) - 0.5) * 20, -10 - random.float(f32) * 10, (random.float(f32) - 0.5) * 20);
        }
        return self;
    }

    fn deinit(self: *Level) void {
        self.world.deinit();
        self.mesh.deinit(self.gpa);
        self.gpa.destroy(self);
    }

    fn rays(self: *Level) !void {
        var hits: usize = 0;
        for (self.origins, self.paths) |o, p| {
            if (self.world.castRay(o, p, .{})) |hit| {
                hits += 1;
                std.mem.doNotOptimizeAway(hit);
            }
        }
        self.hits = hits;
    }

    /// A character's capsule carried along each path.
    fn casts(self: *Level) !void {
        const capsule: Geometry = .{ .capsule = .{ .half_height = 0.6, .radius = 0.3 } };
        var hits: usize = 0;
        for (self.origins, self.paths) |o, p| {
            if (self.world.castShape(capsule, .at(o), p, .{})) |hit| {
                hits += 1;
                std.mem.doNotOptimizeAway(hit);
            }
        }
        self.hits = hits;
    }

    /// The same capsule stood where each path ends, sunk into the floor:
    /// how deep, and which way out, as a character controller asks.
    fn penetrations(self: *Level) !void {
        const capsule: Geometry = .{ .capsule = .{ .half_height = 0.6, .radius = 0.3 } };
        var found: [64]physics.Penetration = undefined;
        var total: usize = 0;
        for (self.origins, self.paths) |o, p| {
            const at = o.add(p.scale(0.5));
            const feet: Vec3 = .init(at.x, levelHeight(at.x, at.z) + 0.8, at.z);
            const got = self.world.penetrations(capsule, .at(feet), .{ .margin = 0.02 }, &found);
            total += got.len;
            std.mem.doNotOptimizeAway(got.ptr);
        }
        self.hits = total;
    }
};

const Stack = struct {
    kind: enum { pyramid, tower },
    size: usize,

    fn bodies(self: Stack) usize {
        return switch (self.kind) {
            .pyramid => self.size * (self.size + 1) / 2,
            .tower => self.size,
        };
    }
};

const StackCase = struct {
    gpa: Allocator,
    stack: Stack,
    world: World = undefined,
    top: physics.BodyId = undefined,
    top_start: Vec3 = .zero,

    /// Five seconds.
    const steps = 300;

    fn setup(self: *StackCase) !void {
        self.world = .init(self.gpa, .{});
        const ground = try self.world.createBody(.{ .type = .static, .position = .init(0, -0.5, 0) });
        _ = try self.world.addShape(ground, .box(.init(40, 0.5, 40)));
        switch (self.stack.kind) {
            .pyramid => {
                const n = self.stack.size;
                for (0..n) |row| {
                    const across = n - row;
                    for (0..across) |k| {
                        const x = (@as(f32, @floatFromInt(k)) - @as(f32, @floatFromInt(across - 1)) / 2) * 1.0;
                        const b = try self.world.createBody(.{ .position = .init(x, 0.5 + @as(f32, @floatFromInt(row)), 0) });
                        _ = try self.world.addShape(b, .{ .geometry = .{ .box = .{ .half = .init(0.5, 0.5, 0.5) } }, .material = .{ .friction = 0.6 } });
                        self.top = b;
                    }
                }
            },
            .tower => for (0..self.stack.size) |row| {
                const b = try self.world.createBody(.{ .position = .init(0, 0.5 + @as(f32, @floatFromInt(row)), 0) });
                _ = try self.world.addShape(b, .{ .geometry = .{ .box = .{ .half = .init(0.5, 0.5, 0.5) } }, .material = .{ .friction = 0.6 } });
                self.top = b;
            },
        }
        self.top_start = self.world.body(self.top).?.position();
    }

    fn run(self: *StackCase) !void {
        for (0..steps) |_| try self.world.step(dt);
        std.mem.doNotOptimizeAway(self.world.touchingCount());
    }

    fn outcome(self: *StackCase) struct { drift: f32, sink: f32, awake: usize } {
        const now = self.world.body(self.top).?.position();
        const dx = now.x - self.top_start.x;
        const dz = now.z - self.top_start.z;
        return .{ .drift = @sqrt(dx * dx + dz * dz), .sink = self.top_start.y - now.y, .awake = self.world.awakeCount() };
    }

    fn teardown(self: *StackCase) void {
        self.world.deinit();
    }
};

/// A timing of operations of `steps` steps, as a timing of one step.
fn perStep(t: Timing, steps: u64) Timing {
    return .{ .ns_median = t.ns_median / steps, .ns_p95 = t.ns_p95 / steps, .iters = t.iters * steps };
}

fn perSecond(t: Timing, n: u64) f64 {
    return @as(f64, @floatFromInt(n)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9);
}

// -------------------------------------------------------------------------
// Timing and the report
// -------------------------------------------------------------------------

const max_rounds = 32;
const round_ns = 30 * std.time.ns_per_ms;

const Options = struct {
    rounds: usize = 9,
    only: ?[]const u8 = null,
};

const Timing = struct {
    ns_median: u64,
    ns_p95: u64,
    iters: u64,
};

fn nanosSince(io: Io, start: Io.Timestamp) u64 {
    const elapsed = start.durationTo(Io.Timestamp.now(io, .awake));
    return @intCast(elapsed.nanoseconds);
}

/// `op` run back to back: enough times a round to take 30 ms, once first
/// to warm up and to find how many that is.
fn timeRepeated(io: Io, rounds: usize, ctx: anytype, comptime op: anytype) !Timing {
    const start = Io.Timestamp.now(io, .awake);
    try op(ctx);
    const once = @max(nanosSince(io, start), 1);
    const reps: u64 = @max(1, round_ns / once);

    var samples: [max_rounds]u64 = undefined;
    for (samples[0..rounds]) |*sample| {
        const t = Io.Timestamp.now(io, .awake);
        for (0..reps) |_| try op(ctx);
        sample.* = nanosSince(io, t) / reps;
    }
    return summarise(samples[0..rounds], reps * rounds);
}

/// `op` timed alone, with `setup` before and `teardown` after each one left
/// out of the clock: for an operation that uses up what it works on.
fn timeWithSetup(
    io: Io,
    rounds: usize,
    initial: anytype,
    comptime setup: anytype,
    comptime op: anytype,
    comptime teardown: anytype,
) !Timing {
    var ctx = initial;
    const once = blk: {
        try setup(&ctx);
        defer teardown(&ctx);
        const t = Io.Timestamp.now(io, .awake);
        try op(&ctx);
        break :blk @max(nanosSince(io, t), 1);
    };
    const reps: u64 = @max(1, round_ns / once);

    var samples: [max_rounds]u64 = undefined;
    for (samples[0..rounds]) |*sample| {
        var total: u64 = 0;
        for (0..reps) |_| {
            try setup(&ctx);
            defer teardown(&ctx);
            const t = Io.Timestamp.now(io, .awake);
            try op(&ctx);
            total += nanosSince(io, t);
        }
        sample.* = total / reps;
    }
    return summarise(samples[0..rounds], reps * rounds);
}

fn summarise(samples: []u64, iters: u64) Timing {
    std.mem.sort(u64, samples, {}, std.sort.asc(u64));
    const p95_index = @min(samples.len - 1, (samples.len * 95 + 99) / 100 - 1);
    return .{ .ns_median = samples[samples.len / 2], .ns_p95 = samples[p95_index], .iters = iters };
}

fn nsPer(t: Timing, n: u64) f64 {
    return @as(f64, @floatFromInt(t.ns_median)) / @as(f64, @floatFromInt(n));
}

fn mbPerSecond(t: Timing, bytes: u64) f64 {
    return @as(f64, @floatFromInt(bytes)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9) / 1e6;
}

fn perEntity(arena: Allocator, t: Timing, n: u64) ![]const u8 {
    const per_second = @as(f64, @floatFromInt(n)) / (@as(f64, @floatFromInt(@max(t.ns_median, 1))) / 1e9);
    return std.fmt.allocPrint(arena, "\"entities\": {d}, \"ns_per_entity\": {d:.2}, \"entities_per_s\": {d:.0}", .{ n, nsPer(t, n), per_second });
}

const Result = struct {
    name: []const u8,
    timing: Timing,
    bytes: u64,
    /// JSON members for `extra`, past `spread_pct`.
    extra: []const u8,
};

const Report = struct {
    gpa: Allocator,
    out: *Io.Writer,
    options: Options,
    results: std.ArrayList(Result) = .empty,

    fn wants(self: *const Report, name: []const u8) bool {
        const o = self.options.only orelse return true;
        return std.mem.indexOf(u8, name, o) != null;
    }

    fn add(self: *Report, name: []const u8, timing: Timing, bytes: u64, extra: []const u8) !void {
        try self.results.append(self.gpa, .{ .name = name, .timing = timing, .bytes = bytes, .extra = extra });
        try self.out.print("{s:<34}{d:>9.3} ms{d:>9.3} ms{d:>7.1}%  {s}\n", .{
            name,
            @as(f64, @floatFromInt(timing.ns_median)) / 1e6,
            @as(f64, @floatFromInt(timing.ns_p95)) / 1e6,
            spreadPct(timing),
            extra,
        });
        try self.out.flush();
    }

    fn write(self: *const Report, io: Io, path: []const u8, lib: []const u8) !void {
        var j: Io.Writer.Allocating = .init(self.gpa);
        defer j.deinit();
        const w = &j.writer;
        try w.print("{{\"schema\": \"fluxion-bench-v1\", \"lib\": \"{s}\", \"machine\": {{\"cpu\": \"{s}\", \"arch\": \"{s}\", \"threads\": {d}}}, \"optimize\": \"{s}\", \"rounds\": {d},\n \"results\": [\n", .{
            lib, builtin.cpu.model.name, @tagName(builtin.cpu.arch), std.Thread.getCpuCount() catch 1, @tagName(builtin.mode), self.options.rounds,
        });
        for (self.results.items, 0..) |r, k| {
            try w.print("  {{\"lib\": \"{s}\", \"case\": \"{s}\", \"better\": \"lower\", \"ns_median\": {d}, \"ns_p95\": {d}, \"bytes\": {d}, \"iters\": {d}, \"extra\": {{\"spread_pct\": {d:.2}{s}{s}}}}}{s}\n", .{
                lib,                 r.name,                             r.timing.ns_median, r.timing.ns_p95,                                 r.bytes, r.timing.iters,
                spreadPct(r.timing), if (r.extra.len != 0) ", " else "", r.extra,            if (k + 1 < self.results.items.len) "," else "",
            });
        }
        try w.writeAll(" ]}\n");
        try Io.Dir.cwd().writeFile(io, .{ .sub_path = path, .data = j.written() });
        try self.out.print("wrote {s}\n", .{path});
    }
};

fn spreadPct(t: Timing) f64 {
    const median: f64 = @floatFromInt(@max(t.ns_median, 1));
    return 100 * (@as(f64, @floatFromInt(t.ns_p95)) - median) / median;
}
