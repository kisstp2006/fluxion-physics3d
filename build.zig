// SPDX-License-Identifier: MIT OR Apache-2.0

const std = @import("std");

const core_dir = "Code/EnginePlugins/Physics3D/";
const test_dir = "UnitTests/EnginePluginsTest/Physics3D/";

pub fn build(b: *std.Build) void {
    const target = b.standardTargetOptions(.{ .default_target = oldestProcessor(b) });
    const optimize = b.standardOptimizeOption(.{});

    const mod = module(b, target, optimize, .exported);

    // zig build test
    const tests = b.addTest(.{ .name = "fluxion-physics3d-tests", .root_module = mod });
    const test_step = b.step("test", "Run the library test suite");
    test_step.dependOn(&b.addRunArtifact(tests).step);

    // The same library for a browser, built as part of the tests: a change
    // that breaks the no-thread, no-operating-system path should fail here,
    // not in a game's web export later.
    const wasm_target = b.resolveTargetQuery(.{ .cpu_arch = .wasm32, .os_tag = .freestanding });
    const wasm = b.addLibrary(.{
        .name = "fluxion-physics3d-wasm",
        .root_module = module(b, wasm_target, .small, .private),
    });
    test_step.dependOn(&wasm.step);

    // zig build bench [-- --out physics3d.json]: steps at several body
    // counts, the broad and narrow phase alone, queries against a level of
    // triangles and stacks, all built from a fixed seed. Always optimised: a
    // debug build's timings say nothing.
    const bench_optimize: std.lang.Optimize = if (optimize == .debug) .fast else optimize;
    const bench = b.addExecutable(.{ .name = "fluxion-physics3d-bench", .root_module = b.createModule(.{
        .root_source_file = b.path("bench/bench.zig"),
        .target = target,
        .optimize = bench_optimize,
        .imports = &.{.{ .name = "fluxion_physics3d", .module = module(b, target, bench_optimize, .private) }},
    }) });
    const run_bench = b.addRunArtifact(bench);
    run_bench.addPassthruArgs();
    b.step("bench", "Time steps, broad and narrow phase, queries and stacks").dependOn(&run_bench.step);

    // The C API (Code/EnginePlugins/Physics3D/): this library exported, as
    // a static and a shared library with its header, for C, C3 and C#.
    const static = cLibrary(b, target, bench_optimize, "fluxion_physics3d_static", .static);
    const shared = cLibrary(b, target, bench_optimize, "fluxion_physics3d", .dynamic);
    const native = b.step("native", "Build the C API as a static and a shared library, with its headers");
    native.dependOn(&b.addInstallArtifact(static, .{}).step);
    if (!target.result.cpu.arch.isWasm()) native.dependOn(&b.addInstallArtifact(shared, .{}).step);
    b.getInstallStep().dependOn(native);
    test_step.dependOn(&cLibrary(b, wasm_target, .small, "fluxion_physics3d_page", .static).step);

    // The exports against the header, through translate-c: its layouts, and
    // the same scene stepped through the C API and the Zig one, to the bit.
    const header = b.addTranslateC(.{ .root_source_file = b.path(core_dir ++ "fluxion_physics3d.h"), .target = target, .optimize = optimize });
    for (cIncludes(b)) |dir| header.addIncludePath(dir);
    const api_tests = b.addTest(.{ .name = "fluxion-physics3d-c-api-tests", .root_module = cModule(b, target, optimize) });
    api_tests.root_module.addImport("fluxion_physics3d_h", header.createModule());
    test_step.dependOn(&b.addRunArtifact(api_tests).step);

    // The header from C.
    const c_test_mod = b.createModule(.{ .target = target, .optimize = optimize, .link_libc = true });
    for (cIncludes(b)) |dir| c_test_mod.addIncludePath(dir);
    c_test_mod.addCSourceFile(.{ .file = b.path(test_dir ++ "physics3d_c.c"), .flags = &.{ "-std=c11", "-Wall", "-Wextra", "-Werror" } });
    c_test_mod.linkLibrary(static);
    const run_c_test = b.addRunArtifact(b.addExecutable(.{ .name = "fluxion-physics3d-c-tests", .root_module = c_test_mod }));
    run_c_test.expectExitCode(0);
    test_step.dependOn(&run_c_test.step);

    // zig build test-c3: the C3 module's tests, against the static library.
    const c3c = b.option([]const u8, "c3c", "Path to the C3 compiler (c3c)") orelse "c3c";
    const c3 = b.addSystemCommand(&.{ c3c, "compile-test", "--test-quiet" });
    c3.addFileArg2(b.path(core_dir ++ "C3/fluxion_physics3d.c3"), .{ .make_absolute = true });
    c3.addFileArg2(b.path(test_dir ++ "fluxion_physics3d_test.c3"), .{ .make_absolute = true });
    c3.addArg("-l");
    c3.addFileArg2(static.getEmittedBin(), .{ .make_absolute = true });
    if (target.result.os.tag == .windows) c3.addArgs(&.{ "-l", "kernel32" });
    c3.addArg("--obj-out");
    _ = c3.addOutputDirectoryArg2("c3-obj", .{ .make_absolute = true });
    c3.addArg("-o");
    _ = c3.addOutputFileArg2("fluxion-physics3d-c3-tests", .{ .make_absolute = true });
    const c3_scratch = b.addWriteFiles();
    _ = c3_scratch.add("README", "c3c working directory");
    c3.setCwd(c3_scratch.getDirectory());
    b.step("test-c3", "Run the C3 module's tests").dependOn(&c3.step);

    // zig build test-managed: the C# layer against the shared library.
    const dotnet = b.option([]const u8, "dotnet", "Path to the .NET SDK's dotnet") orelse "dotnet";
    const managed = b.addSystemCommand(&.{ dotnet, "run", "--project" });
    managed.addFileArg(b.path(test_dir ++ "Fluxion.Physics3D.Tests/Fluxion.Physics3D.Tests.csproj"));
    managed.addArgs(&.{ "--configuration", "Release" });
    managed.addDirectoryArg2(shared.getEmittedBin().dirname(), .{ .prefix = "--property:FluxionPhysics3DNativeDir=", .make_absolute = true });
    b.step("test-managed", "Run the C# layer's tests (.NET 10)").dependOn(&managed.step);

    // zig build docs -> zig-out/docs
    const docs_lib = b.addLibrary(.{ .name = "fluxion-physics3d", .root_module = mod });
    b.step("docs", "Generate API documentation into zig-out/docs").dependOn(&b.addInstallDirectory(.{
        .source_dir = docs_lib.getEmittedDocs(),
        .install_dir = .prefix,
        .install_subdir = "docs",
    }).step);
}

/// The importable module, for one target. Consumers do:
///   const physics3d = @import("fluxion_physics3d");
fn module(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.lang.Optimize,
    /// `.private` for the browser build, which is made for wasm whatever the
    /// target and must not take the name a consumer asks for.
    kind: enum { exported, private },
) *std.Build.Module {
    const math = b.dependency("fluxion_math", .{ .target = target, .optimize = optimize });
    const ident = b.dependency("fluxion_id", .{ .target = target, .optimize = optimize });

    const options: std.Build.Module.CreateOptions = .{
        .root_source_file = b.path("src/root.zig"),
        .target = target,
        .optimize = optimize,
        .imports = &.{
            .{ .name = "fluxion_math", .module = math.module("fluxion_math") },
            .{ .name = "fluxion_id", .module = ident.module("fluxion_id") },
        },
    };
    return if (kind == .exported) b.addModule("fluxion_physics3d", options) else b.createModule(options);
}

/// The C API's module: the exports, over the library.
fn cModule(b: *std.Build, target: std.Build.ResolvedTarget, optimize: std.lang.Optimize) *std.Build.Module {
    const m = b.createModule(.{
        .root_source_file = b.path(core_dir ++ "Implementation/fluxion_physics3d_c.zig"),
        .target = target,
        .optimize = optimize,
        .link_libc = target.result.os.tag != .freestanding,
        .pic = true,
    });
    m.addImport("fluxion_physics3d", module(b, target, optimize, .private));
    return m;
}

fn cLibrary(
    b: *std.Build,
    target: std.Build.ResolvedTarget,
    optimize: std.lang.Optimize,
    name: []const u8,
    linkage: std.builtin.LinkMode,
) *std.Build.Step.Compile {
    const lib = b.addLibrary(.{ .name = name, .linkage = linkage, .root_module = cModule(b, target, optimize) });
    // What a C3 or C program linking the static library would not otherwise
    // have: the stack probes and the arithmetic Zig calls out to.
    if (linkage == .static) lib.bundle_compiler_rt = true;
    lib.installHeader(b.path(core_dir ++ "fluxion_physics3d.h"), "fluxion_physics3d.h");
    for (cIncludes(b), [_][]const u8{ "fluxion_basics.h", "fluxion_math.h" }) |dir, header| lib.installHeader(dir.path(b, header), header);
    return lib;
}

/// Where the header's includes are: Fluxion Foundation's and Math's.
fn cIncludes(b: *std.Build) [2]std.Build.LazyPath {
    return .{
        b.dependency("fluxion_foundation", .{}).path("Code/Foundation/Basics"),
        b.dependency("fluxion_math", .{}).path("Code/Foundation/Math"),
    };
}

/// The oldest processor the library runs on, stated so that it does not depend
/// on the building computer's own: x86-64-v3 (AVX2 and FMA), as the games
/// compiled ahead of time are for. `-Dcpu` names another. A computer of another
/// kind builds for itself.
fn oldestProcessor(b: *std.Build) std.Target.Query {
    if (b.graph.host.result.cpu.arch != .x86_64) return .{};
    return .{ .cpu_model = .{ .explicit = &std.Target.x86.cpu.x86_64_v3 } };
}
