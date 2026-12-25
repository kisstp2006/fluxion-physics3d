// SPDX-License-Identifier: MIT OR Apache-2.0
// The C# layer against the library's C API: layouts, a ball on a mesh floor,
// a hull, a hinge, events and queries. Run with `zig build test-managed`.
using System.Numerics;
using System.Runtime.CompilerServices;
using Fluxion.Physics3D;

static class Program
{
    static int checks;
    const float Dt = 1f / 60f;

    static void Check(bool condition, string what)
    {
        checks++;
        if (!condition) throw new Exception("check failed: " + what);
    }

    static PhysicsStatus Fails(Action call)
    {
        try { call(); }
        catch (PhysicsException e) { return e.Status; }
        return PhysicsStatus.Ok;
    }

    static Body Add(World w, BodyType type, Vector3 at, Geometry g)
    {
        var b = w.CreateBody(BodyDef.Of(type, at));
        w.AddShape(b, g);
        return b;
    }

    static void Layouts()
    {
        Check(Unsafe.SizeOf<Geometry>() == 24 && Unsafe.SizeOf<Transform>() == 28 && Unsafe.SizeOf<Settings>() == 88, "geometry, transform, settings");
        Check(Unsafe.SizeOf<BodyDef>() == 80 && Unsafe.SizeOf<BodyState>() == 104 && Unsafe.SizeOf<ShapeDef>() == 88, "body def, state, shape def");
        Check(Unsafe.SizeOf<JointDef>() == 96 && Unsafe.SizeOf<ContactEvent>() == 40 && Unsafe.SizeOf<QueryFilter>() == 24, "joint def, event, filter");
        Check(Unsafe.SizeOf<RayHit>() == 48 && Unsafe.SizeOf<ShapeHit>() == 48 && Unsafe.SizeOf<Penetration>() == 48, "hits");
        Check(World.AbiVersion == 1, "abi version");
        var s = Settings.Default;
        Check(s.Gravity.Y < -9.8f && s.Substeps == 4 && s.EnableSleep && s.RestitutionMix == Mix.Maximum, "default settings");
    }

    static void BallOnAMesh()
    {
        using var w = new World();
        Vector3[] corners = [new(-10, 0, -10), new(10, 0, -10), new(10, 0, 10), new(-10, 0, 10)];
        uint[] triangles = [0, 2, 1, 0, 3, 2];
        Check(Fails(() => new Mesh(corners, triangles.AsSpan(0, 5))) == PhysicsStatus.BadMesh, "bad mesh");
        using var mesh = new Mesh(corners, triangles);
        var floor = Add(w, BodyType.Static, Vector3.Zero, Geometry.Of(mesh));
        var ball = Add(w, BodyType.Dynamic, new(0, 3, 0), Geometry.Sphere(0.5f));
        Check(Fails(() => w.AddShape(ball, Geometry.Of(mesh))) == PhysicsStatus.MeshOnMovingBody, "mesh on a moving body");

        int began = 0;
        for (int i = 0; i < 180; i++)
        {
            w.Step(Dt);
            foreach (var e in w.BeginEvents) Check(!e.Sensor && (e.BodyA == ball || e.BodyB == ball), "event bodies");
            began += w.BeginEvents.Length;
        }
        Check(began == 1, "one touch began");
        var s = w.Get(ball);
        Check(MathF.Abs(s.Transform.Position.Y - 0.5f) < 0.02f && s.Mass > 0, "resting a radius up");
        Span<Transform> places = stackalloc Transform[3];
        Check(w.Transforms([floor, ball, default], places) == 2 && places[1].Position.Y == s.Transform.Position.Y, "transforms");

        Check(w.CastRay(new(0, 5, 0), new(0, -10, 0), out var hit) && hit.Body == ball && MathF.Abs(hit.Point.Y - 1) < 0.02f, "ray on the ball");
        Check(w.CastRay(new(0, 5, 0), new(0, -10, 0), out hit, QueryFilter.Default with { Ignore = ball }) && hit.Body == floor, "ray through it");
        Check(w.CastRayAll(new(0, 5, 0), new(0, -10, 0), stackalloc RayHit[4]).Length == 2, "ray through both");

        w.ApplyImpulse(ball, new(2, 0, 0));
        w.Step(Dt);
        Check(w.Get(ball).LinearVelocity.X > 0 && w.Get(ball).Awake, "a push");
    }

    static void HullHingeAndQueries()
    {
        using var w = new World();
        Check(Fails(() => new Hull([new(0, 0, 0), new(1, 0, 0), new(0, 0, 1), new(1, 0, 1)])) == PhysicsStatus.FlatHull, "flat hull");
        using var hull = new Hull([new(-0.5f, 0, -0.5f), new(0.5f, 0, -0.5f), new(0, 0, 0.5f), new(0, 0.8f, 0)]);
        var solid = Geometry.Of(hull);
        Span<Vector3> corners = stackalloc Vector3[solid.VertexCount];
        Span<uint> faces = stackalloc uint[solid.IndexCount];
        solid.CopyVertices(corners);
        solid.CopyIndices(faces);
        var outward = true;
        for (var face = 0; face < faces.Length; face += 3)
        {
            Vector3 first = corners[(int)faces[face]], second = corners[(int)faces[face + 1]], third = corners[(int)faces[face + 2]];
            var middle = (first + second + third) / 3 - new Vector3(0, 0.2f, -0.125f);
            outward &= Vector3.Dot(Vector3.Cross(second - first, third - first), middle) > 0;
        }
        Check(corners.Length == 4 && faces.Length == 12 && outward && Geometry.Box(Vector3.One).IndexCount == 0, "a hull's faces read back, wound outwards");
        Add(w, BodyType.Static, new(0, -0.5f, 0), Geometry.Box(new(20, 0.5f, 20)));
        var rock = Add(w, BodyType.Dynamic, new(-3, 2, 0), Geometry.Of(hull));
        var crate = Add(w, BodyType.Dynamic, new(3, 2, 0), Geometry.Box(new(0.5f)));
        var arm = Add(w, BodyType.Dynamic, new(0, 2, 4), Geometry.Capsule(0.4f, 0.2f));
        var hand = Add(w, BodyType.Dynamic, new(1, 2, 4), Geometry.Cylinder(0.4f, 0.2f));

        Check(Fails(() => w.CreateJoint(JointDef.Of(arm, arm))) == PhysicsStatus.SameBody, "same body");
        var (fa, fb) = JointDef.FramesAt(w.Get(arm).Transform, w.Get(hand).Transform, Transform.At(new(0.5f, 2, 4)));
        Check(fa.Position.X == 0.5f && fb.Position.X == -0.5f, "frames");
        var hinge = w.CreateJoint(JointDef.Of(arm, hand) with { FrameA = fa, FrameB = fb, Kind = JointKind.Hinge, LimitTwist = true, Twist = new(-0.5f, 0.5f) });
        Check(w.JointCount == 1, "a joint");

        for (int i = 0; i < 120; i++) w.Step(Dt);
        Check(w.TouchingCount >= 3, "touching");

        var probe = Geometry.Sphere(0.25f);
        w.SetTransform(crate, new(3, 0.5f, 0), Quaternion.Identity);
        var inCrate = Transform.At(new(3, 0.5f, 0));
        Span<Shape> found = stackalloc Shape[8];
        Check(w.OverlapShape(probe, inCrate, found).Length == 1, "overlap shape");
        Check(w.Penetrations(probe, inCrate, stackalloc Penetration[4])[0].Depth > 0, "penetration");
        var under = w.OverlapPoint(new(3, 0.5f, 0), found);
        Check(under.Length == 1 && w.TryGet(under[0], out var def, out var owner, out _) && owner == crate && def.Geometry.Type == GeometryType.Box, "shape under a point");
        Check(w.CastShape(probe, Transform.At(new(3, 4, 0)), new(0, -5, 0), out var sh) && sh.Body == crate, "cast shape");
        Check(w.OverlapAabb(new(new(-20, -2, -20), new(20, 10, 20)), found).Length == 5, "overlap aabb");

        w.DestroyJoint(hinge);
        w.DestroyBody(rock);
        Check(w.JointCount == 0 && w.BodyCount == 4 && !w.TryGet(rock, out _), "destroyed");
    }

    static void SettingsChanged()
    {
        using var w = new World(Settings.Default with { Gravity = Vector3.Zero });
        var bullet = Add(w, BodyType.Dynamic, Vector3.Zero, Geometry.Sphere(0.5f));
        w.SetLinearVelocity(bullet, new(300, 0, 0));
        w.Step(Dt);
        Check(MathF.Abs(w.Get(bullet).LinearVelocity.X - 100) < 0.01f, "no faster than the most");
        w.Settings = w.Settings with { MaxSpeed = 500, Substeps = 2, FrictionMix = Mix.Average, FilterRule = FilterRule.Either, Gravity = new(0, 50, 0) };
        w.SetLinearVelocity(bullet, new(300, 0, 0));
        w.Step(Dt);
        Check(w.Get(bullet).LinearVelocity == new Vector3(300, 0, 0), "another most, in a world with a body in it");
        Check(w.Settings is { MaxSpeed: 500, Substeps: 2, FrictionMix: Mix.Average, FilterRule: FilterRule.Either, TimeToSleep: 0.5f } && w.Settings.Gravity == Vector3.Zero, "read back, and the gravity stays what it is");
    }

    static void ChangedAfter()
    {
        using var world = new World();
        Check(world.Gravity.Y < -9.8f, "the default gravity");
        world.Gravity = new(0, -1, 0);
        Check(world.Gravity == new Vector3(0, -1, 0), "gravity changed");
        var floating = world.CreateBody(BodyDef.Of(BodyType.Dynamic, new(0, 5, 0)));
        var first = world.AddShape(floating, Geometry.Sphere(0.5f));
        var second = world.AddShape(floating, ShapeDef.Of(Geometry.Box(new(0.25f))) with { Offset = Transform.At(new(1, 0, 0)) });
        Span<Shape> shapes = stackalloc Shape[4];
        var listed = world.ShapesOf(floating, shapes);
        Check(listed.Length == 2 && listed[0] == second && listed[1] == first, "a body's shapes, the last first");
        Check(world.ShapesOf(floating, shapes[..1]).Length == 1 && world.ShapesOf(default, shapes).Length == 0, "as many as there is room for, and none of none");

        world.SetGravityScale(floating, 0);
        for (var step = 0; step < 30; step++) world.Step(Dt);
        Check(world.Get(floating).Transform.Position.Y == 5, "gravity scale nought floats");

        world.SetDamping(floating, 0, 2);
        world.SetAngularVelocity(floating, new(0, 3, 0));
        world.Step(Dt);
        Check(world.Get(floating).AngularVelocity.Y is > 0 and < 3, "angular damping slows the spin");
        world.SetLockRotation(floating, true);
        Check(world.Get(floating).AngularVelocity == Vector3.Zero, "locked, it stops turning");
        world.ApplyAngularImpulse(floating, new(0, 5, 0));
        world.Step(Dt);
        Check(world.Get(floating).AngularVelocity == Vector3.Zero, "and is not turned again");

        world.SetAllowSleep(floating, false);
        world.SetLinearVelocity(floating, Vector3.Zero);
        for (var step = 0; step < 240; step++) world.Step(Dt);
        Check(world.Get(floating).Awake, "a body not allowed to sleep stays awake");
    }

    static int Main()
    {
        Layouts();
        BallOnAMesh();
        HullHingeAndQueries();
        SettingsChanged();
        ChangedAfter();
        Console.WriteLine($"Fluxion.Physics3D: all {checks} checks passed");
        return 0;
    }
}
