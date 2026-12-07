// SPDX-License-Identifier: BSD-2-Clause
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

    static int Main()
    {
        Layouts();
        BallOnAMesh();
        HullHingeAndQueries();
        Console.WriteLine($"Fluxion.Physics3D: all {checks} checks passed");
        return 0;
    }
}
