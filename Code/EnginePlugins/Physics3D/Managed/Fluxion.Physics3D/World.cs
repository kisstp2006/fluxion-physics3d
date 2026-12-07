// SPDX-License-Identifier: BSD-2-Clause
using System.Numerics;

namespace Fluxion.Physics3D;

/// <summary>Rigid bodies in space: bodies with shapes, joints between them, a step that moves them, and
/// queries. Metres, kilograms and seconds; gravity pulls towards -y. Not thread-safe.</summary>
public sealed unsafe class World : IDisposable
{
    private void* _core;

    public static uint AbiVersion => Native.AbiVersionOf();

    /// <summary>An empty world with these settings, or the defaults.</summary>
    public World(Settings? settings = null)
    {
        if (Native.AbiVersionOf() != Native.AbiVersion) throw new InvalidOperationException("fluxion_physics3d ABI mismatch");
        var s = settings ?? Settings.Default;
        void* core;
        PhysicsException.Check(Native.WorldCreate(&s, &core));
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(World));

    /// <summary>Gives the world's memory back; every body, shape and joint goes with it.</summary>
    public void Dispose()
    {
        Native.WorldDestroy(_core);
        _core = null;
    }

    /// <summary>One step of <paramref name="dt"/> seconds.</summary>
    public void Step(float dt) => PhysicsException.Check(Native.WorldStep(Core, dt));

    public int BodyCount => (int)Native.BodyCount(Core);
    public int ShapeCount => (int)Native.ShapeCount(Core);
    public int JointCount => (int)Native.JointCount(Core);
    /// <summary>Dynamic bodies awake.</summary>
    public int AwakeCount => (int)Native.AwakeCount(Core);
    /// <summary>Pairs of shapes touching after the last step.</summary>
    public int TouchingCount => (int)Native.TouchingCount(Core);

    // ---- Bodies ---------------------------------------------------------------------------------

    public Body CreateBody(in BodyDef def)
    {
        Body b;
        fixed (BodyDef* d = &def) PhysicsException.Check(Native.BodyCreate(Core, d, &b));
        return b;
    }

    /// <summary>Its shapes and joints go with it.</summary>
    public void DestroyBody(Body body) => Native.BodyDestroy(Core, body);

    /// <summary>The body as it is now; false when the handle is stale.</summary>
    public bool TryGet(Body body, out BodyState state)
    {
        fixed (BodyState* s = &state) return Native.BodyGet(Core, body, s);
    }

    public BodyState Get(Body body) => TryGet(body, out var s) ? s : throw new PhysicsException(PhysicsStatus.NoSuchBody);

    /// <summary>Every body's transform at once, for copying them out after a step; a stale handle's is left as
    /// it was. The number alive.</summary>
    public int Transforms(ReadOnlySpan<Body> bodies, Span<Transform> output)
    {
        if (output.Length < bodies.Length) throw new ArgumentException("shorter than the bodies", nameof(output));
        fixed (Body* b = bodies)
        fixed (Transform* t = output)
            return (int)Native.BodyTransforms(Core, b, (nuint)bodies.Length, t);
    }

    /// <summary>Moved there at once: it wakes, and what it overlaps is pushed out next step.</summary>
    public void SetTransform(Body body, Vector3 position, Quaternion rotation) => Native.BodySetTransform(Core, body, position, rotation);
    public void SetLinearVelocity(Body body, Vector3 v) => Native.BodySetLinearVelocity(Core, body, v);
    public void SetAngularVelocity(Body body, Vector3 w) => Native.BodySetAngularVelocity(Core, body, w);
    /// <summary>For the next step, at a point in the world.</summary>
    public void ApplyForce(Body body, Vector3 force, Vector3 point) => Native.BodyApplyForce(Core, body, force, point);
    public void ApplyForce(Body body, Vector3 force) => Native.BodyApplyForceToCenter(Core, body, force);
    public void ApplyTorque(Body body, Vector3 torque) => Native.BodyApplyTorque(Core, body, torque);
    /// <summary>At once, at a point in the world.</summary>
    public void ApplyImpulse(Body body, Vector3 impulse, Vector3 point) => Native.BodyApplyImpulse(Core, body, impulse, point);
    public void ApplyImpulse(Body body, Vector3 impulse) => Native.BodyApplyImpulseToCenter(Core, body, impulse);
    public void ApplyAngularImpulse(Body body, Vector3 impulse) => Native.BodyApplyAngularImpulse(Core, body, impulse);
    public void Wake(Body body) => Native.BodyWake(Core, body);
    /// <summary>Mass, centre and inertia worked out again from its shapes' densities.</summary>
    public void UpdateMass(Body body) => Native.BodyUpdateMass(Core, body);

    /// <summary>Two bodies that never collide, whatever their filters.</summary>
    public void AddException(Body a, Body b) => PhysicsException.Check(Native.ExceptionAdd(Core, a, b));
    public void RemoveException(Body a, Body b) => Native.ExceptionRemove(Core, a, b);

    // ---- Shapes ---------------------------------------------------------------------------------

    /// <summary>The body's mass is worked out again.</summary>
    public Shape AddShape(Body body, in ShapeDef def)
    {
        Shape s;
        fixed (ShapeDef* d = &def) PhysicsException.Check(Native.ShapeAdd(Core, body, d, &s));
        return s;
    }

    public Shape AddShape(Body body, Geometry geometry) => AddShape(body, ShapeDef.Of(geometry));

    public void RemoveShape(Shape shape) => Native.ShapeRemove(Core, shape);

    /// <summary>What a shape was made from, its body and where it is in the world; false when it is gone.</summary>
    public bool TryGet(Shape shape, out ShapeDef def, out Body body, out Transform placed)
    {
        fixed (ShapeDef* d = &def)
        fixed (Body* b = &body)
        fixed (Transform* t = &placed)
            return Native.ShapeGet(Core, shape, d, b, t);
    }

    // ---- Joints ---------------------------------------------------------------------------------

    public Joint CreateJoint(in JointDef def)
    {
        Joint j;
        fixed (JointDef* d = &def) PhysicsException.Check(Native.JointCreate(Core, d, &j));
        return j;
    }

    public void DestroyJoint(Joint joint) => Native.JointDestroy(Core, joint);

    // ---- Events and queries ---------------------------------------------------------------------

    /// <summary>The pairs that began touching in the last step; good until the next.</summary>
    public ReadOnlySpan<ContactEvent> BeginEvents
    {
        get
        {
            nuint n;
            var e = Native.BeginEvents(Core, &n);
            return new(e, (int)n);
        }
    }

    public ReadOnlySpan<ContactEvent> EndEvents
    {
        get
        {
            nuint n;
            var e = Native.EndEvents(Core, &n);
            return new(e, (int)n);
        }
    }

    /// <summary>The first shape along origin + t * translation, t in [0, 1].</summary>
    public bool CastRay(Vector3 origin, Vector3 translation, out RayHit hit, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (RayHit* h = &hit) return Native.CastRay(Core, origin, translation, &f, h);
    }

    /// <summary>Every shape along it, nearest first, as many as <paramref name="found"/> holds.</summary>
    public Span<RayHit> CastRayAll(Vector3 origin, Vector3 translation, Span<RayHit> found, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (RayHit* h = found) return found[..(int)Native.CastRayAll(Core, origin, translation, &f, h, (nuint)found.Length)];
    }

    /// <summary>Where <paramref name="g"/> at <paramref name="xf"/>, carried along <paramref name="translation"/>,
    /// first touches a shape.</summary>
    public bool CastShape(Geometry g, Transform xf, Vector3 translation, out ShapeHit hit, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (ShapeHit* h = &hit) return Native.CastShape(Core, &g, xf, translation, &f, h);
    }

    public Span<Shape> OverlapShape(Geometry g, Transform xf, Span<Shape> found, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (Shape* s = found) return found[..(int)Native.OverlapShape(Core, &g, xf, &f, s, (nuint)found.Length)];
    }

    /// <summary>How deep <paramref name="g"/> is in each solid it overlaps, and the way out.</summary>
    public Span<Penetration> Penetrations(Geometry g, Transform xf, Span<Penetration> found, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (Penetration* p = found) return found[..(int)Native.Penetrations(Core, &g, xf, &f, p, (nuint)found.Length)];
    }

    public Span<Shape> OverlapPoint(Vector3 point, Span<Shape> found, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (Shape* s = found) return found[..(int)Native.OverlapPoint(Core, point, &f, s, (nuint)found.Length)];
    }

    public Span<Shape> OverlapAabb(Aabb box, Span<Shape> found, QueryFilter? filter = null)
    {
        var f = filter ?? QueryFilter.Default;
        fixed (Shape* s = found) return found[..(int)Native.OverlapAabb(Core, box, &f, s, (nuint)found.Length)];
    }
}
