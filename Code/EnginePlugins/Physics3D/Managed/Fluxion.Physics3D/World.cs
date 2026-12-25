// SPDX-License-Identifier: MIT OR Apache-2.0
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
        var chosen = settings ?? Settings.Default;
        void* core;
        PhysicsException.Check(Native.WorldCreate(&chosen, &core));
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(World));

    /// <summary>Gives the world's memory back; every body, shape and joint goes with it.</summary>
    public void Dispose()
    {
        Native.WorldDestroy(_core);
        _core = null;
    }

    /// <summary>One step of <paramref name="seconds"/>.</summary>
    public void Step(float seconds) => PhysicsException.Check(Native.WorldStep(Core, seconds));

    /// <summary>What it steps with; set, all of it but the gravity holds from the next step on, and what is in the world stays
    /// in it: <c>world.Settings = world.Settings with { Substeps = 8 }</c>.</summary>
    public Settings Settings
    {
        get
        {
            Settings held;
            Native.WorldSettings(Core, &held);
            return held;
        }
        set => Native.WorldSetSettings(Core, &value);
    }

    /// <summary>Which way and how hard bodies fall, in metres a second each second.</summary>
    public Vector3 Gravity
    {
        get => Native.WorldGravity(Core);
        set => Native.WorldSetGravity(Core, value);
    }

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
        Body made;
        fixed (BodyDef* definition = &def) PhysicsException.Check(Native.BodyCreate(Core, definition, &made));
        return made;
    }

    /// <summary>Its shapes and joints go with it.</summary>
    public void DestroyBody(Body body) => Native.BodyDestroy(Core, body);

    /// <summary>The body as it is now; false when the handle is stale.</summary>
    public bool TryGet(Body body, out BodyState state)
    {
        fixed (BodyState* written = &state) return Native.BodyGet(Core, body, written);
    }

    public BodyState Get(Body body) => TryGet(body, out var state) ? state : throw new PhysicsException(PhysicsStatus.NoSuchBody);

    /// <summary>Every body's transform at once, for copying them out after a step; a stale handle's is left as
    /// it was. The number alive.</summary>
    public int Transforms(ReadOnlySpan<Body> bodies, Span<Transform> output)
    {
        if (output.Length < bodies.Length) throw new ArgumentException("shorter than the bodies", nameof(output));
        fixed (Body* asked = bodies)
        fixed (Transform* written = output)
            return (int)Native.BodyTransforms(Core, asked, (nuint)bodies.Length, written);
    }

    /// <summary>Moved there at once: it wakes, and what it overlaps is pushed out next step.</summary>
    public void SetTransform(Body body, Vector3 position, Quaternion rotation) => Native.BodySetTransform(Core, body, position, rotation);
    public void SetLinearVelocity(Body body, Vector3 velocity) => Native.BodySetLinearVelocity(Core, body, velocity);
    public void SetAngularVelocity(Body body, Vector3 velocity) => Native.BodySetAngularVelocity(Core, body, velocity);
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

    /// <summary>How much of its speed and its spin it loses a second.</summary>
    public void SetDamping(Body body, float linear, float angular) => Native.BodySetDamping(Core, body, linear, angular);
    /// <summary>Nought floats, minus one rises; it wakes.</summary>
    public void SetGravityScale(Body body, float scale) => Native.BodySetGravityScale(Core, body, scale);
    public void SetAllowSleep(Body body, bool allow) => Native.BodySetAllowSleep(Core, body, allow);
    /// <summary>Locked, it moves but never turns; its mass is worked out again.</summary>
    public void SetLockRotation(Body body, bool locked) => Native.BodySetLockRotation(Core, body, locked);

    /// <summary>Its shapes, the last added first, as many as <paramref name="found"/> holds.</summary>
    public Span<Shape> ShapesOf(Body body, Span<Shape> found)
    {
        fixed (Shape* written = found) return found[..(int)Native.BodyShapes(Core, body, written, (nuint)found.Length)];
    }

    /// <summary>Two bodies that never collide, whatever their filters.</summary>
    public void AddException(Body first, Body second) => PhysicsException.Check(Native.ExceptionAdd(Core, first, second));
    public void RemoveException(Body first, Body second) => Native.ExceptionRemove(Core, first, second);

    // ---- Shapes ---------------------------------------------------------------------------------

    /// <summary>The body's mass is worked out again.</summary>
    public Shape AddShape(Body body, in ShapeDef def)
    {
        Shape made;
        fixed (ShapeDef* definition = &def) PhysicsException.Check(Native.ShapeAdd(Core, body, definition, &made));
        return made;
    }

    public Shape AddShape(Body body, Geometry geometry) => AddShape(body, ShapeDef.Of(geometry));

    public void RemoveShape(Shape shape) => Native.ShapeRemove(Core, shape);

    /// <summary>What a shape was made from, its body and where it is in the world; false when it is gone.</summary>
    public bool TryGet(Shape shape, out ShapeDef def, out Body body, out Transform placed)
    {
        fixed (ShapeDef* definition = &def)
        fixed (Body* owner = &body)
        fixed (Transform* where = &placed)
            return Native.ShapeGet(Core, shape, definition, owner, where);
    }

    // ---- Joints ---------------------------------------------------------------------------------

    public Joint CreateJoint(in JointDef def)
    {
        Joint made;
        fixed (JointDef* definition = &def) PhysicsException.Check(Native.JointCreate(Core, definition, &made));
        return made;
    }

    public void DestroyJoint(Joint joint) => Native.JointDestroy(Core, joint);

    // ---- Events and queries ---------------------------------------------------------------------

    /// <summary>The pairs that began touching in the last step; good until the next.</summary>
    public ReadOnlySpan<ContactEvent> BeginEvents
    {
        get
        {
            nuint count;
            var events = Native.BeginEvents(Core, &count);
            return new(events, (int)count);
        }
    }

    public ReadOnlySpan<ContactEvent> EndEvents
    {
        get
        {
            nuint count;
            var events = Native.EndEvents(Core, &count);
            return new(events, (int)count);
        }
    }

    /// <summary>The first shape along origin + t * translation, t in [0, 1].</summary>
    public bool CastRay(Vector3 origin, Vector3 translation, out RayHit hit, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (RayHit* written = &hit) return Native.CastRay(Core, origin, translation, &chosen, written);
    }

    /// <summary>Every shape along it, nearest first, as many as <paramref name="found"/> holds.</summary>
    public Span<RayHit> CastRayAll(Vector3 origin, Vector3 translation, Span<RayHit> found, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (RayHit* written = found) return found[..(int)Native.CastRayAll(Core, origin, translation, &chosen, written, (nuint)found.Length)];
    }

    /// <summary>Where <paramref name="geometry"/> at <paramref name="placed"/>, carried along
    /// <paramref name="translation"/>, first touches a shape.</summary>
    public bool CastShape(Geometry geometry, Transform placed, Vector3 translation, out ShapeHit hit, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (ShapeHit* written = &hit) return Native.CastShape(Core, &geometry, placed, translation, &chosen, written);
    }

    public Span<Shape> OverlapShape(Geometry geometry, Transform placed, Span<Shape> found, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (Shape* written = found) return found[..(int)Native.OverlapShape(Core, &geometry, placed, &chosen, written, (nuint)found.Length)];
    }

    /// <summary>How deep <paramref name="geometry"/> is in each solid it overlaps, and the way out.</summary>
    public Span<Penetration> Penetrations(Geometry geometry, Transform placed, Span<Penetration> found, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (Penetration* written = found) return found[..(int)Native.Penetrations(Core, &geometry, placed, &chosen, written, (nuint)found.Length)];
    }

    public Span<Shape> OverlapPoint(Vector3 point, Span<Shape> found, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (Shape* written = found) return found[..(int)Native.OverlapPoint(Core, point, &chosen, written, (nuint)found.Length)];
    }

    public Span<Shape> OverlapAabb(Aabb box, Span<Shape> found, QueryFilter? filter = null)
    {
        var chosen = filter ?? QueryFilter.Default;
        fixed (Shape* written = found) return found[..(int)Native.OverlapAabb(Core, box, &chosen, written, (nuint)found.Length)];
    }
}
