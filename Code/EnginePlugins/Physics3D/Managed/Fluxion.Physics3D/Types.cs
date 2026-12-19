// SPDX-License-Identifier: MIT OR Apache-2.0
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

// Every struct here crosses into the library as it lies in memory: a bool is the C ABI's one byte.
[assembly: DisableRuntimeMarshalling]

namespace Fluxion.Physics3D;

/// <summary>What a call into the library reports. The numbers are the C ABI's.</summary>
public enum PhysicsStatus
{
    Ok = 0,
    OutOfMemory = 1,
    /// <summary>A body handle that is stale or was never given.</summary>
    NoSuchBody = 2,
    /// <summary>A joint between a body and itself.</summary>
    SameBody = 3,
    /// <summary>A mesh is for a static body.</summary>
    MeshOnMovingBody = 4,
    /// <summary>A hull of fewer than four points, or all in one plane.</summary>
    FlatHull = 5,
    /// <summary>A mesh index past the last vertex, or not three a triangle.</summary>
    BadMesh = 6,
}

/// <summary>A call into the world failed.</summary>
public sealed class PhysicsException(PhysicsStatus status) : Exception($"fluxion_physics3d: {status}")
{
    public PhysicsStatus Status { get; } = status;

    internal static void Check(PhysicsStatus status)
    {
        if (status != PhysicsStatus.Ok) throw new PhysicsException(status);
    }
}

/// <summary>A body: an index and a generation, so a handle to one destroyed finds nothing. Default: none.</summary>
public readonly record struct Body(ulong Value)
{
    public bool IsNone => Value == 0;
}

/// <summary>A shape on a body. Default: none.</summary>
public readonly record struct Shape(ulong Value)
{
    public bool IsNone => Value == 0;

    /// <summary>Its slot in the world: a shape made after another was destroyed may take the other's slot, never its
    /// value.</summary>
    public uint Index => (uint)Value;
}

/// <summary>A joint between two bodies. Default: none.</summary>
public readonly record struct Joint(ulong Value)
{
    public bool IsNone => Value == 0;
}

/// <summary>Where an origin is and how it is turned.</summary>
public struct Transform(Vector3 position, Quaternion rotation)
{
    public Vector3 Position = position;
    public Quaternion Rotation = rotation;

    public static Transform At(Vector3 position) => new(position, Quaternion.Identity);
    public static Transform Identity => At(Vector3.Zero);
}

public struct Aabb(Vector3 min, Vector3 max)
{
    public Vector3 Min = min, Max = max;
}

public enum GeometryType
{
    Sphere = 0,
    Box = 1,
    /// <summary>Every point within the radius of the segment from -half height to half height along y.</summary>
    Capsule = 2,
    /// <summary>Round about y, flat at -half height and half height.</summary>
    Cylinder = 3,
    Hull = 4,
    Mesh = 5,
}

/// <summary>A solid's shape, in its own frame. A hull's or a mesh's must outlive every shape made of it.</summary>
[StructLayout(LayoutKind.Explicit, Size = 24)]
public unsafe struct Geometry
{
    [FieldOffset(0)] public GeometryType Type;
    /// <summary>A sphere's.</summary>
    [FieldOffset(8)] public float Radius;
    /// <summary>A box's half size each way.</summary>
    [FieldOffset(8)] public Vector3 Half;
    /// <summary>A capsule's or a cylinder's.</summary>
    [FieldOffset(8)] public float HalfHeight;
    [FieldOffset(12)] public float RoundRadius;
    [FieldOffset(8)] internal void* Solid;

    public static Geometry Sphere(float radius) => new() { Type = GeometryType.Sphere, Radius = radius };
    public static Geometry Box(Vector3 half) => new() { Type = GeometryType.Box, Half = half };
    public static Geometry Capsule(float halfHeight, float radius) => new() { Type = GeometryType.Capsule, HalfHeight = halfHeight, RoundRadius = radius };
    public static Geometry Cylinder(float halfHeight, float radius) => new() { Type = GeometryType.Cylinder, HalfHeight = halfHeight, RoundRadius = radius };
    public static Geometry Of(Hull hull) => new() { Type = GeometryType.Hull, Solid = hull.Core };
    public static Geometry Of(Mesh mesh) => new() { Type = GeometryType.Mesh, Solid = mesh.Core };

    /// <summary>A hull's or a mesh's corners: how many there are; none for any other.</summary>
    public readonly int VertexCount => Type switch
    {
        GeometryType.Hull => (int)Native.HullVertices(Solid, null, 0),
        GeometryType.Mesh => (int)Native.MeshVertices(Solid, null, 0),
        _ => 0,
    };

    /// <summary>A hull's faces, or a mesh, as triangles: how many corner indices they take, three each.</summary>
    public readonly int IndexCount => Type switch
    {
        GeometryType.Hull => (int)Native.HullTriangles(Solid, null, 0),
        GeometryType.Mesh => (int)Native.MeshTriangles(Solid, null, 0),
        _ => 0,
    };

    /// <summary>A hull's or a mesh's corners, as many as <paramref name="into"/> takes.</summary>
    public readonly void CopyVertices(Span<Vector3> into)
    {
        fixed (Vector3* output = into)
        {
            if (Type == GeometryType.Hull) Native.HullVertices(Solid, output, (nuint)into.Length);
            else if (Type == GeometryType.Mesh) Native.MeshVertices(Solid, output, (nuint)into.Length);
        }
    }

    /// <summary>A hull's faces, wound counter-clockwise seen from outside, or a mesh's triangles: three corner
    /// indices each, as many as <paramref name="into"/> takes.</summary>
    public readonly void CopyIndices(Span<uint> into)
    {
        fixed (uint* output = into)
        {
            if (Type == GeometryType.Hull) Native.HullTriangles(Solid, output, (nuint)into.Length);
            else if (Type == GeometryType.Mesh) Native.MeshTriangles(Solid, output, (nuint)into.Length);
        }
    }
}

/// <summary>A convex solid round any points, at least four and not in one plane.</summary>
public sealed unsafe class Hull : IDisposable
{
    private void* _core;

    public Hull(ReadOnlySpan<Vector3> points)
    {
        void* core;
        fixed (Vector3* given = points) PhysicsException.Check(Native.HullCreate(given, (nuint)points.Length, &core));
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(Hull));

    public void Dispose()
    {
        Native.HullDestroy(_core);
        _core = null;
    }
}

/// <summary>Triangles for what never moves: three indices a triangle, both copied.</summary>
public sealed unsafe class Mesh : IDisposable
{
    private void* _core;

    public Mesh(ReadOnlySpan<Vector3> vertices, ReadOnlySpan<uint> indices)
    {
        void* core;
        fixed (Vector3* corners = vertices)
        fixed (uint* triangles = indices)
            PhysicsException.Check(Native.MeshCreate(corners, (nuint)vertices.Length, triangles, (nuint)indices.Length, &core));
        _core = core;
    }

    internal void* Core => _core != null ? _core : throw new ObjectDisposedException(nameof(Mesh));

    public void Dispose()
    {
        Native.MeshDestroy(_core);
        _core = null;
    }
}

public enum FilterRule
{
    /// <summary>Each one's mask has the other's layer.</summary>
    Both = 0,
    /// <summary>Either one's mask has the other's layer.</summary>
    Either = 1,
}

/// <summary>How two surfaces' numbers make the pair's.</summary>
public enum Mix
{
    GeometricMean = 0,
    Average = 1,
    Minimum = 2,
    Maximum = 3,
    Multiply = 4,
    /// <summary>The two added, no more than one.</summary>
    SumClamped = 5,
}

public struct Settings
{
    public Vector3 Gravity;
    public uint Substeps;
    public float LinearSlop, SpeculativeDistance, AabbMargin;
    public float ContactHertz, ContactDampingRatio, JointHertz, JointDampingRatio;
    public float MaxLimitTurn, MaxPushSpeed, RestitutionThreshold, MaxSpeed;
    public float SleepThreshold, AngularSleepThreshold, TimeToSleep;
    public bool EnableSleep;
    public FilterRule FilterRule;
    public Mix FrictionMix, RestitutionMix;

    /// <summary>The library's: 9.81 down, four substeps, sleeping on.</summary>
    public static unsafe Settings Default
    {
        get
        {
            Settings made;
            Native.SettingsInit(&made);
            return made;
        }
    }
}

public enum BodyType
{
    Static = 0,
    Kinematic = 1,
    Dynamic = 2,
}

public struct BodyDef
{
    public BodyType Type;
    public Vector3 Position;
    public Quaternion Rotation;
    public Vector3 LinearVelocity;
    /// <summary>Radians a second about each axis.</summary>
    public Vector3 AngularVelocity;
    public float LinearDamping, AngularDamping;
    public float GravityScale;
    /// <summary>It moves but never turns: a character standing up.</summary>
    public bool LockRotation;
    public bool AllowSleep;
    public ulong UserData;

    /// <summary>Dynamic, at the origin, unturned, gravity scale 1, allowed to sleep.</summary>
    public static unsafe BodyDef Default
    {
        get
        {
            BodyDef made;
            Native.BodyDefInit(&made);
            return made;
        }
    }

    public static BodyDef Of(BodyType type, Vector3 position) => Default with { Type = type, Position = position };
}

/// <summary>A body as it is now. It moves about its centre of mass; the transform is its origin's.</summary>
public struct BodyState
{
    public Transform Transform;
    public Vector3 Center, LocalCenter;
    public Vector3 LinearVelocity, AngularVelocity;
    public float Mass, InvMass;
    public BodyType Type;
    public uint ShapeCount;
    public bool Awake;
    public ulong UserData;
}

public struct Material
{
    /// <summary>0.6: nought is ice.</summary>
    public float Friction;
    /// <summary>0: how much of the speed a hit gives back.</summary>
    public float Restitution;
    /// <summary>1: mass a cubic metre.</summary>
    public float Density;
}

/// <summary>Two shapes touch when the world's rule says their layers and masks agree.</summary>
public struct Filter
{
    public uint Layer, Mask;
}

public struct ShapeDef
{
    public Geometry Geometry;
    /// <summary>Where it sits on its body.</summary>
    public Transform Offset;
    public Material Material;
    public Filter Filter;
    /// <summary>Says what overlaps it and pushes nothing.</summary>
    public bool Sensor;
    public ulong UserData;

    /// <summary>Unmoved on its body, friction 0.6, density 1, layer 1, every mask bit.</summary>
    public static unsafe ShapeDef Of(Geometry geometry)
    {
        ShapeDef made;
        Native.ShapeDefInit(&made, geometry);
        return made;
    }
}

public enum JointKind
{
    /// <summary>The frames' origins together; a cone their x axes swing in, and a twist about it.</summary>
    Ball = 0,
    /// <summary>The origins together and the z axes in line; a turn about z.</summary>
    Hinge = 1,
}

/// <summary>Radians.</summary>
public struct Range(float lower, float upper)
{
    public float Lower = lower, Upper = upper;
}

public struct JointDef
{
    public Body BodyA, BodyB;
    /// <summary>The joint on each body, in its own space: at rest where the two are one.</summary>
    public Transform FrameA, FrameB;
    public JointKind Kind;
    public bool LimitSwing, LimitTwist;
    /// <summary>Whether the two bodies still collide.</summary>
    public bool Collide;
    /// <summary>A ball's cone, if <see cref="LimitSwing"/>.</summary>
    public float Swing;
    /// <summary>A ball's turn about x or a hinge's about z, if <see cref="LimitTwist"/>.</summary>
    public Range Twist;

    /// <summary>A free ball at both bodies' origins.</summary>
    public static unsafe JointDef Of(Body first, Body second)
    {
        JointDef made;
        Native.JointDefInit(&made, first, second);
        return made;
    }

    /// <summary>The two frames of a joint placed at <paramref name="at"/> in the world, on bodies placed at
    /// <paramref name="first"/> and <paramref name="second"/>: the pose they are in now its rest.</summary>
    public static unsafe (Transform A, Transform B) FramesAt(Transform first, Transform second, Transform at)
    {
        Transform frameA, frameB;
        Native.FramesAt(first, second, at, &frameA, &frameB);
        return (frameA, frameB);
    }
}

public struct ContactEvent
{
    public Shape ShapeA, ShapeB;
    public Body BodyA, BodyB;
    public bool Sensor;
}

public struct QueryFilter
{
    /// <summary>The layers it sees: every bit.</summary>
    public uint Mask;
    /// <summary>Sensors too: false.</summary>
    public bool Sensors;
    /// <summary>How near counts: 0.</summary>
    public float Margin;
    /// <summary>A body it looks through: none.</summary>
    public Body Ignore;

    public static QueryFilter Default { get; } = MadeByTheLibrary();

    private static unsafe QueryFilter MadeByTheLibrary()
    {
        QueryFilter made;
        Native.QueryFilterInit(&made);
        return made;
    }
}

public struct RayHit
{
    public Shape Shape;
    public Body Body;
    public Vector3 Point, Normal;
    public float Fraction;
}

public struct ShapeHit
{
    public Shape Shape;
    public Body Body;
    public Vector3 Point, Normal;
    public float Fraction;
    public bool InitiallyOverlapping;
}

public struct Penetration
{
    public Shape Shape;
    public Body Body;
    public Vector3 Normal, Point;
    public float Depth;
}
