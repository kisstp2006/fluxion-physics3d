// SPDX-License-Identifier: MIT OR Apache-2.0
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Fluxion.Physics3D;

/// <summary>The library's C API, as Code/EnginePlugins/Physics3D/fluxion_physics3d.h declares it.</summary>
internal static unsafe partial class Native
{
    private const string Library = "fluxion_physics3d";
    internal const uint AbiVersion = 1;


    [LibraryImport(Library, EntryPoint = "fx_physics3d_abi_version")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial uint AbiVersionOf();

    [LibraryImport(Library, EntryPoint = "fx_physics3d_hull_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus HullCreate(Vector3* points, nuint count, void** output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_hull_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void HullDestroy(void* hull);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_mesh_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus MeshCreate(Vector3* vertices, nuint vertexCount, uint* indices, nuint indexCount, void** output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_mesh_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void MeshDestroy(void* mesh);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_hull_vertices")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint HullVertices(void* hull, Vector3* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_hull_triangles")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint HullTriangles(void* hull, uint* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_mesh_vertices")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint MeshVertices(void* mesh, Vector3* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_mesh_triangles")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint MeshTriangles(void* mesh, uint* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_settings_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void SettingsInit(Settings* settings);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus WorldCreate(Settings* settings, void** output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldDestroy(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_step")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus WorldStep(void* world, float seconds);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_settings")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldSettings(void* world, Settings* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_set_settings")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldSetSettings(void* world, Settings* settings);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_gravity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial Vector3 WorldGravity(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_world_set_gravity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void WorldSetGravity(void* world, Vector3 gravity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyDefInit(BodyDef* def);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus BodyCreate(void* world, BodyDef* def, Body* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyDestroy(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint BodyCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_get")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool BodyGet(void* world, Body body, BodyState* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_transforms")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint BodyTransforms(void* world, Body* bodies, nuint count, Transform* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_transform")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetTransform(void* world, Body body, Vector3 position, Quaternion rotation);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_linear_velocity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetLinearVelocity(void* world, Body body, Vector3 velocity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_angular_velocity")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetAngularVelocity(void* world, Body body, Vector3 velocity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_force")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyForce(void* world, Body body, Vector3 force, Vector3 point);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_force_to_center")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyForceToCenter(void* world, Body body, Vector3 force);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_torque")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyTorque(void* world, Body body, Vector3 torque);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_impulse")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyImpulse(void* world, Body body, Vector3 impulse, Vector3 point);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_impulse_to_center")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyImpulseToCenter(void* world, Body body, Vector3 impulse);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_apply_angular_impulse")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyApplyAngularImpulse(void* world, Body body, Vector3 impulse);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_wake")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyWake(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_update_mass")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodyUpdateMass(void* world, Body body);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_damping")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetDamping(void* world, Body body, float linear, float angular);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_gravity_scale")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetGravityScale(void* world, Body body, float scale);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_allow_sleep")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetAllowSleep(void* world, Body body, [MarshalAs(UnmanagedType.U1)] bool allow);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_set_lock_rotation")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void BodySetLockRotation(void* world, Body body, [MarshalAs(UnmanagedType.U1)] bool locked);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_body_shapes")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint BodyShapes(void* world, Body body, Shape* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_collision_exception_add")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus ExceptionAdd(void* world, Body first, Body second);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_collision_exception_remove")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ExceptionRemove(void* world, Body first, Body second);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_shape_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ShapeDefInit(ShapeDef* def, Geometry geometry);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_shape_add")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus ShapeAdd(void* world, Body body, ShapeDef* def, Shape* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_shape_remove")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void ShapeRemove(void* world, Shape shape);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_shape_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint ShapeCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_shape_get")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool ShapeGet(void* world, Shape shape, ShapeDef* def, Body* body, Transform* placed);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_joint_def_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointDefInit(JointDef* def, Body first, Body second);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_frames_at")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void FramesAt(Transform first, Transform second, Transform at, Transform* frameA, Transform* frameB);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_joint_create")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial PhysicsStatus JointCreate(void* world, JointDef* def, Joint* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_joint_destroy")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void JointDestroy(void* world, Joint joint);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_joint_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint JointCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_begin_events")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ContactEvent* BeginEvents(void* world, nuint* count);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_end_events")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial ContactEvent* EndEvents(void* world, nuint* count);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_touching_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint TouchingCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_awake_count")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint AwakeCount(void* world);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_query_filter_init")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial void QueryFilterInit(QueryFilter* filter);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_cast_ray")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool CastRay(void* world, Vector3 origin, Vector3 translation, QueryFilter* filter, RayHit* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_cast_ray_all")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint CastRayAll(void* world, Vector3 origin, Vector3 translation, QueryFilter* filter, RayHit* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_cast_shape")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    [return: MarshalAs(UnmanagedType.U1)]
    internal static partial bool CastShape(void* world, Geometry* geometry, Transform placed, Vector3 translation, QueryFilter* filter, ShapeHit* output);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_overlap_shape")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint OverlapShape(void* world, Geometry* geometry, Transform placed, QueryFilter* filter, Shape* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_penetrations")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint Penetrations(void* world, Geometry* geometry, Transform placed, QueryFilter* filter, Penetration* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_overlap_point")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint OverlapPoint(void* world, Vector3 point, QueryFilter* filter, Shape* output, nuint capacity);

    [LibraryImport(Library, EntryPoint = "fx_physics3d_overlap_aabb")]
    [UnmanagedCallConv(CallConvs = [typeof(CallConvCdecl)])]
    internal static partial nuint OverlapAabb(void* world, Aabb box, QueryFilter* filter, Shape* output, nuint capacity);
}
