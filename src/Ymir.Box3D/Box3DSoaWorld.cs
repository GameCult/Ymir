using System.Buffers;
using System.Diagnostics;
using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

namespace Ymir.Box3D;

public enum Box3DSoaKind : uint
{
    Sphere = 0,
    StaticBox = 1,
    Capsule = 2,
    Box = 3,
    /// <summary>A kinematic body with no shape: it never collides or is hit, and only <see cref="Box3DSoaWorld.SetAnchorTarget"/> moves it.</summary>
    Anchor = 4,
    /// <summary>The kind lane of a removed body (a tombstone, from RemoveBody): every other lane reads 0 and the parent -1.</summary>
    Removed = 5,
    /// <summary>A static heightfield terrain body whose native heightfield data is owned by the world until removed or disposed.</summary>
    StaticHeightField = 6,
    /// <summary>A static triangle mesh body whose native mesh data is owned by the world until removed or disposed.</summary>
    StaticMesh = 7
}

public enum Box3DSoaJointKind : uint
{
    Revolute = 0,
    Spherical = 1,
    Weld = 2,
    /// <summary>Position springs pulling body B's frame onto body A's, bounded by a maximum force and torque.</summary>
    Motor = 3,
    /// <summary>The kind lane of a retired joint (a tombstone, from DestroyJoint): bodies read -1 and every other lane 0.</summary>
    Removed = 4
}

[Flags]
public enum Box3DSoaBodyFlags : uint
{
    None = 0,
    LockAngularX = 1u << 0,
    LockAngularY = 1u << 1,
    LockAngularZ = 1u << 2,
    DisableContactRecycling = 1u << 3,
    /// <summary>Creates a Box3D sensor shape (overlap begin/end facts, no solid collision response). Refused on <see cref="Box3DSoaKind.Anchor"/>.</summary>
    IsSensor = 1u << 4
}

[Flags]
public enum Box3DSoaQueryMask : uint
{
    Static = 1u << 0,
    Dynamic = 1u << 1,
    Sensors = 1u << 2,
    All = Static | Dynamic
}

/// <summary>Native layout of <c>ymir_box3d_soa_filter</c>: collision category bits, accepted mask bits, and group index.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Box3DSoaFilter
{
    public ulong CategoryBits { get; init; }
    public ulong MaskBits { get; init; }
    public int GroupIndex { get; init; }
    private readonly uint _pad;

    public Box3DSoaFilter(ulong categoryBits, ulong maskBits, int groupIndex = 0)
    {
        CategoryBits = categoryBits;
        MaskBits = maskBits;
        GroupIndex = groupIndex;
        _pad = 0;
    }

    public static Box3DSoaFilter Default => new(ulong.MaxValue, ulong.MaxValue, 0);
    public static Box3DSoaFilter None => new(0, 0, 0);
    public static Box3DSoaFilter Layer(ulong bits, int groupIndex = 0) => new(bits, bits, groupIndex);
}

/// <summary>Symmetric query filter for ray and shape casts: query <see cref="CategoryBits"/> vs shape <c>MaskBits</c> and shape <c>CategoryBits</c> vs query <see cref="MaskBits"/>.</summary>
public readonly record struct Box3DSoaQueryFilter(ulong CategoryBits, ulong MaskBits)
{
    public static Box3DSoaQueryFilter Default => new(ulong.MaxValue, ulong.MaxValue);
    public static Box3DSoaQueryFilter Layer(ulong bits) => new(bits, bits);
}

/// <summary>Native layout of <c>ymir_box3d_soa_body_desc</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaBodyDesc
{
    public ulong StableId;
    public uint Kind;
    public int Parent;
    public int Limb;
    public uint Flags;
    public float PositionX, PositionY, PositionZ;
    public float RotationX, RotationY, RotationZ, RotationW;
    public float VelocityX, VelocityY, VelocityZ;
    public float Size0, Size1, Size2;
    public float Density, Friction, Restitution, RollingResistance;
    public ulong MaterialId;
    public Box3DSoaFilter Filter;
}

/// <summary>Native layout of <c>ymir_box3d_soa_joint_desc</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaJointDesc
{
    public uint Kind;
    public int BodyA;
    public int BodyB;
    public uint EnableLimit;
    public float AnchorX, AnchorY, AnchorZ;
    public float AxisX, AxisY, AxisZ;
    public float Lower, Upper, ConeAngle;
    public float LinearHertz, LinearDamping, MaxForce, AngularHertz, AngularDamping, MaxTorque;
    public float ForceThreshold, TorqueThreshold;
}

/// <summary>Native layout of <c>ymir_box3d_soa_ray_hit</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaRayHitNative
{
    public int Hit;
    public int Lane;
    public ulong StableId;
    public float PointX, PointY, PointZ;
    public float NormalX, NormalY, NormalZ;
    public float Fraction;
    public uint Reserved;
}

/// <summary>Native layout of <c>ymir_box3d_soa_shape_cast_hit</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaShapeCastHitNative
{
    public int Hit;
    public int StartedSolid;
    public int Lane;
    public int Pad;
    public ulong StableId;
    public float PointX, PointY, PointZ;
    public float NormalX, NormalY, NormalZ;
    public float Fraction;
}

/// <summary>
/// A particle's identity: its lane and the slot's generation when it was made. Native layout of <c>ymir_handle</c>.
/// Converts to the lane for reading lanes; commands refuse a handle from an earlier occupant of the slot.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Box3DSoaParticleHandle(int Lane, uint Generation)
{
    public static implicit operator int(Box3DSoaParticleHandle handle) => handle.Lane;
}

/// <summary>The constraint lane sets. Native numbering: a particle is set 0.</summary>
public enum Box3DSoaConstraintType : uint
{
    Distance = 1,
    Bend = 2,
    Attachment = 3,
    /// <summary>A wet patch: settled liquid on a body or a solid particle.</summary>
    Wet = 4,
    /// <summary>A liquid sensor: a sphere fixed in a body that reads the liquid volume inside it each step.</summary>
    Sensor = 5
}

/// <summary>A constraint's identity: its type, lane and the slot's generation when it was made.</summary>
public readonly record struct Box3DSoaConstraintHandle(Box3DSoaConstraintType Type, int Lane, uint Generation)
{
    public static implicit operator int(Box3DSoaConstraintHandle handle) => handle.Lane;
}

/// <summary>The phase word: bits 0-19 are the group; the flags are the only other bits.</summary>
public static class Box3DSoaPhase
{
    public const uint GroupMask = 0xFFFFFu;
    /// <summary>Particles of one group collide (both must set it).</summary>
    public const uint SelfCollide = 1u << 20;
    /// <summary>...except pairs closer than 1.5 (ri + rj) in the rest pose (either may carry it).</summary>
    public const uint SelfFilter = 1u << 21;
    /// <summary>A fluid particle: number density, not contact, with other fluid; contact with solids. Fluid holds no distance, bend or attachment.</summary>
    public const uint Fluid = 1u << 22;
    /// <summary>Left out of the solid contact grid: no contact with another non-fluid particle. Bodies stop it and fluid still meets it. Refused with <see cref="Fluid"/>.</summary>
    public const uint NoParticleContact = 1u << 23;

    public static uint Of(uint group, bool selfCollide = false, bool selfFilter = false, bool fluid = false, bool noParticleContact = false) =>
        (group & GroupMask) | (selfCollide ? SelfCollide : 0u) | (selfFilter ? SelfFilter : 0u) | (fluid ? Fluid : 0u) |
        (noParticleContact ? NoParticleContact : 0u);
}

/// <summary>Capacities of the particle state; <c>null</c> or all zero is a world without particles (ABI 8 behaviour).</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct Box3DSoaParticleCapacities(int Particles, int Distances, int Bends, int Attachments, int Tethers, int Materials, int Fluid = 0, int Wets = 0, int Sensors = 0);

/// <summary>Native layout of <c>ymir_particle_desc</c>: a particle to create. Mass kg (0 = immovable); rest is its place in the rest pose.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Box3DSoaParticleDesc
{
    public float X, Y, Z;
    public float RestX, RestY, RestZ;
    public float VelocityX, VelocityY, VelocityZ;
    public float Mass, Radius;
    public uint Phase, Material;

    /// <summary>A particle at <paramref name="position"/>, its rest pose the same place unless <paramref name="rest"/> says otherwise.</summary>
    public Box3DSoaParticleDesc((float X, float Y, float Z) position, float mass, float radius, uint phase = 0, uint material = 0, (float X, float Y, float Z)? rest = null, (float X, float Y, float Z) velocity = default)
    {
        (X, Y, Z) = position;
        (RestX, RestY, RestZ) = rest ?? position;
        (VelocityX, VelocityY, VelocityZ) = velocity;
        Mass = mass; Radius = radius; Phase = phase; Material = material;
    }
}

/// <summary>Native layout of <c>ymir_distance_desc</c>. <c>Rest</c> &lt; 0 takes the rest-pose length; compliance is m/N.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Box3DSoaDistanceDesc
{
    public Box3DSoaParticleHandle A, B;
    public float Rest, Compliance;

    public Box3DSoaDistanceDesc(Box3DSoaParticleHandle a, Box3DSoaParticleHandle b, float compliance = 0f, float rest = -1f)
    {
        A = a; B = b; Rest = rest; Compliance = compliance;
    }
}

/// <summary>
/// Native layout of <c>ymir_bend_desc</c>: a bend over two distances that share one particle. A compliance &lt; 0 switches
/// the soft pass off, a max angle (radians from straight) &lt; 0 the hard limit.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public struct Box3DSoaBendDesc
{
    public int E1;
    public uint G1;
    public int E2;
    public uint G2;
    public float Compliance, MaxAngle;

    public Box3DSoaBendDesc(Box3DSoaConstraintHandle e1, Box3DSoaConstraintHandle e2, float compliance = 1e-4f, float maxAngle = -1f)
    {
        E1 = e1.Lane; G1 = e1.Generation; E2 = e2.Lane; G2 = e2.Generation; Compliance = compliance; MaxAngle = maxAngle;
    }
}

/// <summary>
/// Native layout of <c>ymir_attachment_desc</c>; see <see cref="Box3DSoaWorld.Attach(Box3DSoaAttachKind, Box3DSoaParticleHandle, int, ValueTuple{float, float, float}, float, bool, bool, bool)"/>
/// for the fields.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public struct Box3DSoaAttachmentDesc
{
    public uint Kind;
    public uint Flags;
    public Box3DSoaParticleHandle Particle;
    public int Body;
    public float PointX, PointY, PointZ;
    public float Compliance;
    public uint Reserved;

    public Box3DSoaAttachmentDesc(
        Box3DSoaAttachKind kind, Box3DSoaParticleHandle particle, int target = -1, (float X, float Y, float Z) point = default,
        float compliance = 0f, bool tether = false, bool limb = false, bool oneWay = false)
    {
        Kind = (uint)kind;
        Flags = (tether ? 1u : 0u) | (limb ? 2u : 0u) | (oneWay ? 4u : 0u);
        Particle = particle;
        Body = target;
        PointX = point.X; PointY = point.Y; PointZ = point.Z;
        Compliance = compliance;
        Reserved = 0;
    }
}

/// <summary>Native layout of <c>ymir_sensor_desc</c>: a sphere of <c>Radius</c> m (&gt; 0) centred on <c>Point</c> in the frame of body lane <c>Body</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaSensorDesc
{
    public int Body;
    public float PointX, PointY, PointZ;
    public float Radius;
}

/// <summary>Native layout of <c>ymir_material_desc</c>.</summary>
[StructLayout(LayoutKind.Sequential)]
internal struct Box3DSoaMaterialDesc
{
    public float Friction;
    public float Viscosity;
    public float WetFriction;
    public uint Pad;
    public ulong MaterialId;
}

public enum Box3DSoaAttachKind : uint
{
    /// <summary>The particle to a point fixed in a body: <c>target</c> is the body lane, <c>point</c> is in the body's frame.</summary>
    Body = 0,
    /// <summary>The particle to a world point (<c>point</c>); <c>target</c> is ignored.</summary>
    Static = 1,
    /// <summary>The kind lane of a removed attachment (a tombstone).</summary>
    Removed = 2
}

/// <summary>
/// A joint's identity: its lane and the slot's generation when it was added. Converts to the lane for reading lanes;
/// <see cref="Box3DSoaWorld.DestroyJoint"/> takes the whole handle and refuses one from an earlier occupant of the slot.
/// </summary>
public readonly record struct Box3DSoaJointHandle(int Lane, uint Generation)
{
    public static implicit operator int(Box3DSoaJointHandle handle) => handle.Lane;
}

/// <summary>
/// A body's identity: its lane and the lane's generation when it was added. Converts to the lane for reading lanes and for every
/// parameter that names a body; <see cref="Box3DSoaWorld.RemoveBody"/> takes the whole handle and refuses one from an earlier occupant of the lane.
/// </summary>
public readonly record struct Box3DSoaBodyHandle(int Lane, uint Generation)
{
    public static implicit operator int(Box3DSoaBodyHandle handle) => handle.Lane;
}

/// <summary>The closest hit of a ray. <see cref="Hit"/> false is a miss and every other field is then default.</summary>
public readonly record struct Box3DSoaRayHit(
    bool Hit, int Lane, ulong StableId, (float X, float Y, float Z) Point, (float X, float Y, float Z) Normal, float Fraction);

/// <summary>The closest hit of a shape cast. <see cref="StartedSolid"/> is true when an initial overlap was encountered.</summary>
public readonly record struct Box3DSoaShapeCastHit(
    bool Hit, bool StartedSolid, int Lane, ulong StableId,
    (float X, float Y, float Z) Point, (float X, float Y, float Z) Normal, float Fraction);

/// <summary>Native layout of <c>ymir_box3d_soa_view</c>: counts, then one pointer per lane.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct Box3DSoaViewNative
{
    public uint AbiVersion;
    public int Count;
    public int Capacity;
    public int JointCount;
    public int JointCapacity;
    public uint Reserved;
    public ulong StepCount;
    public int ParticleCount;
    public int ParticleCapacity;
    public int FluidNeighbourOverflow;
    public int DistanceCount;
    public int DistanceCapacity;
    public int BendCount;
    public int BendCapacity;
    public int AttachmentCount;
    public int AttachmentCapacity;
    public int TetherCount;
    public int TetherCapacity;
    public int MaterialCapacity;
    public int WetCount;
    public int SensorCount;
    public ulong* StableId;
    public uint* Kind;
    public int* Parent;
    public int* Limb;
    public float* Size0;
    public float* Size1;
    public float* Size2;
    public float* PositionX;
    public float* PositionY;
    public float* PositionZ;
    public float* RotationX;
    public float* RotationY;
    public float* RotationZ;
    public float* RotationW;
    public float* VelocityX;
    public float* VelocityY;
    public float* VelocityZ;
    public float* AngularVelocityX;
    public float* AngularVelocityY;
    public float* AngularVelocityZ;
    public float* ForceX;
    public float* ForceY;
    public float* ForceZ;
    public float* TorqueX;
    public float* TorqueY;
    public float* TorqueZ;
    public uint* JointKind;
    public int* JointBodyA;
    public int* JointBodyB;
    public float* JointAngle;
    public float* JointFrameX;
    public float* JointFrameY;
    public float* JointFrameZ;
    public float* JointFrameW;
    public float* JointRotationX;
    public float* JointRotationY;
    public float* JointRotationZ;
    public float* JointRotationW;
    public float* JointAngularVelocityX;
    public float* JointAngularVelocityY;
    public float* JointAngularVelocityZ;
    public float* JointOriginX;
    public float* JointOriginY;
    public float* JointOriginZ;
    public float* JointConstraintForceX;
    public float* JointConstraintForceY;
    public float* JointConstraintForceZ;
    public float* JointConstraintTorqueX;
    public float* JointConstraintTorqueY;
    public float* JointConstraintTorqueZ;
    public float* ContactImpulse;
    public int* ContactCount;
    public ulong* MaterialId;
    public float* Mass;
    public uint* BodyGeneration;
    public uint* JointGeneration;
    public float* ParticleImpulseX;
    public float* ParticleImpulseY;
    public float* ParticleImpulseZ;
    public float* ParticleX;
    public float* ParticleY;
    public float* ParticleZ;
    public float* ParticleVx;
    public float* ParticleVy;
    public float* ParticleVz;
    public float* ParticleRadius;
    public float* ParticleInvMass;
    public float* ParticleRestX;
    public float* ParticleRestY;
    public float* ParticleRestZ;
    public uint* ParticlePhase;
    public uint* ParticleMaterial;
    public uint* ParticleLive;
    public uint* ParticleGeneration;
    public ulong* ParticleRemovedAt;
    public int* ParticleComponent;
    public float* ParticleDensity;
    public int* DistanceA;
    public int* DistanceB;
    public float* DistanceRest;
    public float* DistanceCompliance;
    public float* DistanceTension;
    public uint* DistanceLive;
    public uint* DistanceGeneration;
    public ulong* DistanceRemovedAt;
    public int* BendE1;
    public int* BendE2;
    public int* BendA;
    public int* BendB;
    public int* BendC;
    public float* BendRest;
    public float* BendLimit;
    public float* BendCompliance;
    public uint* BendLive;
    public uint* BendGeneration;
    public ulong* BendRemovedAt;
    public uint* AttachmentKind;
    public uint* AttachmentFlags;
    public uint* AttachmentGeneration;
    public int* AttachmentParticle;
    public int* AttachmentBody;
    public float* AttachmentPointX;
    public float* AttachmentPointY;
    public float* AttachmentPointZ;
    public float* AttachmentCompliance;
    public float* AttachmentForceX;
    public float* AttachmentForceY;
    public float* AttachmentForceZ;
    public ulong* AttachmentRemovedAt;
    public int* TetherAtt;
    public int* TetherParticle;
    public int* TetherParent;
    public int* TetherEdge;
    public int* TetherOther;
    public float* TetherBound;
    public float* MaterialFriction;
    public ulong* MaterialTableId;
    public float* MaterialViscosity;
    public int* SupportBody;
    public int* SupportParticle;
    public int* WetBody;
    public int* WetParticle;
    public float* WetX;
    public float* WetY;
    public float* WetZ;
    public float* WetRadius;
    public float* WetPatchVolume;
    public uint* WetMaterial;
    public uint* WetLive;
    public uint* WetGeneration;
    public ulong* WetRemovedAt;
    public float* BodyWetVolume;
    public float* MaterialWetFriction;
    public int* SensorBody;
    public float* SensorX;
    public float* SensorY;
    public float* SensorZ;
    public float* SensorRadius;
    public float* SensorLiquidVolume;
    public float* SensorWetVolume;
    public uint* SensorLive;
    public uint* SensorGeneration;
    public ulong* SensorRemovedAt;
    public uint* ParticlePinned;
    public int* ParticleAnchor;
}

/// <summary>Native layout of <c>ymir_box3d_soa_facts</c>: counts, dropped counters, then three pointers.</summary>
[StructLayout(LayoutKind.Sequential)]
internal unsafe struct Box3DSoaFactsNative
{
    public uint BeginCount;
    public uint EndCount;
    public uint HitCount;
    public uint FactCapacity;
    public uint BeginDropped;
    public uint EndDropped;
    public uint HitDropped;
    public uint Reserved;
    public Box3DSoaTouch* Begin;
    public Box3DSoaTouch* End;
    public Box3DSoaHit* Hit;
    public Box3DSoaOverload* Overload;
    public uint OverloadCount;
    public uint Reserved2;
    public uint BodyRemovedCount;
    public uint JointRemovedCount;
    public Box3DSoaBodyRemoved* BodyRemoved;
    public Box3DSoaJointRemoved* JointRemoved;
    public uint TouchingCount;
    public uint TouchingDropped;
    public Box3DSoaTouch* Touching;
    public uint SensorBeginCount;
    public uint SensorEndCount;
    public uint SensorBeginDropped;
    public uint SensorEndDropped;
    public Box3DSoaTouch* SensorBegin;
    public Box3DSoaTouch* SensorEnd;
}

/// <summary>A body removed by RemoveBody since the previous step, published by the next one. The lane and generation are the dead handle's;
/// <see cref="WetPatches"/> and <see cref="WetVolume"/> (m^3) are the wet patches its removal took with it.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Box3DSoaBodyRemoved
{
    public readonly int Lane;
    public readonly uint Generation;
    public readonly ulong StableId;
    public readonly uint WetPatches;
    public readonly float WetVolume;
}

/// <summary>A joint retired since the previous step, published by the next one: by DestroyJoint (<see cref="WithBody"/> 0) or because RemoveBody
/// removed a body it named (1). The lane and generation are the dead handle's; the bodies are the two it joined.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Box3DSoaJointRemoved
{
    public readonly int Lane;
    public readonly uint Generation;
    public readonly int BodyA;
    public readonly int BodyB;
    public readonly uint WithBody;
}

/// <summary>A joint whose load reached its threshold in the step just taken, with the load (world frame; N and N m) Box3D reports for it after the step. The joint stays: Ymir never removes on a threshold.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Box3DSoaOverload
{
    public readonly int JointLane;
    public readonly uint JointGeneration;
    public readonly float ForceX, ForceY, ForceZ;
    public readonly float TorqueX, TorqueY, TorqueZ;
}

/// <summary>A begin or end of touch, or a pair touching after the step: the two bodies' lane indices and the two shapes' stable ids.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Box3DSoaTouch
{
    public readonly int LaneA;
    public readonly int LaneB;
    public readonly ulong StableIdA;
    public readonly ulong StableIdB;
}

/// <summary>A touch that approached faster than the world's hit threshold. Normal points from A to B.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Box3DSoaHit
{
    public readonly int LaneA;
    public readonly int LaneB;
    public readonly ulong StableIdA;
    public readonly ulong StableIdB;
    public readonly float PointX, PointY, PointZ;
    public readonly float NormalX, NormalY, NormalZ;
    /// <summary>Metres per second, always positive.</summary>
    public readonly float ApproachSpeed;
    /// <summary>Normal impulse (N s) the pair's contact delivered over the whole step: the exact sum of Box3D's stepNormalImpulse over the manifold of the two shapes. Normal channel only.</summary>
    public readonly float Impulse;
    public readonly ulong MaterialA;
    public readonly ulong MaterialB;
}

/// <summary>Facts past <see cref="Box3DSoaWorld"/>'s fact capacity that the last step could not keep.</summary>
public readonly record struct Box3DSoaDropped(
    uint Begin, uint End, uint Hit, uint Touching, uint SensorBegin = 0, uint SensorEnd = 0);

/// <summary>
/// What Box3D reported for the step just taken, in Box3D's event order: spans over native buffers that
/// are fixed for the world's life and rewritten by every step, so they are valid until the next
/// <see cref="Box3DSoaWorld.Step"/> and invalid once the world is disposed.
/// </summary>
public readonly unsafe ref struct Box3DSoaFacts
{
    private readonly Box3DSoaFactsNative _f;
    private readonly Box3DSoaWorld _world;

    internal Box3DSoaFacts(Box3DSoaFactsNative f, Box3DSoaWorld world)
    {
        _f = f;
        _world = world;
    }

    private ReadOnlySpan<T> Facts<T>(T* p, uint n) where T : unmanaged
    {
        _world.ThrowIfDisposed();
        return new(p, (int)n);
    }

    public ReadOnlySpan<Box3DSoaTouch> Begin => Facts(_f.Begin, _f.BeginCount);
    public ReadOnlySpan<Box3DSoaTouch> End => Facts(_f.End, _f.EndCount);
    /// <summary>Each pair of bodies touching after the step, once, <c>LaneA &lt; LaneB</c>, in lane then Box3D contact order: the read that fills <c>ContactCount</c>.</summary>
    public ReadOnlySpan<Box3DSoaTouch> Touching => Facts(_f.Touching, _f.TouchingCount);
    /// <summary>Sensor overlap begin facts for the step (<c>LaneA</c> = sensor, <c>LaneB</c> = visitor).</summary>
    public ReadOnlySpan<Box3DSoaTouch> SensorBegin => Facts(_f.SensorBegin, _f.SensorBeginCount);
    /// <summary>Sensor overlap end facts for the step (<c>LaneA</c> = sensor, <c>LaneB</c> = visitor).</summary>
    public ReadOnlySpan<Box3DSoaTouch> SensorEnd => Facts(_f.SensorEnd, _f.SensorEndCount);
    public ReadOnlySpan<Box3DSoaHit> Hit => Facts(_f.Hit, _f.HitCount);
    /// <summary>Joints that reached a force or torque threshold in the last step (at most once each), in Box3D's joint order.</summary>
    public ReadOnlySpan<Box3DSoaOverload> Overloads => Facts(_f.Overload, _f.OverloadCount);
    /// <summary>Bodies removed since the previous step, in removal order. A touch such a body was in ends in <see cref="End"/> by its old lane and stable id.</summary>
    public ReadOnlySpan<Box3DSoaBodyRemoved> BodiesRemoved => Facts(_f.BodyRemoved, _f.BodyRemovedCount);
    /// <summary>Joints retired since the previous step, in removal order: every DestroyJoint and every joint a RemoveBody took.</summary>
    public ReadOnlySpan<Box3DSoaJointRemoved> JointsRemoved => Facts(_f.JointRemoved, _f.JointRemovedCount);
    public Box3DSoaDropped Dropped => new(
        _f.BeginDropped, _f.EndDropped, _f.HitDropped, _f.TouchingDropped,
        _f.SensorBeginDropped, _f.SensorEndDropped);
    public int Capacity => (int)_f.FactCapacity;
}

internal static unsafe partial class Box3DSoaNative
{
    private const string Library = "ymir_box3d";

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_abi_version();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_view_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_body_desc_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_filter_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_joint_desc_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_facts_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_touch_fact_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_ray_hit_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_shape_cast_hit_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_hit_fact_size();

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_create(int capacity, int jointCapacity, float gx, float gy, float gz, int factCapacity, float hitThreshold, Box3DSoaParticleCapacities* particles, out nint world);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial void ymir_box3d_soa_destroy(nint world);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_body(nint world, in Box3DSoaBodyDesc desc, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_compile_heightfield(
        float* heights, int countX, int countZ, float scaleX, float scaleY, float scaleZ,
        float minHeight, float maxHeight, out nint compiled);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial void ymir_box3d_soa_destroy_compiled_heightfield(nint compiled);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_compile_mesh(
        float* verticesXyz, int vertexCount, int* triangleIndices, int triangleCount, out nint compiled);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial void ymir_box3d_soa_destroy_compiled_mesh(nint compiled);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_compiled_static_heightfield(
        nint world, ulong stableId, float originX, float originY, float originZ,
        ref nint compiledIo, float friction, float restitution, ulong materialId, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_compiled_static_mesh(
        nint world, ulong stableId, float originX, float originY, float originZ,
        ref nint compiledIo, float friction, float restitution, ulong materialId, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_swap_static_heightfield(
        nint world, int lane, uint generation, float originX, float originY, float originZ,
        ref nint compiledIo, float friction, float restitution, ulong materialId, out uint outGeneration);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_swap_static_mesh(
        nint world, int lane, uint generation, float originX, float originY, float originZ,
        ref nint compiledIo, float friction, float restitution, ulong materialId, out uint outGeneration);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_static_heightfield(
        nint world, ulong stableId, float originX, float originY, float originZ,
        float* heights, int countX, int countZ, float scaleX, float scaleY, float scaleZ,
        float minHeight, float maxHeight, float friction, float restitution, ulong materialId, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_static_mesh(
        nint world, ulong stableId, float originX, float originY, float originZ,
        float* verticesXyz, int vertexCount, int* triangleIndices, int triangleCount,
        float friction, float restitution, ulong materialId, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_add_joint(nint world, in Box3DSoaJointDesc desc, out int index);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_step(nint world, float timeStep, int subStepCount);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_get_view(nint world, out Box3DSoaViewNative view);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_get_facts(nint world, out Box3DSoaFactsNative facts);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_destroy_joint(nint world, int joint, uint generation);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_remove_body(nint world, int lane, uint generation);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_free_body_slots(nint world);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_joint_thresholds(nint world, int joint, uint generation, float forceThreshold, float torqueThreshold);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_free_joint_slots(nint world);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_anchor_target(nint world, int lane, float* position, float* rotation, float timeStep);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_apply_impulse(nint world, int lane, float* impulse, float* point);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_body_filter(nint world, int lane, uint generation, in Box3DSoaFilter filter);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_cast_ray_closest(
        nint world, float* origin, float* translation,
        int ignoreLane, uint queryMask, ulong categoryBits, ulong maskBits, out Box3DSoaRayHitNative hit);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_cast_capsule_closest(
        nint world, float* origin, float radius, float halfLength, float* translation,
        int ignoreLane, uint queryMask, ulong categoryBits, ulong maskBits, out Box3DSoaShapeCastHitNative hit);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_body_motion(
        nint world, int lane, uint generation, uint mask,
        float* position, float* rotation, float* linVel, float* angVel);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial uint ymir_box3d_soa_get_particle_desc_size(uint which);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_create_particles(nint world, int n, Box3DSoaParticleDesc* desc, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_destroy_particles(nint world, int n, Box3DSoaParticleHandle* handles);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_create_distances(nint world, int n, Box3DSoaDistanceDesc* desc, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_create_bends(nint world, int n, Box3DSoaBendDesc* desc, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_attach(nint world, int n, Box3DSoaAttachmentDesc* desc, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_pinned(nint world, int n, Box3DSoaParticleHandle* particles, uint pinned);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_create_sensors(nint world, int n, Box3DSoaSensorDesc* desc, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_settle(nint world, int n, Box3DSoaParticleHandle* handles, Box3DSoaParticleHandle* output);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_take_wet(nint world, int n, Box3DSoaParticleHandle* sensors, float* volumes, float* taken);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_remove(nint world, uint type, int n, Box3DSoaParticleHandle* handles);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_set_material(nint world, int index, in Box3DSoaMaterialDesc desc);

    [LibraryImport(Library)]
    [UnmanagedCallConv(CallConvs = [typeof(System.Runtime.CompilerServices.CallConvCdecl)])]
    internal static partial int ymir_box3d_soa_free_slots(nint world, uint laneSet);
}

/// <summary>
/// The lanes of a <see cref="Box3DSoaWorld"/>: contiguous native arrays, one per component, indexed
/// by body. Each accessor is a span over native memory, not a copy. The pointers are fixed for the
/// world's life, the contents change only inside <see cref="Box3DSoaWorld.Step"/>, and every span is
/// invalid once the world is disposed.
/// </summary>
public readonly unsafe struct Box3DSoaView
{
    private readonly Box3DSoaViewNative _v;
    private readonly Box3DSoaWorld? _world;

    private ReadOnlySpan<T> Lane<T>(T* p, int n) where T : unmanaged
    {
        (_world ?? throw new InvalidOperationException("This Box3DSoaView has no world; take it from Box3DSoaWorld.View.")).ThrowIfDisposed();
        return p == null || n <= 0 ? ReadOnlySpan<T>.Empty : new(p, n);
    }

    private Span<T> Write<T>(T* p, int n) where T : unmanaged
    {
        (_world ?? throw new InvalidOperationException("This Box3DSoaView has no world; take it from Box3DSoaWorld.View.")).ThrowIfDisposed();
        return p == null || n <= 0 ? Span<T>.Empty : new(p, n);
    }

    internal Box3DSoaView(Box3DSoaViewNative v, Box3DSoaWorld world)
    {
        _v = v;
        _world = world;
    }

    /// <summary>Bodies at the moment this view was taken: take it after the last Add. Only the lane contents are live.</summary>
    public int Count => _v.Count;
    public int Capacity => _v.Capacity;

    public ReadOnlySpan<ulong> StableId => Lane(_v.StableId, Count);
    public ReadOnlySpan<uint> Kind => Lane(_v.Kind, Count);
    /// <summary>Lane index of the body's parent in the limb tree, or -1 for a root. Set at creation, not used by Box3D.</summary>
    public ReadOnlySpan<int> Parent => Lane(_v.Parent, Count);
    /// <summary>The caller's limb label for the body. Set at creation, not used by Box3D.</summary>
    public ReadOnlySpan<int> Limb => Lane(_v.Limb, Count);
    /// <summary>The body's shape size, read-only, set at creation and never changed by Step. Size0 is the sphere or
    /// capsule radius, or the box half-extent x; Size1 is the capsule half-length (along local Y) or the box half-extent y;
    /// Size2 is the box half-extent z. Unused components are 0. Shapes are centred on the body origin.</summary>
    public ReadOnlySpan<float> Size0 => Lane(_v.Size0, Count);
    public ReadOnlySpan<float> Size1 => Lane(_v.Size1, Count);
    public ReadOnlySpan<float> Size2 => Lane(_v.Size2, Count);
    public ReadOnlySpan<float> PositionX => Lane(_v.PositionX, Count);
    public ReadOnlySpan<float> PositionY => Lane(_v.PositionY, Count);
    public ReadOnlySpan<float> PositionZ => Lane(_v.PositionZ, Count);
    /// <summary>Unit quaternion, x y z w.</summary>
    public ReadOnlySpan<float> RotationX => Lane(_v.RotationX, Count);
    public ReadOnlySpan<float> RotationY => Lane(_v.RotationY, Count);
    public ReadOnlySpan<float> RotationZ => Lane(_v.RotationZ, Count);
    public ReadOnlySpan<float> RotationW => Lane(_v.RotationW, Count);
    public ReadOnlySpan<float> VelocityX => Lane(_v.VelocityX, Count);
    public ReadOnlySpan<float> VelocityY => Lane(_v.VelocityY, Count);
    public ReadOnlySpan<float> VelocityZ => Lane(_v.VelocityZ, Count);
    public ReadOnlySpan<float> AngularVelocityX => Lane(_v.AngularVelocityX, Count);
    public ReadOnlySpan<float> AngularVelocityY => Lane(_v.AngularVelocityY, Count);
    public ReadOnlySpan<float> AngularVelocityZ => Lane(_v.AngularVelocityZ, Count);

    // Write lanes: the caller's per-body world force (N, at the centre of mass) and torque (N m), written
    // in place before a step. Step applies them to the dynamic bodies and clears them, so a lane holds one
    // step's intent. A non-finite value makes Step throw before any body is touched.
    public Span<float> ForceX => Write(_v.ForceX, Count);
    public Span<float> ForceY => Write(_v.ForceY, Count);
    public Span<float> ForceZ => Write(_v.ForceZ, Count);
    public Span<float> TorqueX => Write(_v.TorqueX, Count);
    public Span<float> TorqueY => Write(_v.TorqueY, Count);
    public Span<float> TorqueZ => Write(_v.TorqueZ, Count);

    // Contact lanes, read-only, refreshed by every Step.
    /// <summary>N s: the normal impulse the body's touching contact points delivered over the whole step, exact (the sum of Box3D's stepNormalImpulse). Normal channel only. A resting load is this over dt. 0 for a body touching nothing.</summary>
    public ReadOnlySpan<float> ContactImpulse => Lane(_v.ContactImpulse, Count);
    /// <summary>Number of touching contacts.</summary>
    public ReadOnlySpan<int> ContactCount => Lane(_v.ContactCount, Count);
    /// <summary>The material id the body was added with (0 by default).</summary>
    public ReadOnlySpan<ulong> MaterialId => Lane(_v.MaterialId, Count);
    /// <summary>kg, from Box3D at create (density and shape); 0 for static, kinematic, anchor and removed lanes.</summary>
    public ReadOnlySpan<float> Mass => Lane(_v.Mass, Count);
    /// <summary>Per body lane, the number of times it has been removed. A body's handle is its lane and the generation read when it was added;
    /// <see cref="Box3DSoaWorld.RemoveBody"/> refuses a handle from an earlier occupant of the lane. <see cref="Count"/> is the high-water mark of lanes
    /// ever used: a lane with kind <see cref="Box3DSoaKind.Removed"/> is free (reused once a step has completed).</summary>
    public ReadOnlySpan<uint> BodyGeneration => Lane(_v.BodyGeneration, Count);

    /// <summary>Per joint slot, the number of times it has been destroyed. A joint's handle is its lane and the generation read
    /// when it was added; <see cref="Box3DSoaWorld.DestroyJoint"/> refuses a handle from an earlier occupant of the slot.</summary>
    public ReadOnlySpan<uint> JointGeneration => Lane(_v.JointGeneration, JointCount);

    /// <summary>Joints at the moment this view was taken: take it after the last AddJoint.</summary>
    public int JointCount => _v.JointCount;
    public ReadOnlySpan<uint> JointKind => Lane(_v.JointKind, JointCount);
    /// <summary>Lane indices of the joint's two bodies; the second is the child.</summary>
    public ReadOnlySpan<int> JointBodyA => Lane(_v.JointBodyA, JointCount);
    public ReadOnlySpan<int> JointBodyB => Lane(_v.JointBodyB, JointCount);
    /// <summary>Box3D's own angle: revolute angle or spherical twist angle (radians), zero for a weld.</summary>
    public ReadOnlySpan<float> JointAngle => Lane(_v.JointAngle, JointCount);
    /// <summary>World orientation of the joint frame on body A (quaternion x y z w).</summary>
    public ReadOnlySpan<float> JointFrameX => Lane(_v.JointFrameX, JointCount);
    public ReadOnlySpan<float> JointFrameY => Lane(_v.JointFrameY, JointCount);
    public ReadOnlySpan<float> JointFrameZ => Lane(_v.JointFrameZ, JointCount);
    public ReadOnlySpan<float> JointFrameW => Lane(_v.JointFrameW, JointCount);
    /// <summary>Joint frame B relative to frame A (quaternion x y z w, w >= 0); identity at the creation pose.</summary>
    public ReadOnlySpan<float> JointRotationX => Lane(_v.JointRotationX, JointCount);
    public ReadOnlySpan<float> JointRotationY => Lane(_v.JointRotationY, JointCount);
    public ReadOnlySpan<float> JointRotationZ => Lane(_v.JointRotationZ, JointCount);
    public ReadOnlySpan<float> JointRotationW => Lane(_v.JointRotationW, JointCount);
    /// <summary>Body B's angular velocity minus body A's, expressed in frame A (rad/s).</summary>
    public ReadOnlySpan<float> JointAngularVelocityX => Lane(_v.JointAngularVelocityX, JointCount);
    public ReadOnlySpan<float> JointAngularVelocityY => Lane(_v.JointAngularVelocityY, JointCount);
    public ReadOnlySpan<float> JointAngularVelocityZ => Lane(_v.JointAngularVelocityZ, JointCount);
    /// <summary>World position of the joint frame origin on body A (the joint anchor); at creation it is the anchor add_joint was given.</summary>
    public ReadOnlySpan<float> JointOriginX => Lane(_v.JointOriginX, JointCount);
    public ReadOnlySpan<float> JointOriginY => Lane(_v.JointOriginY, JointCount);
    /// <summary>The load the joint carries, world frame, from Box3D's constraint solution at the end of the last step (N); a removed lane reads 0. A joint hanging a mass m at rest reads m g. A sensor: Ymir never removes a joint on it.</summary>
    public ReadOnlySpan<float> JointConstraintForceX => Lane(_v.JointConstraintForceX, JointCount);
    public ReadOnlySpan<float> JointConstraintForceY => Lane(_v.JointConstraintForceY, JointCount);
    public ReadOnlySpan<float> JointConstraintForceZ => Lane(_v.JointConstraintForceZ, JointCount);
    /// <summary>The torque (N m) the joint carries, as the force lanes.</summary>
    public ReadOnlySpan<float> JointConstraintTorqueX => Lane(_v.JointConstraintTorqueX, JointCount);
    public ReadOnlySpan<float> JointConstraintTorqueY => Lane(_v.JointConstraintTorqueY, JointCount);
    public ReadOnlySpan<float> JointConstraintTorqueZ => Lane(_v.JointConstraintTorqueZ, JointCount);
    public ReadOnlySpan<float> JointOriginZ => Lane(_v.JointOriginZ, JointCount);

    // Particle lanes: read-only, changed only by Step and by the particle and constraint commands. Lanes are indexed up to
    // the set's count (a high-water mark). A dead lane reads live 0 and every other lane 0 except generation and removed_at;
    // it is reused once a step has passed since its removal.
    public int ParticleCount => _v.ParticleCount;
    public int ParticleCapacity => _v.ParticleCapacity;
    /// <summary>Kernel neighbours past a fluid particle's list of 96 in the last step, summed over substeps; 0 means the density correction and XSPH saw every pair.</summary>
    public int FluidNeighbourOverflow => _v.FluidNeighbourOverflow;
    public ReadOnlySpan<float> ParticleX => Lane(_v.ParticleX, ParticleCount);
    public ReadOnlySpan<float> ParticleY => Lane(_v.ParticleY, ParticleCount);
    public ReadOnlySpan<float> ParticleZ => Lane(_v.ParticleZ, ParticleCount);
    public ReadOnlySpan<float> ParticleVx => Lane(_v.ParticleVx, ParticleCount);
    public ReadOnlySpan<float> ParticleVy => Lane(_v.ParticleVy, ParticleCount);
    public ReadOnlySpan<float> ParticleVz => Lane(_v.ParticleVz, ParticleCount);
    public ReadOnlySpan<float> ParticleRadius => Lane(_v.ParticleRadius, ParticleCount);
    public ReadOnlySpan<float> ParticleInvMass => Lane(_v.ParticleInvMass, ParticleCount);
    public ReadOnlySpan<float> ParticleRestX => Lane(_v.ParticleRestX, ParticleCount);
    public ReadOnlySpan<float> ParticleRestY => Lane(_v.ParticleRestY, ParticleCount);
    public ReadOnlySpan<float> ParticleRestZ => Lane(_v.ParticleRestZ, ParticleCount);
    public ReadOnlySpan<uint> ParticlePhase => Lane(_v.ParticlePhase, ParticleCount);
    public ReadOnlySpan<uint> ParticleMaterial => Lane(_v.ParticleMaterial, ParticleCount);
    public ReadOnlySpan<uint> ParticleLive => Lane(_v.ParticleLive, ParticleCount);
    public ReadOnlySpan<uint> ParticleGeneration => Lane(_v.ParticleGeneration, ParticleCount);
    public ReadOnlySpan<ulong> ParticleRemovedAt => Lane(_v.ParticleRemovedAt, ParticleCount);
    /// <summary>Derived: the lowest lane of the particle's component of distance-connected particles.</summary>
    public ReadOnlySpan<int> ParticleComponent => Lane(_v.ParticleComponent, ParticleCount);
    /// <summary>A fluid particle's number density over its rest density in the last substep it ran (1 is at rest), 0 for a solid: a sensor.</summary>
    public ReadOnlySpan<float> ParticleDensity => Lane(_v.ParticleDensity, ParticleCount);

    public int DistanceCount => _v.DistanceCount;
    public ReadOnlySpan<int> DistanceA => Lane(_v.DistanceA, DistanceCount);
    public ReadOnlySpan<int> DistanceB => Lane(_v.DistanceB, DistanceCount);
    public ReadOnlySpan<float> DistanceRest => Lane(_v.DistanceRest, DistanceCount);
    public ReadOnlySpan<float> DistanceCompliance => Lane(_v.DistanceCompliance, DistanceCount);
    /// <summary>N: the load the constraint carries (its own correction, the bends over it and the tether impulses routed through it), mean over the substeps. A sensor: Ymir never removes a constraint on it.</summary>
    public ReadOnlySpan<float> DistanceTension => Lane(_v.DistanceTension, DistanceCount);
    public ReadOnlySpan<uint> DistanceLive => Lane(_v.DistanceLive, DistanceCount);
    public ReadOnlySpan<uint> DistanceGeneration => Lane(_v.DistanceGeneration, DistanceCount);
    public ReadOnlySpan<ulong> DistanceRemovedAt => Lane(_v.DistanceRemovedAt, DistanceCount);

    public int BendCount => _v.BendCount;
    public ReadOnlySpan<int> BendE1 => Lane(_v.BendE1, BendCount);
    public ReadOnlySpan<int> BendE2 => Lane(_v.BendE2, BendCount);
    public ReadOnlySpan<int> BendA => Lane(_v.BendA, BendCount);
    public ReadOnlySpan<int> BendB => Lane(_v.BendB, BendCount);
    public ReadOnlySpan<int> BendC => Lane(_v.BendC, BendCount);
    /// <summary>Offsets of the shared particle from the centroid of the three, in metres: at rest and at the hard limit (negative: no limit).</summary>
    public ReadOnlySpan<float> BendRest => Lane(_v.BendRest, BendCount);
    public ReadOnlySpan<float> BendLimit => Lane(_v.BendLimit, BendCount);
    public ReadOnlySpan<float> BendCompliance => Lane(_v.BendCompliance, BendCount);
    public ReadOnlySpan<uint> BendLive => Lane(_v.BendLive, BendCount);
    public ReadOnlySpan<uint> BendGeneration => Lane(_v.BendGeneration, BendCount);
    public ReadOnlySpan<ulong> BendRemovedAt => Lane(_v.BendRemovedAt, BendCount);

    public int AttachmentCount => _v.AttachmentCount;
    public ReadOnlySpan<uint> AttachmentKind => Lane(_v.AttachmentKind, AttachmentCount);
    public ReadOnlySpan<uint> AttachmentFlags => Lane(_v.AttachmentFlags, AttachmentCount);
    public ReadOnlySpan<uint> AttachmentGeneration => Lane(_v.AttachmentGeneration, AttachmentCount);
    public ReadOnlySpan<int> AttachmentParticle => Lane(_v.AttachmentParticle, AttachmentCount);
    /// <summary>The body lane (<see cref="Box3DSoaAttachKind.Body"/>) or -1.</summary>
    public ReadOnlySpan<int> AttachmentBody => Lane(_v.AttachmentBody, AttachmentCount);
    public ReadOnlySpan<float> AttachmentPointX => Lane(_v.AttachmentPointX, AttachmentCount);
    public ReadOnlySpan<float> AttachmentPointY => Lane(_v.AttachmentPointY, AttachmentCount);
    public ReadOnlySpan<float> AttachmentPointZ => Lane(_v.AttachmentPointZ, AttachmentCount);
    public ReadOnlySpan<float> AttachmentCompliance => Lane(_v.AttachmentCompliance, AttachmentCount);
    /// <summary>N: what the attachment exerts on its particles, mean over the substeps, tether load included. A sensor.</summary>
    public ReadOnlySpan<float> AttachmentForceX => Lane(_v.AttachmentForceX, AttachmentCount);
    public ReadOnlySpan<float> AttachmentForceY => Lane(_v.AttachmentForceY, AttachmentCount);
    public ReadOnlySpan<float> AttachmentForceZ => Lane(_v.AttachmentForceZ, AttachmentCount);
    public ReadOnlySpan<ulong> AttachmentRemovedAt => Lane(_v.AttachmentRemovedAt, AttachmentCount);

    /// <summary>Derived tethers, up to <see cref="TetherCount"/>: written only by the topology commands, parents before children per attachment.</summary>
    public int TetherCount => _v.TetherCount;
    public int TetherCapacity => _v.TetherCapacity;
    public ReadOnlySpan<int> TetherAttachment => Lane(_v.TetherAtt, TetherCount);
    public ReadOnlySpan<int> TetherParticle => Lane(_v.TetherParticle, TetherCount);
    public ReadOnlySpan<int> TetherParent => Lane(_v.TetherParent, TetherCount);
    public ReadOnlySpan<int> TetherEdge => Lane(_v.TetherEdge, TetherCount);
    /// <summary>The second attachment of a pair tether (a bound between two attachment points, edge -1), or -1.</summary>
    public ReadOnlySpan<int> TetherOther => Lane(_v.TetherOther, TetherCount);
    public ReadOnlySpan<float> TetherBound => Lane(_v.TetherBound, TetherCount);

    public int MaterialCapacity => _v.MaterialCapacity;
    public ReadOnlySpan<float> MaterialFriction => Lane(_v.MaterialFriction, MaterialCapacity);
    public ReadOnlySpan<ulong> MaterialTableId => Lane(_v.MaterialTableId, MaterialCapacity);
    /// <summary>The XSPH coefficient of each material (a fluid pair relaxes its velocities by the mean of the two).</summary>
    public ReadOnlySpan<float> MaterialViscosity => Lane(_v.MaterialViscosity, MaterialCapacity);
    /// <summary>A fluid particle's support in the last substep it ran: the highest body lane it touched, else -1; -1 for a solid or free lane. Contact, not rest: the caller judges speed. Notification only.</summary>
    public ReadOnlySpan<int> SupportBody => Lane(_v.SupportBody, ParticleCount);
    /// <summary>A fluid particle's support in the last substep it ran: the first solid particle lane its row listed touching it, else -1 (resting on fluid alone reads -1); -1 for a solid or free lane.</summary>
    public ReadOnlySpan<int> SupportParticle => Lane(_v.SupportParticle, ParticleCount);

    /// <summary>Wet patch lanes (settled liquid, see <see cref="Box3DSoaWorld.Settle"/>), indexed up to <see cref="WetCount"/>. A free lane reads live 0, -1 on both supports and 0 elsewhere.</summary>
    public int WetCount => _v.WetCount;
    /// <summary>The body lane a patch lies on, else -1; its point is in the body's frame.</summary>
    public ReadOnlySpan<int> WetBody => Lane(_v.WetBody, WetCount);
    /// <summary>The solid particle lane a patch lies on, else -1 (its point is then 0).</summary>
    public ReadOnlySpan<int> WetParticle => Lane(_v.WetParticle, WetCount);
    public ReadOnlySpan<float> WetX => Lane(_v.WetX, WetCount);
    public ReadOnlySpan<float> WetY => Lane(_v.WetY, WetCount);
    public ReadOnlySpan<float> WetZ => Lane(_v.WetZ, WetCount);
    /// <summary>m: sqrt(volume / (pi film)), film 1 mm.</summary>
    public ReadOnlySpan<float> WetRadius => Lane(_v.WetRadius, WetCount);
    /// <summary>m^3 of liquid in each patch.</summary>
    public ReadOnlySpan<float> WetPatchVolume => Lane(_v.WetPatchVolume, WetCount);
    public ReadOnlySpan<uint> WetMaterial => Lane(_v.WetMaterial, WetCount);
    public ReadOnlySpan<uint> WetLive => Lane(_v.WetLive, WetCount);
    public ReadOnlySpan<uint> WetGeneration => Lane(_v.WetGeneration, WetCount);
    public ReadOnlySpan<ulong> WetRemovedAt => Lane(_v.WetRemovedAt, WetCount);
    /// <summary>m^3 of settled liquid on each body: the sum of its live patches, derived when a command changes them; the step never writes it.</summary>
    public ReadOnlySpan<float> WetVolume => Lane(_v.BodyWetVolume, Count);
    /// <summary>The wet friction of each material (stored for the friction cut; nothing here reads it).</summary>
    public ReadOnlySpan<float> MaterialWetFriction => Lane(_v.MaterialWetFriction, MaterialCapacity);

    /// <summary>Liquid sensor lanes (see <see cref="Box3DSoaWorld.CreateSensors"/>), indexed up to <see cref="SensorCount"/>. A free lane reads live 0, body -1 and 0 elsewhere (generation and removed-at kept).</summary>
    public int SensorCount => _v.SensorCount;
    /// <summary>The body lane a sensor is fixed in; its point is in that body's frame.</summary>
    public ReadOnlySpan<int> SensorBody => Lane(_v.SensorBody, SensorCount);
    public ReadOnlySpan<float> SensorX => Lane(_v.SensorX, SensorCount);
    public ReadOnlySpan<float> SensorY => Lane(_v.SensorY, SensorCount);
    public ReadOnlySpan<float> SensorZ => Lane(_v.SensorZ, SensorCount);
    /// <summary>m</summary>
    public ReadOnlySpan<float> SensorRadius => Lane(_v.SensorRadius, SensorCount);
    /// <summary>m^3 of liquid inside each sensor at the end of the last step: the sum of (2 r)^3 over the live fluid particles whose centre was inside, 0 with none. A sensor: the step writes it and nothing reads it back.</summary>
    public ReadOnlySpan<float> SensorLiquidVolume => Lane(_v.SensorLiquidVolume, SensorCount);
    /// <summary>m^3 of settled liquid at the end of the last step: the sum of the volumes of the live wet patches whose centre was inside each sensor, on any body or solid particle. A Settle, destroy or remove between steps shows at the next step.</summary>
    public ReadOnlySpan<float> SensorWetVolume => Lane(_v.SensorWetVolume, SensorCount);
    public ReadOnlySpan<uint> SensorLive => Lane(_v.SensorLive, SensorCount);
    public ReadOnlySpan<uint> SensorGeneration => Lane(_v.SensorGeneration, SensorCount);
    public ReadOnlySpan<ulong> SensorRemovedAt => Lane(_v.SensorRemovedAt, SensorCount);
    /// <summary>1 for a pinned (dormant) particle, else 0; notification only. A pinned particle's position and velocity lanes are stale: draw it from the attachment <see cref="ParticleAnchor"/> names, see <see cref="Box3DSoaWorld.SetPinned"/>.</summary>
    public ReadOnlySpan<uint> ParticlePinned => Lane(_v.ParticlePinned, ParticleCount);
    /// <summary>The attachment lane each pinned particle is drawn from: its lowest live non-tether attachment when it was pinned, held while it sleeps, so no attachment added later moves it; -1 for none. Derived, read only.</summary>
    public ReadOnlySpan<int> ParticleAnchor => Lane(_v.ParticleAnchor, ParticleCount);

    /// <summary>N s, world: the impulse the particle phase delivered to each body over the last step (0 for a body it did not touch). Box3D has already applied it; this is notification only.</summary>
    public ReadOnlySpan<float> ParticleImpulseX => Lane(_v.ParticleImpulseX, Count);
    public ReadOnlySpan<float> ParticleImpulseY => Lane(_v.ParticleImpulseY, Count);
    public ReadOnlySpan<float> ParticleImpulseZ => Lane(_v.ParticleImpulseZ, Count);

    /// <summary>Address of a lane, for tests and interop that need to prove nothing was copied.</summary>
    public nint PositionYAddress => (nint)_v.PositionY;
}

/// <summary>
/// Opaque native handle to an off-thread compiled Box3D heightfield BVH.
/// Thread-safe to compile and dispose; ownership transfers to <see cref="Box3DSoaWorld"/>
/// when accepted by <see cref="Box3DSoaWorld.AddStaticHeightField(ulong, ValueTuple{float, float, float}, Box3DCompiledHeightField, float, float, ulong)"/>
/// or <see cref="Box3DSoaWorld.SwapStaticHeightField"/>.
/// </summary>
public sealed class Box3DCompiledHeightField : IDisposable
{
    private nint _handle;
    private int _disposed;

    internal Box3DCompiledHeightField(nint handle) => _handle = handle;

    public bool IsDisposed => Volatile.Read(ref _disposed) != 0 || Volatile.Read(ref _handle) == 0;

    internal nint BorrowHandleOrThrow()
    {
        if (Volatile.Read(ref _disposed) != 0)
        {
            throw new ObjectDisposedException(nameof(Box3DCompiledHeightField));
        }
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h == 0)
        {
            throw new ObjectDisposedException(nameof(Box3DCompiledHeightField));
        }
        return h;
    }

    internal void MarkConsumed()
    {
        Interlocked.Exchange(ref _disposed, 1);
        GC.SuppressFinalize(this);
    }

    internal void ReturnHandle(nint handle)
    {
        if (handle == 0)
        {
            return;
        }
        if (Volatile.Read(ref _disposed) != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_heightfield(handle);
            return;
        }
        if (Interlocked.CompareExchange(ref _handle, handle, 0) != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_heightfield(handle);
            return;
        }
        if (Volatile.Read(ref _disposed) != 0)
        {
            var raced = Interlocked.Exchange(ref _handle, 0);
            if (raced != 0)
            {
                Box3DSoaNative.ymir_box3d_soa_destroy_compiled_heightfield(raced);
            }
        }
    }

    ~Box3DCompiledHeightField()
    {
        Interlocked.Exchange(ref _disposed, 1);
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_heightfield(h);
        }
    }

    public void Dispose()
    {
        Interlocked.Exchange(ref _disposed, 1);
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_heightfield(h);
        }
        GC.SuppressFinalize(this);
    }
}

/// <summary>
/// Opaque native handle to an off-thread compiled Box3D static triangle mesh BVH.
/// Thread-safe to compile and dispose; ownership transfers to <see cref="Box3DSoaWorld"/>
/// when accepted by <see cref="Box3DSoaWorld.AddStaticMesh(ulong, ValueTuple{float, float, float}, Box3DCompiledMesh, float, float, ulong)"/>
/// or <see cref="Box3DSoaWorld.SwapStaticMesh"/>.
/// </summary>
public sealed class Box3DCompiledMesh : IDisposable
{
    private nint _handle;
    private int _disposed;

    internal Box3DCompiledMesh(nint handle) => _handle = handle;

    public bool IsDisposed => Volatile.Read(ref _disposed) != 0 || Volatile.Read(ref _handle) == 0;

    internal nint BorrowHandleOrThrow()
    {
        if (Volatile.Read(ref _disposed) != 0)
        {
            throw new ObjectDisposedException(nameof(Box3DCompiledMesh));
        }
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h == 0)
        {
            throw new ObjectDisposedException(nameof(Box3DCompiledMesh));
        }
        return h;
    }

    internal void MarkConsumed()
    {
        Interlocked.Exchange(ref _disposed, 1);
        GC.SuppressFinalize(this);
    }

    internal void ReturnHandle(nint handle)
    {
        if (handle == 0)
        {
            return;
        }
        if (Volatile.Read(ref _disposed) != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_mesh(handle);
            return;
        }
        if (Interlocked.CompareExchange(ref _handle, handle, 0) != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_mesh(handle);
            return;
        }
        if (Volatile.Read(ref _disposed) != 0)
        {
            var raced = Interlocked.Exchange(ref _handle, 0);
            if (raced != 0)
            {
                Box3DSoaNative.ymir_box3d_soa_destroy_compiled_mesh(raced);
            }
        }
    }

    ~Box3DCompiledMesh()
    {
        Interlocked.Exchange(ref _disposed, 1);
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_mesh(h);
        }
    }

    public void Dispose()
    {
        Interlocked.Exchange(ref _disposed, 1);
        var h = Interlocked.Exchange(ref _handle, 0);
        if (h != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy_compiled_mesh(h);
        }
        GC.SuppressFinalize(this);
    }
}

/// <summary>
/// A headless 3D Box3D world: N bodies stepped deterministically (one worker, fixed order) with a
/// structure-of-arrays state view read in place. Ymir writes no solver; Box3D decides everything.
/// Not thread-safe: Dispose must not race Step or a lane read. Dispose frees the native world; an
/// undisposed world leaks it (no finalizer by design in this cut).
/// </summary>
public sealed class Box3DSoaWorld : IDisposable
{
    private const uint ExpectedAbi = 24;
    private static int s_abiVerified;
    private nint _handle;

    /// <summary>The gravity (m/s^2) this world was created with; native has no setter, so this copy cannot disagree.</summary>
    public (float X, float Y, float Z) Gravity { get; }

    /// <summary>
    /// <paramref name="factCapacity"/> bounds each kind of per-step contact fact (default 4 x capacity; 0 or less is refused);
    /// <paramref name="hitThreshold"/> is the approach speed in m/s above which a touch is a hit (Box3D's default, 1).
    /// </summary>
    public unsafe Box3DSoaWorld(
        int capacity, float gravityX = 0f, float gravityY = -10f, float gravityZ = 0f, int jointCapacity = 0,
        int? factCapacity = null, float hitThreshold = 1f, Box3DSoaParticleCapacities? particles = null)
    {
        EnsureNativeAbi();

        var caps = particles.GetValueOrDefault();
        Check(Box3DSoaNative.ymir_box3d_soa_create(capacity, jointCapacity, gravityX, gravityY, gravityZ, factCapacity ?? checked(capacity * 4), hitThreshold, particles.HasValue ? &caps : null, out _handle));
        Gravity = (gravityX, gravityY, gravityZ);
    }

    private static void EnsureNativeAbi()
    {
        if (Volatile.Read(ref s_abiVerified) != 0)
        {
            return;
        }
        RequireNativeAbi(Box3DSoaNative.ymir_box3d_soa_get_abi_version());
        static uint Size(uint which) => Box3DSoaNative.ymir_box3d_soa_get_particle_desc_size(which);
        if (Box3DSoaNative.ymir_box3d_soa_get_view_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaViewNative>() ||
            Box3DSoaNative.ymir_box3d_soa_get_body_desc_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaBodyDesc>() ||
            Box3DSoaNative.ymir_box3d_soa_get_filter_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaFilter>() ||
            Box3DSoaNative.ymir_box3d_soa_get_joint_desc_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaJointDesc>() ||
            Box3DSoaNative.ymir_box3d_soa_get_facts_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaFactsNative>() ||
            Box3DSoaNative.ymir_box3d_soa_get_touch_fact_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaTouch>() ||
            Box3DSoaNative.ymir_box3d_soa_get_hit_fact_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaHit>() ||
            Box3DSoaNative.ymir_box3d_soa_get_ray_hit_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaRayHitNative>() ||
            Box3DSoaNative.ymir_box3d_soa_get_shape_cast_hit_size() != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaShapeCastHitNative>() ||
            Size(0) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaParticleDesc>() ||
            Size(1) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaDistanceDesc>() ||
            Size(2) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaBendDesc>() ||
            Size(3) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaAttachmentDesc>() ||
            Size(4) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaMaterialDesc>() ||
            Size(5) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaParticleCapacities>() ||
            Size(6) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaParticleHandle>() ||
            Size(7) != (uint)System.Runtime.CompilerServices.Unsafe.SizeOf<Box3DSoaSensorDesc>())
        {
            throw new InvalidOperationException("The native Ymir Box3D SoA ABI does not match this build.");
        }
        Volatile.Write(ref s_abiVerified, 1);
    }

    /// <summary>Fails closed when the native library is not the ABI this build expects, in either direction.</summary>
    internal static void RequireNativeAbi(uint nativeAbi)
    {
        if (nativeAbi != ExpectedAbi)
        {
            throw new InvalidOperationException($"The native Ymir Box3D SoA ABI is {nativeAbi}; this build expects {ExpectedAbi}.");
        }
    }

    /// <summary>The live lanes. Count and step count are read from native memory each call.</summary>
    public Box3DSoaView View
    {
        get
        {
            ObjectDisposedException.ThrowIf(_handle == 0, this);
            Check(Box3DSoaNative.ymir_box3d_soa_get_view(_handle, out var v));
            return new Box3DSoaView(v, this);
        }
    }

    /// <summary>The contact facts of the last Step: empty before the first Step and rewritten by the next.</summary>
    public Box3DSoaFacts Facts
    {
        get
        {
            ObjectDisposedException.ThrowIf(_handle == 0, this);
            Check(Box3DSoaNative.ymir_box3d_soa_get_facts(_handle, out var f));
            return new Box3DSoaFacts(f, this);
        }
    }

    /// <summary>Steps taken so far.</summary>
    public ulong StepCount
    {
        get
        {
            ObjectDisposedException.ThrowIf(_handle == 0, this);
            Check(Box3DSoaNative.ymir_box3d_soa_get_view(_handle, out var v));
            return v.StepCount;
        }
    }

    /// <summary>Adds a dynamic sphere; returns its lane index.</summary>
    public Box3DSoaBodyHandle AddSphere(
        ulong stableId, (float X, float Y, float Z) position, float radius, float density,
        (float X, float Y, float Z) velocity = default, float friction = 0.6f, float restitution = 0f,
        int parent = -1, int limb = 0, float rollingResistance = 0f, ulong materialId = 0,
        Box3DSoaBodyFlags flags = Box3DSoaBodyFlags.None, Box3DSoaFilter? filter = null) =>
        AddBody(Describe(Box3DSoaKind.Sphere, stableId, position, default, (radius, 0f, 0f), density,
            velocity, friction, restitution, parent, limb, rollingResistance, materialId, flags, filter));

    /// <summary>Adds a static axis-aligned box centred at <paramref name="position"/>.</summary>
    public Box3DSoaBodyHandle AddStaticBox(
        ulong stableId, (float X, float Y, float Z) position, (float X, float Y, float Z) halfExtents,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0, float rollingResistance = 0f,
        Box3DSoaBodyFlags flags = Box3DSoaBodyFlags.None, Box3DSoaFilter? filter = null) =>
        AddBody(Describe(Box3DSoaKind.StaticBox, stableId, position, default, halfExtents, 0f,
            default, friction, restitution, -1, 0, rollingResistance, materialId, flags, filter));

    /// <summary>
    /// Thread-safely compiles a Box3D heightfield BVH off-thread without touching any <see cref="Box3DSoaWorld"/>.
    /// </summary>
    public static unsafe Box3DCompiledHeightField CompileHeightField(
        ReadOnlySpan<float> heights, int countX, int countZ,
        (float X, float Y, float Z) scale, float minHeight, float maxHeight)
    {
        EnsureNativeAbi();
        if (countX >= 2 && countZ >= 2 && (long)heights.Length != (long)countX * countZ)
            throw new ArgumentException("Heights length must equal countX * countZ.", nameof(heights));
        fixed (float* h = heights)
        {
            Check(Box3DSoaNative.ymir_box3d_soa_compile_heightfield(
                countX >= 2 && countZ >= 2 ? h : null, countX, countZ,
                scale.X, scale.Y, scale.Z, minHeight, maxHeight, out var compiled));
            return new Box3DCompiledHeightField(compiled);
        }
    }

    /// <summary>
    /// Thread-safely compiles a Box3D static triangle mesh BVH off-thread without touching any <see cref="Box3DSoaWorld"/>.
    /// </summary>
    public static unsafe Box3DCompiledMesh CompileMesh(
        ReadOnlySpan<Vector3> vertices, ReadOnlySpan<int> triangleIndices)
    {
        EnsureNativeAbi();
        if (Unsafe.SizeOf<Vector3>() != sizeof(float) * 3)
            throw new InvalidOperationException("Unexpected Vector3 layout.");
        if (triangleIndices.Length % 3 != 0)
            throw new ArgumentException("Triangle indices length must be a multiple of 3.", nameof(triangleIndices));
        fixed (Vector3* v = vertices)
        fixed (int* idx = triangleIndices)
        {
            Check(Box3DSoaNative.ymir_box3d_soa_compile_mesh(
                (float*)v, vertices.Length, idx, triangleIndices.Length / 3, out var compiled));
            return new Box3DCompiledMesh(compiled);
        }
    }

    /// <summary>
    /// Attaches a precompiled heightfield BVH at <paramref name="origin"/>. Consumes <paramref name="compiled"/>
    /// only on success; if the world is full or the call fails, <paramref name="compiled"/> remains valid.
    /// </summary>
    public Box3DSoaBodyHandle AddStaticHeightField(
        ulong stableId, (float X, float Y, float Z) origin, Box3DCompiledHeightField compiled,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        ArgumentNullException.ThrowIfNull(compiled);
        var native = compiled.BorrowHandleOrThrow();
        try
        {
            var status = Box3DSoaNative.ymir_box3d_soa_add_compiled_static_heightfield(
                _handle, stableId, origin.X, origin.Y, origin.Z,
                ref native, friction, restitution, materialId, out var index);
            if (status == 0)
            {
                compiled.MarkConsumed();
                return BodyHandleOf(index);
            }
            Check(status);
            throw new UnreachableException();
        }
        finally
        {
            if (native != 0)
            {
                compiled.ReturnHandle(native);
            }
        }
    }

    /// <summary>
    /// Attaches a precompiled triangle mesh BVH at <paramref name="origin"/>. Consumes <paramref name="compiled"/>
    /// only on success; if the world is full or the call fails, <paramref name="compiled"/> remains valid.
    /// </summary>
    public Box3DSoaBodyHandle AddStaticMesh(
        ulong stableId, (float X, float Y, float Z) origin, Box3DCompiledMesh compiled,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        ArgumentNullException.ThrowIfNull(compiled);
        var native = compiled.BorrowHandleOrThrow();
        try
        {
            var status = Box3DSoaNative.ymir_box3d_soa_add_compiled_static_mesh(
                _handle, stableId, origin.X, origin.Y, origin.Z,
                ref native, friction, restitution, materialId, out var index);
            if (status == 0)
            {
                compiled.MarkConsumed();
                return BodyHandleOf(index);
            }
            Check(status);
            throw new UnreachableException();
        }
        finally
        {
            if (native != 0)
            {
                compiled.ReturnHandle(native);
            }
        }
    }

    /// <summary>
    /// Swaps an existing static heightfield body's shape in place without freeing the lane or emitting
    /// <see cref="Box3DSoaFacts.BodiesRemoved"/>. Bumps the lane's generation and returns the updated handle.
    /// </summary>
    public Box3DSoaBodyHandle SwapStaticHeightField(
        Box3DSoaBodyHandle body, (float X, float Y, float Z) origin, Box3DCompiledHeightField compiled,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        ArgumentNullException.ThrowIfNull(compiled);
        var native = compiled.BorrowHandleOrThrow();
        try
        {
            var status = Box3DSoaNative.ymir_box3d_soa_swap_static_heightfield(
                _handle, body.Lane, body.Generation, origin.X, origin.Y, origin.Z,
                ref native, friction, restitution, materialId, out var newGen);
            if (status == 0)
            {
                compiled.MarkConsumed();
                return new Box3DSoaBodyHandle(body.Lane, newGen);
            }
            Check(status);
            throw new UnreachableException();
        }
        finally
        {
            if (native != 0)
            {
                compiled.ReturnHandle(native);
            }
        }
    }

    /// <summary>
    /// Swaps an existing static mesh body's shape in place without freeing the lane or emitting
    /// <see cref="Box3DSoaFacts.BodiesRemoved"/>. Bumps the lane's generation and returns the updated handle.
    /// </summary>
    public Box3DSoaBodyHandle SwapStaticMesh(
        Box3DSoaBodyHandle body, (float X, float Y, float Z) origin, Box3DCompiledMesh compiled,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        ArgumentNullException.ThrowIfNull(compiled);
        var native = compiled.BorrowHandleOrThrow();
        try
        {
            var status = Box3DSoaNative.ymir_box3d_soa_swap_static_mesh(
                _handle, body.Lane, body.Generation, origin.X, origin.Y, origin.Z,
                ref native, friction, restitution, materialId, out var newGen);
            if (status == 0)
            {
                compiled.MarkConsumed();
                return new Box3DSoaBodyHandle(body.Lane, newGen);
            }
            Check(status);
            throw new UnreachableException();
        }
        finally
        {
            if (native != 0)
            {
                compiled.ReturnHandle(native);
            }
        }
    }

    /// <summary>
    /// Adds a static heightfield body at <paramref name="origin"/> with <paramref name="countX"/> columns along X
    /// and <paramref name="countZ"/> rows along Z (<c>heights[z * countX + x]</c>), scaled by <paramref name="scale"/>
    /// with CCW top-facing triangles. The native world owns the compiled heightfield until removed or disposed.
    /// </summary>
    public unsafe Box3DSoaBodyHandle AddStaticHeightField(
        ulong stableId, (float X, float Y, float Z) origin, ReadOnlySpan<float> heights, int countX, int countZ,
        (float X, float Y, float Z) scale, float minHeight, float maxHeight,
        float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (countX >= 2 && countZ >= 2 && (long)heights.Length != (long)countX * countZ)
            throw new ArgumentException("Heights length must equal countX * countZ.", nameof(heights));
        fixed (float* h = heights)
        {
            Check(Box3DSoaNative.ymir_box3d_soa_add_static_heightfield(
                _handle, stableId, origin.X, origin.Y, origin.Z,
                countX >= 2 && countZ >= 2 ? h : null, countX, countZ,
                scale.X, scale.Y, scale.Z, minHeight, maxHeight, friction, restitution, materialId, out var index));
            return BodyHandleOf(index);
        }
    }

    /// <summary>
    /// Adds a static triangle mesh body at <paramref name="origin"/> with CCW outward-facing triangles.
    /// The native world owns the compiled mesh BVH until removed or disposed.
    /// </summary>
    public unsafe Box3DSoaBodyHandle AddStaticMesh(
        ulong stableId, (float X, float Y, float Z) origin, ReadOnlySpan<Vector3> vertices,
        ReadOnlySpan<int> triangleIndices, float friction = 0.6f, float restitution = 0f, ulong materialId = 0)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (Unsafe.SizeOf<Vector3>() != sizeof(float) * 3)
            throw new InvalidOperationException("Unexpected Vector3 layout.");
        if (triangleIndices.Length % 3 != 0)
            throw new ArgumentException("Triangle indices length must be a multiple of 3.", nameof(triangleIndices));
        fixed (Vector3* v = vertices)
        fixed (int* idx = triangleIndices)
        {
            Check(Box3DSoaNative.ymir_box3d_soa_add_static_mesh(
                _handle, stableId, origin.X, origin.Y, origin.Z,
                (float*)v, vertices.Length, idx, triangleIndices.Length / 3,
                friction, restitution, materialId, out var index));
            return BodyHandleOf(index);
        }
    }

    /// <summary>
    /// Adds a dynamic capsule: a segment of <paramref name="halfLength"/> either side of the centre along
    /// the body's local Y, swept by <paramref name="radius"/>. <paramref name="rotation"/> is a unit quaternion
    /// x y z w; the default (all zero) means identity.
    /// </summary>
    public Box3DSoaBodyHandle AddCapsule(
        ulong stableId, (float X, float Y, float Z) position, float radius, float halfLength, float density,
        (float X, float Y, float Z, float W) rotation = default, float friction = 0.6f, float restitution = 0f,
        int parent = -1, int limb = 0, float rollingResistance = 0f, ulong materialId = 0,
        Box3DSoaBodyFlags flags = Box3DSoaBodyFlags.None, Box3DSoaFilter? filter = null) =>
        AddBody(Describe(Box3DSoaKind.Capsule, stableId, position, rotation, (radius, halfLength, 0f), density,
            default, friction, restitution, parent, limb, rollingResistance, materialId, flags, filter));

    /// <summary>Adds a dynamic box with the given half extents; rotation as for <see cref="AddCapsule"/>.</summary>
    public Box3DSoaBodyHandle AddBox(
        ulong stableId, (float X, float Y, float Z) position, (float X, float Y, float Z) halfExtents, float density,
        (float X, float Y, float Z, float W) rotation = default, float friction = 0.6f, float restitution = 0f,
        int parent = -1, int limb = 0, ulong materialId = 0,
        Box3DSoaBodyFlags flags = Box3DSoaBodyFlags.None, Box3DSoaFilter? filter = null) =>
        AddBody(Describe(Box3DSoaKind.Box, stableId, position, rotation, halfExtents, density,
            default, friction, restitution, parent, limb, 0f, materialId, flags, filter));

    /// <summary>
    /// Joins two bodies at a world-space <paramref name="anchor"/>. The joint frame's z axis is
    /// <paramref name="axis"/> (the hinge axis of a revolute joint); the pose at creation is the joint's zero.
    /// Limits are radians: the revolute angle, or the spherical twist with <paramref name="coneAngle"/> as swing.
    /// A weld takes no limits. Returns the joint's handle (lane and generation). Body B is the child.
    /// </summary>
    public Box3DSoaJointHandle AddJoint(
        Box3DSoaJointKind kind, int bodyA, int bodyB, (float X, float Y, float Z) anchor,
        (float X, float Y, float Z) axis, bool limit = false, float lower = 0f, float upper = 0f, float coneAngle = 0f,
        float forceThreshold = float.PositiveInfinity, float torqueThreshold = float.PositiveInfinity)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        var desc = new Box3DSoaJointDesc
        {
            Kind = (uint)kind, BodyA = bodyA, BodyB = bodyB, EnableLimit = limit ? 1u : 0u,
            AnchorX = anchor.X, AnchorY = anchor.Y, AnchorZ = anchor.Z,
            AxisX = axis.X, AxisY = axis.Y, AxisZ = axis.Z, Lower = lower, Upper = upper, ConeAngle = coneAngle,
            ForceThreshold = forceThreshold, TorqueThreshold = torqueThreshold,
        };
        Check(Box3DSoaNative.ymir_box3d_soa_add_joint(_handle, desc, out var index));
        return HandleOf(index);
    }

    /// <summary>
    /// A motor joint: position springs that pull body B's frame onto body A's. The frame sits at the world-space
    /// <paramref name="anchor"/> at creation (axes aligned with the world), so the spring pulls B's anchor point onto A's.
    /// <c>Hertz</c> 0 turns that spring off; <c>MaxForce</c> (N) and <c>MaxTorque</c> (N m) bound it. All are finite and
    /// not negative. Pair an anchor (body A) with the body to grab (body B). Returns the joint's handle (lane and generation).
    /// Create the anchor only when a joint will follow (check <see cref="FreeJointSlots"/>): the joint validates its spring
    /// fields, so a grab that fails there leaves the anchor behind. One long-lived anchor per cursor is the intended use.
    /// </summary>
    public Box3DSoaJointHandle AddMotorJoint(
        int bodyA, int bodyB, (float X, float Y, float Z) anchor,
        (float Hertz, float Damping, float MaxForce) linear, (float Hertz, float Damping, float MaxTorque) angular,
        float forceThreshold = float.PositiveInfinity, float torqueThreshold = float.PositiveInfinity)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        var desc = new Box3DSoaJointDesc
        {
            Kind = (uint)Box3DSoaJointKind.Motor, BodyA = bodyA, BodyB = bodyB,
            AnchorX = anchor.X, AnchorY = anchor.Y, AnchorZ = anchor.Z, AxisZ = 1f,
            LinearHertz = linear.Hertz, LinearDamping = linear.Damping, MaxForce = linear.MaxForce,
            AngularHertz = angular.Hertz, AngularDamping = angular.Damping, MaxTorque = angular.MaxTorque,
            ForceThreshold = forceThreshold, TorqueThreshold = torqueThreshold,
        };
        Check(Box3DSoaNative.ymir_box3d_soa_add_joint(_handle, desc, out var index));
        return HandleOf(index);
    }

    /// <summary>
    /// Releases a joint of any kind (a grab, a cut, a tear); the bodies stay. The joint's lane becomes a tombstone:
    /// kind <see cref="Box3DSoaJointKind.Removed"/>, bodies -1, every other lane 0. It is reused by a later AddJoint only
    /// once a <see cref="Step"/> has completed, so lanes read this step stay valid. Throws for a lane that is not a live joint
    /// or a handle whose generation is not the slot's: a release made with a stale handle never destroys a later joint in a reused slot.
    /// The lanes keep no last state; read what you need before removing.
    /// </summary>
    public void DestroyJoint(Box3DSoaJointHandle joint)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_destroy_joint(_handle, joint.Lane, joint.Generation));
    }

    /// <summary>
    /// Sets a live joint's thresholds: in a step where its force (N) or torque (N m) reaches one, the joint appears in
    /// <see cref="Box3DSoaFacts.Overloads"/>; <c>+inf</c> is never. The joint is never removed on a threshold. Throws for NaN or a
    /// negative value, a lane that is not a live joint, or a stale handle; a refusal changes nothing.
    /// </summary>
    public void SetJointThresholds(Box3DSoaJointHandle joint, float forceThreshold, float torqueThreshold)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_set_joint_thresholds(_handle, joint.Lane, joint.Generation, forceThreshold, torqueThreshold));
    }

    private unsafe Box3DSoaJointHandle HandleOf(int lane)
    {
        Check(Box3DSoaNative.ymir_box3d_soa_get_view(_handle, out var v));
        return new Box3DSoaJointHandle(lane, v.JointGeneration[lane]);
    }

    /// <summary>Joints AddJoint could create right now: unused capacity plus tombstones whose step has completed.
    /// Check it before adding an anchor for a grab, so a full world leaves no orphan anchor.</summary>
    public int FreeJointSlots
    {
        get
        {
            ObjectDisposedException.ThrowIf(_handle == 0, this);
            return Box3DSoaNative.ymir_box3d_soa_free_joint_slots(_handle);
        }
    }

    /// <summary>Bodies AddSphere and its siblings could create right now: unused capacity plus lanes removed in an earlier step.</summary>
    public int FreeBodySlots
    {
        get
        {
            ObjectDisposedException.ThrowIf(_handle == 0, this);
            return Box3DSoaNative.ymir_box3d_soa_free_body_slots(_handle);
        }
    }

    /// <summary>
    /// Removes a body: its wet patches go, every joint naming it is retired (their handles go stale), and its lane becomes a tombstone
    /// (kind <see cref="Box3DSoaKind.Removed"/>, every other lane 0, generation + 1) that a later Add* reuses once a <see cref="Step"/> has completed.
    /// A touch it was in ends by name in the next step's facts. Throws, changing nothing, for a lane that is not a live body, a stale handle, or
    /// while a live attachment or liquid sensor names the body (remove those first). Removing an anchor ends its grabs the same way.
    /// </summary>
    public void RemoveBody(Box3DSoaBodyHandle body)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_remove_body(_handle, body.Lane, body.Generation));
    }

    /// <summary>Adds a kinematic anchor with no shape (rotation as for <see cref="AddCapsule"/>); returns its lane index.</summary>
    public Box3DSoaBodyHandle AddAnchor(ulong stableId, (float X, float Y, float Z) position, (float X, float Y, float Z, float W) rotation = default) =>
        AddBody(Describe(Box3DSoaKind.Anchor, stableId, position, rotation, default, 0f, default, 0f, 0f, -1, 0));

    /// <summary>
    /// Sets an anchor's pose for the coming step. Box3D gives the anchor the velocity that reaches it after
    /// <paramref name="timeStep"/>, so pass the same dt as the next <see cref="Step"/> and the anchor arrives at its end,
    /// where Step stops it: with no new target it holds still (its velocity lanes read 0).
    /// Throws for a lane that is not an anchor, a non-finite or non-unit input, or a non-positive time step.
    /// </summary>
    public unsafe void SetAnchorTarget(
        int lane, (float X, float Y, float Z) position, (float X, float Y, float Z, float W) rotation, float timeStep)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (rotation == default) rotation = (0f, 0f, 0f, 1f);
        var p = stackalloc float[] { position.X, position.Y, position.Z };
        var q = stackalloc float[] { rotation.X, rotation.Y, rotation.Z, rotation.W };
        Check(Box3DSoaNative.ymir_box3d_soa_set_anchor_target(_handle, lane, p, q, timeStep));
    }

    /// <summary>
    /// A one-shot world impulse (N s) at a world <paramref name="point"/>: it adds <c>impulse / mass</c> to the linear
    /// velocity and turns the body by <c>(point - centre of mass) x impulse</c>. Dynamic bodies only; throws otherwise
    /// or for non-finite input.
    /// </summary>
    public unsafe void ApplyImpulse(int lane, (float X, float Y, float Z) impulse, (float X, float Y, float Z) point)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        var j = stackalloc float[] { impulse.X, impulse.Y, impulse.Z };
        var p = stackalloc float[] { point.X, point.Y, point.Z };
        Check(Box3DSoaNative.ymir_box3d_soa_apply_impulse(_handle, lane, j, p));
    }

    /// <summary>
    /// Updates the collision filter on a live, shaped body in place without recreating it or resetting velocity.
    /// Refuses stale handles, anchors, and removed lanes.
    /// </summary>
    public void SetBodyFilter(Box3DSoaBodyHandle body, Box3DSoaFilter filter)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_set_body_filter(_handle, body.Lane, body.Generation, filter));
    }

    /// <summary>
    /// The closest shape along <paramref name="origin"/> + t * <paramref name="translation"/>, t in [0, 1],
    /// filtered by <paramref name="ignoreLane"/>, <paramref name="mask"/>, and symmetric <paramref name="filter"/>;
    /// anchors have no shape and are never hit, and sensor shapes are hit only when <see cref="Box3DSoaQueryMask.Sensors"/> is set.
    /// Throws for non-finite input, a zero translation, or an invalid mask.
    /// </summary>
    public unsafe Box3DSoaRayHit CastRayClosest(
        (float X, float Y, float Z) origin,
        (float X, float Y, float Z) translation,
        int ignoreLane = -1,
        Box3DSoaQueryMask mask = Box3DSoaQueryMask.All,
        Box3DSoaQueryFilter? filter = null)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        var qf = filter ?? Box3DSoaQueryFilter.Default;
        var o = stackalloc float[] { origin.X, origin.Y, origin.Z };
        var t = stackalloc float[] { translation.X, translation.Y, translation.Z };
        Check(Box3DSoaNative.ymir_box3d_soa_cast_ray_closest(_handle, o, t, ignoreLane, (uint)mask, qf.CategoryBits, qf.MaskBits, out var h));
        return new Box3DSoaRayHit(h.Hit != 0, h.Lane, h.StableId, (h.PointX, h.PointY, h.PointZ), (h.NormalX, h.NormalY, h.NormalZ), h.Fraction);
    }

    /// <summary>
    /// Sweeps a vertical capsule (along local Y, centred at <paramref name="origin"/> with <paramref name="radius"/>
    /// and <paramref name="halfLength"/>; <c>halfLength == 0</c> sweeps a sphere) along <paramref name="translation"/>,
    /// returning the closest hit matching <paramref name="mask"/> and symmetric <paramref name="filter"/> while ignoring <paramref name="ignoreLane"/>.
    /// Initial overlaps (<c>fraction == 0</c>) set <see cref="Box3DSoaShapeCastHit.StartedSolid"/> and continue
    /// searching for the closest non-zero hit across distinct bodies. Note: Box3D's <c>b3ShapeCastMesh</c> and
    /// <c>b3ShapeCastHeightField</c> abort downstream triangles within the same <see cref="Box3DSoaKind.StaticMesh"/>
    /// or <see cref="Box3DSoaKind.StaticHeightField"/> upon initial <c>fraction == 0</c> overlap
    /// (<c>StartedSolid == true, Hit == false</c>), so character controllers casting from near resting ground
    /// contact (<c>B3_LINEAR_SLOP = 5 mm</c>) must apply a small upward skin lift (<c>&gt;= 0.02-0.04 m</c>)
    /// away from the resting surface before horizontal step sweeps.
    /// </summary>
    public unsafe Box3DSoaShapeCastHit CastCapsuleClosest(
        (float X, float Y, float Z) origin,
        float radius,
        float halfLength,
        (float X, float Y, float Z) translation,
        int ignoreLane = -1,
        Box3DSoaQueryMask mask = Box3DSoaQueryMask.All,
        Box3DSoaQueryFilter? filter = null)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        var qf = filter ?? Box3DSoaQueryFilter.Default;
        var o = stackalloc float[] { origin.X, origin.Y, origin.Z };
        var t = stackalloc float[] { translation.X, translation.Y, translation.Z };
        Check(Box3DSoaNative.ymir_box3d_soa_cast_capsule_closest(_handle, o, radius, halfLength, t, ignoreLane, (uint)mask, qf.CategoryBits, qf.MaskBits, out var h));
        return new Box3DSoaShapeCastHit(
            h.Hit != 0,
            h.StartedSolid != 0,
            h.Lane,
            h.StableId,
            (h.PointX, h.PointY, h.PointZ),
            (h.NormalX, h.NormalY, h.NormalZ),
            h.Fraction);
    }

    /// <summary>
    /// Atomically updates a live dynamic body's transform and/or velocities and refreshes its SoA view lanes.
    /// Refuses stale handles, non-dynamic bodies, non-finite inputs, or non-unit rotations.
    /// </summary>
    public unsafe void SetBodyMotion(
        Box3DSoaBodyHandle body,
        (float X, float Y, float Z)? position = null,
        (float X, float Y, float Z, float W)? rotation = null,
        (float X, float Y, float Z)? linearVelocity = null,
        (float X, float Y, float Z)? angularVelocity = null)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        uint mask = 0;
        var posBuf = stackalloc float[3];
        var rotBuf = stackalloc float[4];
        var linBuf = stackalloc float[3];
        var angBuf = stackalloc float[3];
        float* pPos = null, pRot = null, pLin = null, pAng = null;
        if (position.HasValue)
        {
            mask |= 1u << 0;
            posBuf[0] = position.Value.X;
            posBuf[1] = position.Value.Y;
            posBuf[2] = position.Value.Z;
            pPos = posBuf;
        }
        if (rotation.HasValue)
        {
            mask |= 1u << 1;
            rotBuf[0] = rotation.Value.X;
            rotBuf[1] = rotation.Value.Y;
            rotBuf[2] = rotation.Value.Z;
            rotBuf[3] = rotation.Value.W;
            pRot = rotBuf;
        }
        if (linearVelocity.HasValue)
        {
            mask |= 1u << 2;
            linBuf[0] = linearVelocity.Value.X;
            linBuf[1] = linearVelocity.Value.Y;
            linBuf[2] = linearVelocity.Value.Z;
            pLin = linBuf;
        }
        if (angularVelocity.HasValue)
        {
            mask |= 1u << 3;
            angBuf[0] = angularVelocity.Value.X;
            angBuf[1] = angularVelocity.Value.Y;
            angBuf[2] = angularVelocity.Value.Z;
            pAng = angBuf;
        }
        Check(Box3DSoaNative.ymir_box3d_soa_set_body_motion(_handle, body.Lane, body.Generation, mask, pPos, pRot, pLin, pAng));
    }

    /// <summary>
    /// Creates particles in the lowest free lanes and writes their handles to <paramref name="handles"/> (empty to discard them).
    /// Throws for a full world, a bad phase or material index or non-finite input; nothing changes when it throws.
    /// </summary>
    public unsafe void CreateParticles(ReadOnlySpan<Box3DSoaParticleDesc> particles, Span<Box3DSoaParticleHandle> handles = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!handles.IsEmpty && handles.Length < particles.Length) throw new ArgumentException("One handle per particle.", nameof(handles));
        fixed (Box3DSoaParticleDesc* d = particles)
        fixed (Box3DSoaParticleHandle* h = handles)
            Check(Box3DSoaNative.ymir_box3d_soa_create_particles(_handle, particles.Length, d, handles.IsEmpty ? null : h));
    }

    /// <summary>
    /// Destroys particles and, with them, every constraint that touches them. Their lanes are tombstones (live 0) reusable once a
    /// <see cref="Step"/> has completed. A stale handle is refused.
    /// </summary>
    public unsafe void DestroyParticles(ReadOnlySpan<Box3DSoaParticleHandle> particles)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        fixed (Box3DSoaParticleHandle* h = particles)
            Check(Box3DSoaNative.ymir_box3d_soa_destroy_particles(_handle, particles.Length, h));
    }

    /// <summary>Creates distance constraints; <paramref name="handles"/> may be empty. Throws, changing nothing, when the derived tethers would not fit the tether capacity or a distance component would hold both a pinned particle and a tether.</summary>
    public unsafe void CreateDistances(ReadOnlySpan<Box3DSoaDistanceDesc> distances, Span<Box3DSoaConstraintHandle> handles = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!handles.IsEmpty && handles.Length < distances.Length) throw new ArgumentException("One handle per distance.", nameof(handles));
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> native = distances.Length <= 256 ? stackalloc Box3DSoaParticleHandle[distances.Length] : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(distances.Length)).AsSpan(0, distances.Length);
        try
        {
            fixed (Box3DSoaDistanceDesc* d = distances)
            fixed (Box3DSoaParticleHandle* h = native)
                Check(Box3DSoaNative.ymir_box3d_soa_create_distances(_handle, distances.Length, d, h));
            for (var i = 0; i < handles.Length && i < native.Length; i++)
                handles[i] = new Box3DSoaConstraintHandle(Box3DSoaConstraintType.Distance, native[i].Lane, native[i].Generation);
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>Creates bends over pairs of distances that share one particle; a bend dies with either of its distances.</summary>
    public unsafe void CreateBends(ReadOnlySpan<Box3DSoaBendDesc> bends, Span<Box3DSoaConstraintHandle> handles = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!handles.IsEmpty && handles.Length < bends.Length) throw new ArgumentException("One handle per bend.", nameof(handles));
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> native = bends.Length <= 256 ? stackalloc Box3DSoaParticleHandle[bends.Length] : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(bends.Length)).AsSpan(0, bends.Length);
        try
        {
            fixed (Box3DSoaBendDesc* d = bends)
            fixed (Box3DSoaParticleHandle* h = native)
                Check(Box3DSoaNative.ymir_box3d_soa_create_bends(_handle, bends.Length, d, h));
            for (var i = 0; i < handles.Length && i < native.Length; i++)
                handles[i] = new Box3DSoaConstraintHandle(Box3DSoaConstraintType.Bend, native[i].Lane, native[i].Generation);
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>
    /// Ties each particle of <paramref name="attachments"/> to a body point or a world point, as one command ending in one derivation:
    /// lanes are taken lowest first in order, and a refusal (a bad desc, a removed body, no free lanes, tethers past capacity, a distance component
    /// left holding both a pinned particle and a tether) throws with nothing changed. A pinned particle's anchor is held whatever lane an attachment takes. <paramref name="handles"/> may be empty.
    /// </summary>
    public unsafe void Attach(ReadOnlySpan<Box3DSoaAttachmentDesc> attachments, Span<Box3DSoaConstraintHandle> handles = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!handles.IsEmpty && handles.Length < attachments.Length) throw new ArgumentException("One handle per attachment.", nameof(handles));
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> native = attachments.Length <= 256 ? stackalloc Box3DSoaParticleHandle[attachments.Length] : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(attachments.Length)).AsSpan(0, attachments.Length);
        try
        {
            fixed (Box3DSoaAttachmentDesc* d = attachments)
            fixed (Box3DSoaParticleHandle* h = native)
                Check(Box3DSoaNative.ymir_box3d_soa_attach(_handle, attachments.Length, d, h));
            for (var i = 0; i < handles.Length && i < native.Length; i++)
                handles[i] = new Box3DSoaConstraintHandle(Box3DSoaConstraintType.Attachment, native[i].Lane, native[i].Generation);
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>
    /// Ties <paramref name="particle"/> to a body point (kind Body: <paramref name="target"/> is the body lane, <paramref name="point"/> in
    /// its frame) or a world point (Static). With <paramref name="tether"/> the point also bounds every particle of the component by
    /// the rest path. With <paramref name="limb"/> (Body only) the particle is flesh of the body's limb tree: contact skips every body
    /// that shares the attached body's limb-tree root, not just the attached body. With <paramref name="oneWay"/> (Body only) the body
    /// side weighs nothing: the particle is held to the body's point and the body is never moved or loaded by it.
    /// <paramref name="compliance"/> is m/N, 0 for rigid. Attach where the particle already is.
    /// </summary>
    public Box3DSoaConstraintHandle Attach(
        Box3DSoaAttachKind kind, Box3DSoaParticleHandle particle, int target = -1, (float X, float Y, float Z) point = default,
        float compliance = 0f, bool tether = false, bool limb = false, bool oneWay = false)
    {
        var desc = new Box3DSoaAttachmentDesc(kind, particle, target, point, compliance, tether, limb, oneWay);
        Span<Box3DSoaConstraintHandle> handle = stackalloc Box3DSoaConstraintHandle[1];
        Attach(new ReadOnlySpan<Box3DSoaAttachmentDesc>(in desc), handle);
        return handle[0];
    }

    /// <summary>Removes constraints of one type (a distance takes the bends over it with it). A stale handle is refused.</summary>
    public unsafe void Remove(ReadOnlySpan<Box3DSoaConstraintHandle> constraints)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (constraints.IsEmpty) return;
        var type = constraints[0].Type;
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> native = constraints.Length <= 256 ? stackalloc Box3DSoaParticleHandle[constraints.Length] : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(constraints.Length)).AsSpan(0, constraints.Length);
        try
        {
            for (var i = 0; i < constraints.Length; i++)
            {
                if (constraints[i].Type != type) throw new ArgumentException("One type per call.", nameof(constraints));
                native[i] = new Box3DSoaParticleHandle(constraints[i].Lane, constraints[i].Generation);
            }
            fixed (Box3DSoaParticleHandle* h = native)
                Check(Box3DSoaNative.ymir_box3d_soa_remove(_handle, (uint)type, constraints.Length, h));
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>
    /// Pins (<paramref name="pinned"/> true) or wakes the named particles. A pinned particle is dormant: no step walk visits it, its position and velocity
    /// lanes are stale, and a reader draws it from its anchor (<see cref="Box3DSoaView.ParticlePinned"/> says which, <see cref="Box3DSoaView.ParticleAnchor"/> names the attachment). A pinned particle that shares a
    /// live distance or bend with an unpinned one is held on its anchor each substep instead. A wake puts the particle on its anchor's point at the
    /// bodies' poses now, moving as that point moves. Refuses the whole batch, changing nothing, for a stale or dead handle, a fluid particle, or pinning
    /// a particle with no non-tether attachment or whose distance component holds a tether attachment (no command leaves a component holding both). Removing a pinned particle's anchor attachment is refused.
    /// </summary>
    public unsafe void SetPinned(ReadOnlySpan<Box3DSoaParticleHandle> particles, bool pinned)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        fixed (Box3DSoaParticleHandle* h = particles)
            Check(Box3DSoaNative.ymir_box3d_soa_set_pinned(_handle, particles.Length, h, pinned ? 1u : 0u));
    }

    /// <summary>
    /// Settles fluid particles into wet patches and destroys them: each drop (volume (2 r)^3) joins the lowest patch on its support whose disc
    /// holds its contact point, else takes the lowest free lane, else joins the nearest patch on that support, else adds its volume to the nearest patch of its material anywhere (that patch's centre stays). A drop's support is its
    /// last step's <see cref="Box3DSoaView.SupportBody"/>, else <see cref="Box3DSoaView.SupportParticle"/>. Refuses the whole batch, changing
    /// nothing, for a dead or non-fluid particle, one without a support, a particle named twice, or no lane and no live patch of its material to join.
    /// <paramref name="patches"/> (or empty) receives the patch each drop landed in. Which particles settle is the caller's policy.
    /// </summary>
    public unsafe void Settle(ReadOnlySpan<Box3DSoaParticleHandle> particles, Span<Box3DSoaConstraintHandle> patches = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!patches.IsEmpty && patches.Length < particles.Length) throw new ArgumentException("One handle per particle.", nameof(patches));
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> stack = !patches.IsEmpty && particles.Length <= 256 ? stackalloc Box3DSoaParticleHandle[particles.Length] : Span<Box3DSoaParticleHandle>.Empty;
        try
        {
            Span<Box3DSoaParticleHandle> native = patches.IsEmpty
                ? Span<Box3DSoaParticleHandle>.Empty
                : particles.Length <= 256
                    ? stack
                    : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(particles.Length)).AsSpan(0, particles.Length);
            fixed (Box3DSoaParticleHandle* h = particles)
            fixed (Box3DSoaParticleHandle* o = native)
                Check(Box3DSoaNative.ymir_box3d_soa_settle(_handle, particles.Length, h, patches.IsEmpty ? null : o));
            for (var i = 0; i < patches.Length && i < native.Length; i++)
                patches[i] = new Box3DSoaConstraintHandle(Box3DSoaConstraintType.Wet, native[i].Lane, native[i].Generation);
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>
    /// Takes up to <paramref name="volumes"/>[k] m^3 of pooled liquid from the wet patches sensor k reads (the patches whose centres lie in its sphere, at the bodies' poses now), every patch the
    /// same fraction, so no lane order decides which gives; a patch taken to nothing is removed. Sensors apply in call order, a later one seeing an earlier one's take.
    /// <paramref name="taken"/> (or empty) receives the summed volume that left the patches per sensor (float rounding can leave it below the ask, or 0). Refuses the whole batch, changing nothing, for a stale or removed sensor, a sensor named twice,
    /// or a volume that is not finite or is negative; throws <see cref="ArgumentException"/> for a handle that is not a sensor, unequal lengths, or a non-empty <paramref name="taken"/> shorter than the sensors.
    /// Readings change at the next step's end. Which liquid is breathed, and when, is the caller's policy.
    /// </summary>
    public unsafe void TakeWet(ReadOnlySpan<Box3DSoaConstraintHandle> sensors, ReadOnlySpan<float> volumes, Span<float> taken = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (sensors.Length != volumes.Length) throw new ArgumentException("One volume per sensor.", nameof(volumes));
        if (!taken.IsEmpty && taken.Length < sensors.Length) throw new ArgumentException("One taken per sensor.", nameof(taken));
        Box3DSoaParticleHandle[]? rented = null;
        Span<Box3DSoaParticleHandle> stack = sensors.Length <= 256 ? stackalloc Box3DSoaParticleHandle[sensors.Length] : Span<Box3DSoaParticleHandle>.Empty;
        try
        {
            Span<Box3DSoaParticleHandle> native = sensors.Length <= 256
                ? stack
                : (rented = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(sensors.Length)).AsSpan(0, sensors.Length);
            for (var i = 0; i < sensors.Length; i++)
            {
                if (sensors[i].Type != Box3DSoaConstraintType.Sensor) throw new ArgumentException("Sensors only.", nameof(sensors));
                native[i] = new Box3DSoaParticleHandle(sensors[i].Lane, sensors[i].Generation);
            }
            fixed (Box3DSoaParticleHandle* h = native)
            fixed (float* v = volumes)
            fixed (float* t = taken)
                Check(Box3DSoaNative.ymir_box3d_soa_take_wet(_handle, native.Length, h, v, taken.IsEmpty ? null : t));
        }
        finally
        {
            if (rented is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rented);
        }
    }

    /// <summary>
    /// Creates liquid sensors in the lowest free lanes: each is a sphere of <c>radius</c> m (&gt; 0) centred on <c>point</c> in the frame of body lane <c>body</c>,
    /// and reads <see cref="Box3DSoaView.SensorLiquidVolume"/> at the end of every step. Refuses the whole batch, changing nothing, for a body that does not exist,
    /// a radius that is not finite and positive, a non-finite point, or too few free lanes. Remove one with <see cref="Remove(Box3DSoaConstraintHandle)"/>.
    /// </summary>
    public unsafe void CreateSensors(ReadOnlySpan<(int Body, (float X, float Y, float Z) Point, float Radius)> sensors, Span<Box3DSoaConstraintHandle> handles = default)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        if (!handles.IsEmpty && handles.Length < sensors.Length) throw new ArgumentException("One handle per sensor.", nameof(handles));
        Box3DSoaSensorDesc[]? rentedDesc = null;
        Box3DSoaParticleHandle[]? rentedHandles = null;
        Span<Box3DSoaSensorDesc> stackDesc = sensors.Length <= 256 ? stackalloc Box3DSoaSensorDesc[sensors.Length] : Span<Box3DSoaSensorDesc>.Empty;
        Span<Box3DSoaParticleHandle> stackHandles = !handles.IsEmpty && sensors.Length <= 256 ? stackalloc Box3DSoaParticleHandle[sensors.Length] : Span<Box3DSoaParticleHandle>.Empty;
        try
        {
            Span<Box3DSoaSensorDesc> desc = sensors.Length <= 256
                ? stackDesc
                : (rentedDesc = ArrayPool<Box3DSoaSensorDesc>.Shared.Rent(sensors.Length)).AsSpan(0, sensors.Length);
            Span<Box3DSoaParticleHandle> native = handles.IsEmpty
                ? Span<Box3DSoaParticleHandle>.Empty
                : sensors.Length <= 256
                    ? stackHandles
                    : (rentedHandles = ArrayPool<Box3DSoaParticleHandle>.Shared.Rent(sensors.Length)).AsSpan(0, sensors.Length);
            for (var i = 0; i < desc.Length; i++)
                desc[i] = new Box3DSoaSensorDesc { Body = sensors[i].Body, PointX = sensors[i].Point.X, PointY = sensors[i].Point.Y, PointZ = sensors[i].Point.Z, Radius = sensors[i].Radius };
            fixed (Box3DSoaSensorDesc* d = desc)
            fixed (Box3DSoaParticleHandle* o = native)
                Check(Box3DSoaNative.ymir_box3d_soa_create_sensors(_handle, desc.Length, d, handles.IsEmpty ? null : o));
            for (var i = 0; i < handles.Length && i < native.Length; i++)
                handles[i] = new Box3DSoaConstraintHandle(Box3DSoaConstraintType.Sensor, native[i].Lane, native[i].Generation);
        }
        finally
        {
            if (rentedDesc is not null) ArrayPool<Box3DSoaSensorDesc>.Shared.Return(rentedDesc);
            if (rentedHandles is not null) ArrayPool<Box3DSoaParticleHandle>.Shared.Return(rentedHandles);
        }
    }

    /// <summary>Removes one constraint.</summary>
    public void Remove(Box3DSoaConstraintHandle constraint) => Remove([constraint]);

    /// <summary>
    /// Sets a material table entry: the friction particles of that material have against bodies, the caller's id for it and the
    /// XSPH viscosity coefficient (dimensionless, &gt;= 0) fluid particles of it relax their velocities by.
    /// </summary>
    public void SetMaterial(int index, float friction, ulong materialId = 0, float viscosity = 0f, float wetFriction = 0f)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_set_material(_handle, index, new Box3DSoaMaterialDesc { Friction = friction, Viscosity = viscosity, WetFriction = wetFriction, MaterialId = materialId }));
    }

    /// <summary>Lanes a new particle could take right now (never used, or dead for a step).</summary>
    public int FreeParticleSlots { get { ObjectDisposedException.ThrowIf(_handle == 0, this); return Box3DSoaNative.ymir_box3d_soa_free_slots(_handle, 0); } }
    public int FreeDistanceSlots => FreeSlots(Box3DSoaConstraintType.Distance);
    public int FreeBendSlots => FreeSlots(Box3DSoaConstraintType.Bend);
    public int FreeAttachmentSlots => FreeSlots(Box3DSoaConstraintType.Attachment);
    public int FreeWetSlots => FreeSlots(Box3DSoaConstraintType.Wet);
    public int FreeSensorSlots => FreeSlots(Box3DSoaConstraintType.Sensor);

    private int FreeSlots(Box3DSoaConstraintType type)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        return Box3DSoaNative.ymir_box3d_soa_free_slots(_handle, (uint)type);
    }

    private static Box3DSoaBodyDesc Describe(
        Box3DSoaKind kind, ulong stableId, (float X, float Y, float Z) position,
        (float X, float Y, float Z, float W) rotation, (float, float, float) size, float density,
        (float X, float Y, float Z) velocity, float friction, float restitution, int parent, int limb,
        float rollingResistance = 0f, ulong materialId = 0, Box3DSoaBodyFlags flags = Box3DSoaBodyFlags.None,
        Box3DSoaFilter? filter = null)
    {
        if (rotation == default) rotation = (0f, 0f, 0f, 1f);
        return new Box3DSoaBodyDesc
        {
            StableId = stableId, Kind = (uint)kind, Parent = parent, Limb = limb, Flags = (uint)flags,
            PositionX = position.X, PositionY = position.Y, PositionZ = position.Z,
            RotationX = rotation.X, RotationY = rotation.Y, RotationZ = rotation.Z, RotationW = rotation.W,
            VelocityX = velocity.X, VelocityY = velocity.Y, VelocityZ = velocity.Z,
            Size0 = size.Item1, Size1 = size.Item2, Size2 = size.Item3,
            Density = density, Friction = friction, Restitution = restitution, RollingResistance = rollingResistance, MaterialId = materialId,
            Filter = filter ?? Box3DSoaFilter.Default,
        };
    }

    private unsafe Box3DSoaBodyHandle AddBody(Box3DSoaBodyDesc desc)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_add_body(_handle, desc, out var index));
        return BodyHandleOf(index);
    }

    private unsafe Box3DSoaBodyHandle BodyHandleOf(int index)
    {
        Check(Box3DSoaNative.ymir_box3d_soa_get_view(_handle, out var v));
        return new Box3DSoaBodyHandle(index, v.BodyGeneration[index]);
    }

    public void Step(float timeStep, int subStepCount = 4)
    {
        ObjectDisposedException.ThrowIf(_handle == 0, this);
        Check(Box3DSoaNative.ymir_box3d_soa_step(_handle, timeStep, subStepCount));
    }

    internal void ThrowIfDisposed() => ObjectDisposedException.ThrowIf(Volatile.Read(ref _handle) == 0, this);

    public void Dispose()
    {
        var handle = Interlocked.Exchange(ref _handle, 0);
        if (handle != 0)
        {
            Box3DSoaNative.ymir_box3d_soa_destroy(handle);
        }
    }

    private static void Check(int status)
    {
        if (status != 0)
        {
            throw new InvalidOperationException($"Ymir Box3D SoA call failed with status {status}.");
        }
    }
}
