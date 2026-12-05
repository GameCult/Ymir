using System.Numerics;
using Ymir.Box3D;

namespace Ymir.Box3D.Soa.Tests;

public sealed class Box3DSoaMotionLockCastTests
{
    private const float Dt = 1f / 60f;
    private const float G = 10f;

    [Fact]
    public void Locked_pitch_and_roll_capsule_keeps_zero_tilt_under_offcenter_collisions_impulses_and_45deg_ramp_while_yawing()
    {
        using var world = new Box3DSoaWorld(capacity: 8, gravityY: -G);

        // 45-degree sloped static mesh ramp rising in +X, plus a flat landing floor at y = 0.
        world.AddStaticBox(100, (0f, -0.5f, 0f), (20f, 0.5f, 20f), friction: 0f);
        var rampVertices = new Vector3[]
        {
            new(0f, 0f, -4f), new(6f, 0f, -4f), new(6f, 6f, -4f),
            new(0f, 0f,  4f), new(6f, 0f,  4f), new(6f, 6f,  4f),
        };
        var rampIndices = new[]
        {
            0, 5, 3, 0, 2, 5, // sloped top face facing (-X, +Y)
            1, 4, 2, 2, 4, 5, // +X back wall
            0, 1, 2,          // -Z side
            3, 5, 4,          // +Z side
            0, 3, 1, 1, 3, 4, // bottom
        };
        world.AddStaticMesh(101, (0f, 0f, 0f), rampVertices, rampIndices, friction: 0f);

        // Upright capsule: radius 0.5, halfLength 1.0 (bottom at y - 1.5), initial 30 deg yaw.
        var yawQ = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 0.52f);
        var capsule = world.AddCapsule(
            200,
            (2.5f, 5.5f, 0f),
            radius: 0.5f,
            halfLength: 1.0f,
            density: 1.0f,
            rotation: (yawQ.X, yawQ.Y, yawQ.Z, yawQ.W),
            friction: 0f,
            restitution: 0f,
            flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ | Box3DSoaBodyFlags.DisableContactRecycling);

        // Fast dynamic box striking near the lower hemisphere of the capsule.
        var striker = world.AddBox(
            201,
            (-3.0f, 4.3f, 0.25f),
            (0.4f, 0.4f, 0.4f),
            density: 4.0f,
            friction: 0f);
        world.SetBodyMotion(striker, linearVelocity: (16f, 0f, 0f));

        var view = world.View;
        var initialY = view.PositionY[capsule];

        // Apply off-center horizontal + slightly upward impulse near bottom hemisphere + pure yaw torque.
        world.ApplyImpulse(capsule, (12f, 2f, -8f), (view.PositionX[capsule], view.PositionY[capsule] - 1.2f, view.PositionZ[capsule] + 0.3f));

        for (var i = 0; i < 120; i++)
        {
            view.TorqueX[capsule] = 500f; // must be ignored by LockAngularX
            view.TorqueY[capsule] = 8f;   // free yaw axis
            view.TorqueZ[capsule] = -500f; // must be ignored by LockAngularZ
            world.Step(Dt);

            Assert.Equal(0f, view.RotationX[capsule], 1e-6f);
            Assert.Equal(0f, view.RotationZ[capsule], 1e-6f);
            Assert.Equal(0f, view.AngularVelocityX[capsule], 1e-6f);
            Assert.Equal(0f, view.AngularVelocityZ[capsule], 1e-6f);
        }

        // Yaw changed freely, gravity pulled it down onto floor/ramp, and horizontal knockback moved it.
        Assert.True(MathF.Abs(view.AngularVelocityY[capsule]) > 0.5f, $"expected free yaw spin, got {view.AngularVelocityY[capsule]}");
        Assert.NotEqual(yawQ.Y, view.RotationY[capsule]);
        Assert.True(view.PositionY[capsule] < initialY - 1.0f, $"expected gravity descent, y={view.PositionY[capsule]}");
        Assert.True(MathF.Abs(view.PositionX[capsule] - 2.5f) > 0.2f || MathF.Abs(view.PositionZ[capsule]) > 0.2f,
            "expected linear collision/impulse displacement");
    }

    [Fact]
    public void CastCapsuleClosest_hits_static_box_and_heightfield_ignores_self_filters_and_detects_started_solid()
    {
        using var world = new Box3DSoaWorld(capacity: 12, gravityY: -G);

        // Static floor slab + static step box lip.
        var floor = world.AddStaticBox(1, (0f, -0.5f, 0f), (20f, 0.5f, 20f));
        var stepBox = world.AddStaticBox(2, (5f, 0.25f, 0f), (1f, 0.25f, 2f)); // top at y = 0.5, x in [4, 6]

        // Static heightfield ridge at x in [10, 14], z in [-2, 2], height = 1.5 m.
        var heights = new[] { 1.5f, 1.5f, 1.5f, 1.5f };
        var hf = world.AddStaticHeightField(3, (10f, 0f, -2f), heights, 2, 2, (4f, 1f, 4f), 0f, 2f);

        // Self capsule overlapping origin (0, 1.5, 0) and a nearby dynamic box at (2.5, 1.5, 0).
        var selfCap = world.AddCapsule(10, (0f, 1.5f, 0f), radius: 0.5f, halfLength: 1.0f, density: 1f);
        var dynBox = world.AddBox(11, (2.5f, 1.5f, 0f), (0.5f, 1.0f, 0.5f), density: 1f);

        // 1. StaticOnly ignores self capsule AND dynamic box, hitting stepBox lip cleanly.
        var staticHit = world.CastCapsuleClosest(
            origin: (0f, 1.5f, 0f),
            radius: 0.5f,
            halfLength: 1.0f,
            translation: (6f, 0f, 0f),
            ignoreLane: selfCap,
            mask: Box3DSoaQueryMask.Static);
        Assert.True(staticHit.Hit);
        Assert.False(staticHit.StartedSolid);
        Assert.Equal(stepBox.Lane, staticHit.Lane);
        Assert.Equal(2ul, staticHit.StableId);
        // Capsule radius 0.5 meets stepBox left face at x = 4.0 when center reaches x = 3.5 -> fraction = 3.5 / 6.0.
        Assert.InRange(staticHit.Fraction, 3.45f / 6f, 3.55f / 6f);
        Assert.True(staticHit.Normal.X < -0.9f);

        // 2. DynamicOnly ignores static geometry and hits dynBox (skipping selfCap via ignoreLane).
        var dynHit = world.CastCapsuleClosest(
            origin: (0f, 1.5f, 0f),
            radius: 0.5f,
            halfLength: 1.0f,
            translation: (6f, 0f, 0f),
            ignoreLane: selfCap,
            mask: Box3DSoaQueryMask.Dynamic);
        Assert.True(dynHit.Hit);
        Assert.False(dynHit.StartedSolid);
        Assert.Equal(dynBox.Lane, dynHit.Lane);
        Assert.Equal(11ul, dynHit.StableId);
        // Capsule radius 0.5 meets dynBox left face at x = 2.0 when center reaches x = 1.5 -> fraction = 1.5 / 6.0.
        Assert.InRange(dynHit.Fraction, 1.45f / 6f, 1.55f / 6f);

        // 3. Sweeping without ignoring selfCap while overlapping it sets StartedSolid = true and still finds stepBox.
        var overlapHit = world.CastCapsuleClosest(
            origin: (0f, 1.5f, 0f),
            radius: 0.5f,
            halfLength: 1.0f,
            translation: (6f, 0f, 0f),
            ignoreLane: -1,
            mask: Box3DSoaQueryMask.All);
        Assert.True(overlapHit.StartedSolid);
        Assert.True(overlapHit.Hit);
        Assert.Equal(dynBox.Lane, overlapHit.Lane);

        // 4. Downward sphere sweep (halfLength = 0) hits StaticHeightField at y = 1.5 cleanly.
        var hfHit = world.CastCapsuleClosest(
            origin: (12f, 4.0f, 0f),
            radius: 0.25f,
            halfLength: 0f,
            translation: (0f, -5.0f, 0f),
            ignoreLane: selfCap,
            mask: Box3DSoaQueryMask.Static);
        Assert.True(hfHit.Hit);
        Assert.False(hfHit.StartedSolid);
        Assert.Equal(hf.Lane, hfHit.Lane);
        Assert.Equal(3ul, hfHit.StableId);
        Assert.InRange(hfHit.Point.Y, 1.48f, 1.52f);
        Assert.True(hfHit.Normal.Y > 0.99f);
        // Center starts at y=4.0 with radius 0.25, hits y=1.5 at center y=1.75 (delta -2.25 of -5.0 -> fraction 0.45).
        Assert.InRange(hfHit.Fraction, 0.44f, 0.46f);
        Assert.NotEqual(floor.Lane, hfHit.Lane);

        // 5. Miss and invalid argument checks.
        var miss = world.CastCapsuleClosest(
            origin: (0f, 10f, 0f),
            radius: 0.5f,
            halfLength: 1.0f,
            translation: (0f, 2f, 0f),
            ignoreLane: selfCap,
            mask: Box3DSoaQueryMask.All);
        Assert.False(miss.Hit);
        Assert.False(miss.StartedSolid);

        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 1f, 0f), 0.5f, 1f, (0f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 1f, 0f), 0f, 1f, (1f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 1f, 0f), 0.5f, -0.1f, (1f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 1f, 0f), 0.5f, 1f, (1f, 0f, 0f), mask: 0));
    }

    [Fact]
    public void SetBodyMotion_updates_view_atomically_validates_inputs_and_preserves_step_continuity()
    {
        Assert.Equal(22u, Box3DSoaNative.ymir_box3d_soa_get_abi_version());

        using var world = new Box3DSoaWorld(capacity: 4, gravityY: 0f);
        var floor = world.AddStaticBox(1, (0f, -1f, 0f), (10f, 0.5f, 10f));
        var cap = world.AddCapsule(
            2,
            (0f, 2f, 0f),
            radius: 0.4f,
            halfLength: 0.8f,
            density: 1f,
            flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ);

        var yaw = Quaternion.CreateFromAxisAngle(Vector3.UnitY, 1.1f);
        world.SetBodyMotion(
            cap,
            position: (3.5f, 4.25f, -1.5f),
            rotation: (yaw.X, yaw.Y, yaw.Z, yaw.W),
            linearVelocity: (2.0f, -0.5f, 4.0f),
            angularVelocity: (9.0f, 1.5f, -9.0f)); // X and Z are clamped by motion locks

        var view = world.View;
        Assert.Equal(3.5f, view.PositionX[cap], 1e-5f);
        Assert.Equal(4.25f, view.PositionY[cap], 1e-5f);
        Assert.Equal(-1.5f, view.PositionZ[cap], 1e-5f);
        Assert.Equal(0f, view.RotationX[cap], 1e-5f);
        Assert.Equal(yaw.Y, view.RotationY[cap], 1e-5f);
        Assert.Equal(0f, view.RotationZ[cap], 1e-5f);
        Assert.Equal(yaw.W, view.RotationW[cap], 1e-5f);
        Assert.Equal(2.0f, view.VelocityX[cap], 1e-5f);
        Assert.Equal(-0.5f, view.VelocityY[cap], 1e-5f);
        Assert.Equal(4.0f, view.VelocityZ[cap], 1e-5f);
        Assert.Equal(0f, view.AngularVelocityX[cap], 1e-5f);
        Assert.Equal(1.5f, view.AngularVelocityY[cap], 1e-5f);
        Assert.Equal(0f, view.AngularVelocityZ[cap], 1e-5f);

        // Stepping integrates the newly set velocity cleanly, and ApplyImpulse stacks onto it.
        world.Step(Dt);
        Assert.InRange(view.PositionX[cap], 3.5f + 2.0f * Dt - 0.01f, 3.5f + 2.0f * Dt + 0.01f);
        var mass = view.Mass[cap];
        world.ApplyImpulse(cap, (mass * 3f, 0f, 0f), (view.PositionX[cap], view.PositionY[cap], view.PositionZ[cap]));
        world.Step(Dt);
        Assert.InRange(view.VelocityX[cap], 4.9f, 5.1f);

        // Partial update preserves untouched fields.
        var rotYBeforePartial = view.RotationY[cap];
        world.SetBodyMotion(cap, position: (1.0f, 2.0f, 3.0f));
        Assert.Equal(1.0f, view.PositionX[cap], 1e-5f);
        Assert.Equal(2.0f, view.PositionY[cap], 1e-5f);
        Assert.Equal(3.0f, view.PositionZ[cap], 1e-5f);
        Assert.Equal(rotYBeforePartial, view.RotationY[cap], 1e-5f);
        Assert.InRange(view.VelocityX[cap], 4.9f, 5.1f);

        // Refuses static bodies, stale handles, non-unit rotations, non-finite vectors, tilted upright locks, and invalid body flags.
        Assert.Throws<InvalidOperationException>(() => world.SetBodyMotion(floor, position: (0f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.SetBodyMotion(new Box3DSoaBodyHandle(cap.Lane, cap.Generation + 1), position: (0f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.SetBodyMotion(cap, rotation: (0f, 0f, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.SetBodyMotion(cap, linearVelocity: (float.NaN, 0f, 0f)));
        Assert.Throws<InvalidOperationException>(() => world.AddCapsule(99, (0f, 2f, 0f), 0.4f, 0.8f, 1f, flags: (Box3DSoaBodyFlags)0x80u));

        // LockAngularX | LockAngularZ rejects non-upright pitch/roll (|q.x| > 1e-3 or |q.z| > 1e-3) in both AddCapsule and SetBodyMotion.
        var tiltedQ = Quaternion.CreateFromAxisAngle(Vector3.UnitX, 0.05f);
        Assert.Throws<InvalidOperationException>(() => world.AddCapsule(
            100, (0f, 2f, 0f), 0.4f, 0.8f, 1f,
            rotation: (tiltedQ.X, tiltedQ.Y, tiltedQ.Z, tiltedQ.W),
            flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ));
        Assert.Throws<InvalidOperationException>(() => world.SetBodyMotion(
            cap, rotation: (tiltedQ.X, tiltedQ.Y, tiltedQ.Z, tiltedQ.W)));
    }

    [Fact]
    public void Slightly_drifted_unit_quaternions_are_normalized_before_Box3D_in_AddCapsule_SetBodyMotion_and_SetAnchorTarget()
    {
        using var world = new Box3DSoaWorld(capacity: 4, gravityY: 0f);
        var driftedIdentity = (0f, 0f, 0f, 0.9996f); // |q|^2 = 0.99920016 (within 1e-3 tolerance, outside Box3D's 2.384e-6f assert)

        var cap = world.AddCapsule(1, (0f, 2f, 0f), 0.4f, 0.8f, 1f, rotation: driftedIdentity,
            flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ);
        var anchor = world.AddAnchor(2, (2f, 2f, 0f), rotation: driftedIdentity);

        var view = world.View;
        Assert.Equal(1f, view.RotationW[cap], 1e-6f);
        Assert.Equal(1f, view.RotationW[anchor], 1e-6f);

        world.SetBodyMotion(cap, rotation: driftedIdentity);
        Assert.Equal(1f, view.RotationW[cap], 1e-6f);

        world.SetAnchorTarget(anchor, (2.5f, 2f, 0f), driftedIdentity, Dt);
        world.Step(Dt);
        Assert.Equal(2.5f, view.PositionX[anchor], 1e-4f);
        Assert.Equal(1f, view.RotationW[anchor], 1e-6f);
    }

    [Fact]
    public void Offcenter_ApplyImpulse_and_write_lane_torques_respect_angular_locks_with_zero_phantom_velocity()
    {
        // 1. Off-center ApplyImpulse immediately scrubs locked angular velocity axes BEFORE Step().
        using (var world = new Box3DSoaWorld(capacity: 2, gravityY: 0f))
        {
            var cap = world.AddCapsule(
                1, (0f, 2f, 0f), radius: 0.5f, halfLength: 1.0f, density: 1f,
                flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ);
            var view = world.View;

            world.ApplyImpulse(cap, (15f, 0f, -10f), (0.3f, 0.6f, 0.25f));
            Assert.Equal(0f, view.AngularVelocityX[cap], 1e-6f);
            Assert.Equal(0f, view.AngularVelocityZ[cap], 1e-6f);
            Assert.True(MathF.Abs(view.AngularVelocityY[cap]) > 0.1f);
            Assert.True(view.VelocityX[cap] > 1.0f);
        }

        // 2. Write-lane TorqueX/TorqueZ = 5000 on a 45-deg ramp produces zero phantom velocity vs Torque = 0.
        static (float Vx, float Vy, float Vz) RunRamp(float torqueX, float torqueZ)
        {
            using var w = new Box3DSoaWorld(capacity: 4, gravityY: -G);
            var rampVertices = new Vector3[]
            {
                new(0f, 0f, -4f), new(6f, 0f, -4f), new(6f, 6f, -4f),
                new(0f, 0f,  4f), new(6f, 0f,  4f), new(6f, 6f,  4f),
            };
            var rampIndices = new[]
            {
                0, 5, 3, 0, 2, 5,
                1, 4, 2, 2, 4, 5,
                0, 1, 2,
                3, 5, 4,
                0, 3, 1, 1, 3, 4,
            };
            w.AddStaticMesh(1, (0f, 0f, 0f), rampVertices, rampIndices, friction: 0f);
            var cap = w.AddCapsule(
                2, (2.5f, 4.1f, 0f), radius: 0.5f, halfLength: 1.0f, density: 1f, friction: 0f,
                flags: Box3DSoaBodyFlags.LockAngularX | Box3DSoaBodyFlags.LockAngularZ);
            var v = w.View;
            for (var i = 0; i < 60; i++)
            {
                v.TorqueX[cap] = torqueX;
                v.TorqueZ[cap] = torqueZ;
                w.Step(Dt);
                Assert.Equal(0f, v.AngularVelocityX[cap], 1e-6f);
                Assert.Equal(0f, v.AngularVelocityZ[cap], 1e-6f);
            }
            return (v.VelocityX[cap], v.VelocityY[cap], v.VelocityZ[cap]);
        }

        var baseline = RunRamp(0f, 0f);
        var torqued = RunRamp(5000f, -5000f);
        Assert.Equal(baseline.Vx, torqued.Vx, 1e-6f);
        Assert.Equal(baseline.Vy, torqued.Vy, 1e-6f);
        Assert.Equal(baseline.Vz, torqued.Vz, 1e-6f);
    }
}
