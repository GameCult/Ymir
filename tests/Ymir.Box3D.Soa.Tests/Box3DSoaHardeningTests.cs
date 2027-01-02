using Ymir.Box3D;

namespace Ymir.Box3D.Soa.Tests;

/// <summary>Regression tests pinning the Wave 2 Salty physics and SoA hardening invariants (P0 #1-#5, P1 #6-#9, and managed/joint guards).</summary>
public sealed class Box3DSoaHardeningTests
{
    private const float Dt = 1f / 60f;
    private const float R = 0.0125f;
    private const float FluidMass = 0.015625f;
    private const float DropVolume = (2f * R) * (2f * R) * (2f * R);
    private static readonly uint FluidPhase = Box3DSoaPhase.Of(0, fluid: true);

    private static bool IsFinite3(float x, float y, float z) => float.IsFinite(x) && float.IsFinite(y) && float.IsFinite(z);

    // ---- P0 #1: Box3DSoaView.WetVolume null-backed span & wet/sensor-only worlds ------------------------------------

    [Fact]
    public void Rigid_only_world_WetVolume_is_safe_and_zero()
    {
        using var world = new Box3DSoaWorld(capacity: 4);
        var a = world.AddStaticBox(1, (0f, 0f, 0f), (1f, 1f, 1f));
        var b = world.AddSphere(2, (0f, 2f, 0f), 0.2f, 1000f);
        var view = world.View;
        Assert.Equal(2, view.WetVolume.Length);
        Assert.Equal(0f, view.WetVolume[a]);
        Assert.Equal(0f, view.WetVolume[b]);
        world.Step(Dt);
        Assert.Equal(0f, world.View.WetVolume[a]);
        Assert.Equal(0f, world.View.WetVolume[b]);
    }

    [Fact]
    public void Wet_only_and_sensor_only_worlds_initialize_particle_layer_and_refuse_negative_wets()
    {
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(4, particles: new Box3DSoaParticleCapacities(0, 0, 0, 0, 0, 0, Wets: -1)));
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(4, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 0, Wets: -1)));

        using (var wetOnly = new Box3DSoaWorld(4, particles: new Box3DSoaParticleCapacities(0, 0, 0, 0, 0, 0, Wets: 4)))
        {
            var floor = wetOnly.AddStaticBox(1, (0f, 0f, 0f), (1f, 1f, 1f));
            Assert.Equal(4, wetOnly.FreeWetSlots);
            Assert.Equal(0f, wetOnly.View.WetVolume[floor]);
        }

        using (var sensorOnly = new Box3DSoaWorld(4, particles: new Box3DSoaParticleCapacities(0, 0, 0, 0, 0, 0, Sensors: 4)))
        {
            var floor = sensorOnly.AddStaticBox(1, (0f, 0f, 0f), (1f, 1f, 1f));
            Assert.Equal(4, sensorOnly.FreeSensorSlots);
            var h = new Box3DSoaConstraintHandle[1];
            sensorOnly.CreateSensors([(floor, (0f, 0f, 0f), 0.2f)], h);
            sensorOnly.Step(Dt);
            Assert.Equal(0f, sensorOnly.View.SensorLiquidVolume[h[0]]);
            Assert.Equal(0f, sensorOnly.View.SensorWetVolume[h[0]]);
            Assert.Equal(0f, sensorOnly.View.WetVolume[floor]);
        }
    }

    // ---- P0 #2: C17 UB float-cast-overflow / INT32_MIN overflow & unbounded O(R^3) ring walk ------------------------

    [Fact]
    public void Subnormal_solid_radius_and_extreme_fluid_solid_radius_ratios_step_fast_and_finite()
    {
        // Path 1: solid particle with r = 1e-39f (1 / (2r) = +inf -> 0 * +inf = NaN in cell_of previously)
        using (var w1 = new Box3DSoaWorld(4, gravityY: -10f, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2)))
        {
            w1.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));
            w1.CreateParticles([new Box3DSoaParticleDesc((0f, 0f, 0f), 1f, 1e-39f)]);
            w1.Step(Dt, 1);
            var v = w1.View;
            Assert.True(IsFinite3(v.ParticleX[0], v.ParticleY[0], v.ParticleZ[0]));
            Assert.True(IsFinite3(v.ParticleVx[0], v.ParticleVy[0], v.ParticleVz[0]));
        }

        // Path 2: fluid r = 1e-20f + solid r = 1e20f (ceil(+inf) -> INT32_MIN -> -INT32_MIN UB previously)
        using (var w2 = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2, Fluid: 2)))
        {
            w2.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));
            w2.CreateParticles(
            [
                new Box3DSoaParticleDesc((0f, 0f, 0f), 1f, 1e-20f, FluidPhase),
                new Box3DSoaParticleDesc((1f, 0f, 0f), 1f, 1e20f, Box3DSoaPhase.Of(1)),
            ]);
            w2.Step(Dt, 1);
            var v = w2.View;
            for (var i = 0; i < 2; i++)
            {
                Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
                Assert.True(float.IsFinite(v.ParticleDensity[i]));
            }
        }

        // Path 3: moderate huge ratio r_fluid = 1e-3f, r_solid = 1e3f (previously fluid_rings = 500,001 -> ~10^18 loop hang)
        using (var w3 = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2, Fluid: 2)))
        {
            w3.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));
            w3.CreateParticles(
            [
                new Box3DSoaParticleDesc((0f, 0f, 0f), 1f, 1e-3f, FluidPhase),
                new Box3DSoaParticleDesc((500f, 0f, 0f), 1f, 1e3f, Box3DSoaPhase.Of(1)),
            ]);
            var sw = System.Diagnostics.Stopwatch.StartNew();
            w3.Step(Dt, 1);
            sw.Stop();
            Assert.True(sw.ElapsedMilliseconds < 2000, $"extreme radius ratio took {sw.ElapsedMilliseconds} ms");
            var v = w3.View;
            Assert.True(IsFinite3(v.ParticleX[0], v.ParticleY[0], v.ParticleZ[0]));
            Assert.True(float.IsFinite(v.ParticleDensity[0]));
        }
    }

    // ---- P0 #3: Infinite loop DoS & signed 32-bit overflow in particle/fluid capacity creation ----------------------

    [Fact]
    public void Huge_particle_and_fluid_capacities_refuse_immediately_without_hanging()
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(1, particles: new Box3DSoaParticleCapacities(0x40000001, 0, 0, 0, 0, 0)));
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(1, particles: new Box3DSoaParticleCapacities(0x40000000, 0, 0, 0, 0, 0)));
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(1, particles: new Box3DSoaParticleCapacities(16, 0, 0, 0, 0, 0, Fluid: int.MaxValue / 96 + 1)));
        Assert.Throws<InvalidOperationException>(() =>
            new Box3DSoaWorld(1, particles: new Box3DSoaParticleCapacities(16, int.MaxValue / 2 + 1, 0, 0, 0, 0)));
        sw.Stop();
        Assert.True(sw.ElapsedMilliseconds < 2000, $"capacity refusal took {sw.ElapsedMilliseconds} ms");
    }

    // ---- P0 #4: ymir_particles_substep h <= 0 and h * h underflow guards --------------------------------------------

    [Fact]
    public void Subthreshold_positive_timeStep_does_not_poison_rigid_constraints_with_NaN()
    {
        using var world = new Box3DSoaWorld(4, gravityY: -10f,
            particles: new Box3DSoaParticleCapacities(8, 8, 8, 8, 16, 2));
        var box = world.AddStaticBox(1, (0f, 1f, 0f), (0.1f, 0.1f, 0.1f));
        var p = new Box3DSoaParticleHandle[3];
        world.CreateParticles(
        [
            new Box3DSoaParticleDesc((0f, 1f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((0.1f, 1f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((0.2f, 1.05f, 0f), 0.1f, R),
        ], p);
        var d = new Box3DSoaConstraintHandle[2];
        world.CreateDistances([new Box3DSoaDistanceDesc(p[0], p[1], compliance: 0f), new Box3DSoaDistanceDesc(p[1], p[2], compliance: 0f)], d);
        world.CreateBends([new Box3DSoaBendDesc(d[0], d[1], compliance: 0f, maxAngle: 0.5f)]);
        world.Attach(Box3DSoaAttachKind.Body, p[0], box, (0f, 0f, 0f), compliance: 0f);

        // h = 1e-23f -> h * h underflows to 0.0f; previously 0.0f / (h * h) = NaN poisoned all lanes.
        world.Step(1e-23f, 1);
        world.Step(1e-20f, 1000);
        var v = world.View;
        for (var i = 0; i < 3; i++)
        {
            Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
            Assert.True(IsFinite3(v.ParticleVx[i], v.ParticleVy[i], v.ParticleVz[i]));
        }
        for (var e = 0; e < 2; e++)
            Assert.True(float.IsFinite(v.DistanceTension[e]));
        Assert.True(IsFinite3(v.AttachmentForceX[0], v.AttachmentForceY[0], v.AttachmentForceZ[0]));
    }

    // ---- P0 #5: Zero/+Inf-volume merge, NaN distance dominance, and proxy_distance box underflow/overflow -----------

    [Fact]
    public void Zero_volume_drop_merge_stays_finite_and_does_not_hijack_foreign_settle()
    {
        using var world = new Box3DSoaWorld(8, gravityY: -9.81f,
            particles: new Box3DSoaParticleCapacities(16, 0, 0, 0, 0, 2, Fluid: 16, Wets: 2));
        var b0 = world.AddStaticBox(1, (0f, -0.5f, 0f), (1f, 0.5f, 1f), friction: 0.3f);
        var b1 = world.AddStaticBox(2, (10f, -0.5f, 0f), (1f, 0.5f, 1f), friction: 0.3f);
        var b2 = world.AddStaticBox(3, (10.1f, -0.5f, 0f), (0.05f, 0.5f, 0.05f), friction: 0.3f);

        // Two ultra-tiny drops (r = 1e-16f -> (2r)^3 underflows to 0.0f) on b0, then normal drops on b1 and b2.
        var drops = new Box3DSoaParticleHandle[4];
        world.CreateParticles(
        [
            new Box3DSoaParticleDesc((0f, 0f, 0f), FluidMass, 1e-16f, FluidPhase),
            new Box3DSoaParticleDesc((0f, 0f, 0f), FluidMass, 1e-16f, FluidPhase),
            new Box3DSoaParticleDesc((10f, R, 0f), FluidMass, R, FluidPhase),
            new Box3DSoaParticleDesc((10.1f, R, 0f), FluidMass, R, FluidPhase),
        ], drops);
        for (var s = 0; s < 10; s++) world.Step(Dt, 4);

        Assert.Equal(b0.Lane, world.View.SupportBody[drops[0].Lane]);
        Assert.Equal(b0.Lane, world.View.SupportBody[drops[1].Lane]);
        Assert.Equal(b1.Lane, world.View.SupportBody[drops[2].Lane]);
        Assert.Equal(b2.Lane, world.View.SupportBody[drops[3].Lane]);

        var landed01 = new Box3DSoaConstraintHandle[2];
        world.Settle([drops[0], drops[1]], landed01);
        Assert.Equal(0, landed01[0].Lane);
        Assert.Equal(0, landed01[1].Lane);
        var v = world.View;
        Assert.True(IsFinite3(v.WetX[0], v.WetY[0], v.WetZ[0]));
        Assert.Equal(0f, v.WetPatchVolume[0]);

        var landed2 = new Box3DSoaConstraintHandle[1];
        world.Settle([drops[2]], landed2);
        Assert.Equal(1, landed2[0].Lane);

        // Drop 3 is 0.1 m from patch 1 (b1 at x = 10) vs 10.1 m from patch 0 (b0 at x = 0).
        // With wets == 2 full, foreign fallback must pick patch 1, not patch 0.
        var landed3 = new Box3DSoaConstraintHandle[1];
        world.Settle([drops[3]], landed3);
        Assert.Equal(1, landed3[0].Lane);
        v = world.View;
        Assert.Equal(2f * DropVolume, v.WetPatchVolume[1], 1e-9f);
        Assert.True(IsFinite3(v.WetX[0], v.WetY[0], v.WetZ[0]));
        Assert.True(IsFinite3(v.WetX[1], v.WetY[1], v.WetZ[1]));
    }

    [Fact]
    public void Oversized_drop_volume_overflow_is_refused_by_settle()
    {
        using var world = new Box3DSoaWorld(4, gravityY: 0f,
            particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2, Fluid: 4, Wets: 2));
        world.AddStaticBox(1, (0f, 0f, 0f), (1f, 1f, 1f));
        var drop = new Box3DSoaParticleHandle[1];
        world.CreateParticles([new Box3DSoaParticleDesc((0f, 0f, 0f), 1f, 1e13f, FluidPhase)], drop);
        world.Step(Dt, 1);
        Assert.Equal(0, world.View.SupportBody[drop[0].Lane]);
        Assert.Throws<InvalidOperationException>(() => world.Settle(drop));
        Assert.Equal(0, world.View.WetCount);
        Assert.Equal(1u, world.View.ParticleLive[drop[0].Lane]);
    }

    [Fact]
    public void Tiny_and_huge_box_contacts_never_produce_NaN_in_proxy_distance()
    {
        // Tiny box: half = 1e-23f, particle at (2e-23f, 0, 0) -> out = (1e-23f, 0, 0), vdot underflows to 0.0f.
        using (var w = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2)))
        {
            var box = w.AddBox(1, (0f, 0f, 0f), (1e-23f, 1e-23f, 1e-23f), 1f);
            w.CreateParticles([new Box3DSoaParticleDesc((2e-23f, 0f, 0f), 1f, 1e-22f)]);
            w.Step(Dt, 1);
            var v = w.View;
            Assert.True(IsFinite3(v.ParticleX[0], v.ParticleY[0], v.ParticleZ[0]));
            Assert.True(IsFinite3(v.PositionX[box], v.PositionY[box], v.PositionZ[box]));
        }

        // Huge offset box contact: box at origin, particle at (1e20f, 0, 0) with huge radius -> vdot overflows to +inf.
        using (var w = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 2)))
        {
            w.AddStaticBox(1, (0f, 0f, 0f), (1f, 1f, 1f));
            w.CreateParticles([new Box3DSoaParticleDesc((1e20f, 0f, 0f), 1f, 2e20f)]);
            w.Step(Dt, 1);
            var v = w.View;
            Assert.True(IsFinite3(v.ParticleX[0], v.ParticleY[0], v.ParticleZ[0]));
        }
    }

    // ---- P1 #6: poly6 h^9 underflow & spiky overflow at micron radii ------------------------------------------------

    [Fact]
    public void Micron_and_large_radius_fluid_particles_step_without_NaN_or_Inf()
    {
        // Micron droplets (r = 2.5e-6f -> h = 1e-5f, h^9 underflows float32 to 0.0f; |spiky|^2 overflows to +inf).
        // Use a compressed 3x3x3 cluster (spacing 1.2r, zero initial velocity) so n / n0 > 1 exercises lambda & spiky correction.
        using (var w = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(32, 0, 0, 0, 0, 2, Fluid: 32)))
        {
            w.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));
            w.SetMaterial(0, 0.3f, 0, viscosity: 0.1f);
            const float mr = 2.5e-6f;
            const float sp = 1.2f * mr;
            var desc = new Box3DSoaParticleDesc[27];
            var idx = 0;
            for (var a = -1; a <= 1; a++)
                for (var b = -1; b <= 1; b++)
                    for (var c = -1; c <= 1; c++)
                        desc[idx++] = new Box3DSoaParticleDesc((a * sp, b * sp, c * sp), 1e-6f, mr, FluidPhase);
            w.CreateParticles(desc);
            var spanBefore = 2f * sp;
            w.Step(Dt, 1);
            var v = w.View;
            var initialPeakDensity = 0f;
            for (var i = 0; i < 27; i++)
                initialPeakDensity = MathF.Max(initialPeakDensity, v.ParticleDensity[i]);
            Assert.True(initialPeakDensity > 1f, $"expected compressed micron fluid density > 1 on substep 1, got {initialPeakDensity}");
            for (var s = 0; s < 4; s++) w.Step(Dt, 4);
            v = w.View;
            var maxAbsX = 0f;
            for (var i = 0; i < 27; i++)
            {
                Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
                Assert.True(IsFinite3(v.ParticleVx[i], v.ParticleVy[i], v.ParticleVz[i]));
                Assert.True(float.IsFinite(v.ParticleDensity[i]) && v.ParticleDensity[i] > 0f);
                maxAbsX = MathF.Max(maxAbsX, MathF.Abs(v.ParticleX[i]));
            }
            Assert.True(2f * maxAbsX > spanBefore, $"micron cluster should expand under pressure, span={2f * maxAbsX} vs {spanBefore}");
        }

        // Large fluid droplets (r = 5000f -> h = 20000f, h^9 overflows float32 to +inf).
        using (var w = new Box3DSoaWorld(4, gravityY: 0f, particles: new Box3DSoaParticleCapacities(32, 0, 0, 0, 0, 2, Fluid: 32)))
        {
            w.AddStaticBox(1, (0f, -1e6f, 0f), (1f, 1f, 1f));
            const float lr = 5000f;
            const float sp = 1.2f * lr;
            var desc = new Box3DSoaParticleDesc[27];
            var idx = 0;
            for (var a = -1; a <= 1; a++)
                for (var b = -1; b <= 1; b++)
                    for (var c = -1; c <= 1; c++)
                        desc[idx++] = new Box3DSoaParticleDesc((a * sp, b * sp, c * sp), 1f, lr, FluidPhase);
            w.CreateParticles(desc);
            w.Step(Dt, 1);
            var v = w.View;
            var maxDensity = 0f;
            for (var i = 0; i < 27; i++)
            {
                Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
                Assert.True(float.IsFinite(v.ParticleDensity[i]) && v.ParticleDensity[i] > 0f);
                maxDensity = MathF.Max(maxDensity, v.ParticleDensity[i]);
            }
            Assert.True(maxDensity > 1f, $"expected compressed large fluid density > 1, got {maxDensity}");
        }
    }

    // ---- P1 #7: Zero-mass dynamic body & removed-body zero-quaternion -----------------------------------------------

    [Fact]
    public void Zero_mass_dynamic_body_and_removed_body_with_extreme_spin_stay_finite()
    {
        using var world = new Box3DSoaWorld(8, gravityY: -10f,
            particles: new Box3DSoaParticleCapacities(8, 0, 0, 8, 16, 2));
        // Tiny sphere whose Box3D volume underflows to 0 -> Mass == 0f (previously inv_mass = +inf -> 0 * +inf = NaN).
        var tiny = world.AddSphere(1, (0f, 1f, 0f), 1e-16f, 1f);
        Assert.Equal(0f, world.View.Mass[tiny]);
        // Dynamic sensor body (Box3D sensor shapes contribute zero mass).
        var dynSensor = world.AddBox(2, (1f, 1f, 0f), (0.2f, 0.2f, 0.2f), 100f, flags: Box3DSoaBodyFlags.IsSensor);
        // Body to remove (zeroed proxy rotation on substep previously triggered 0/0 NaN every substep).
        var gone = world.AddSphere(3, (2f, 1f, 0f), 0.1f, 1000f);
        // Body with extreme angular velocity (previously overflowed quaternion norm to +inf -> zero quat).
        var spinner = world.AddSphere(4, (3f, 1f, 0f), 0.1f, 1000f);
        world.SetBodyMotion(spinner, angularVelocity: (1e25f, 0f, 0f));

        var p = new Box3DSoaParticleHandle[3];
        world.CreateParticles(
        [
            new Box3DSoaParticleDesc((0.1f, 1f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((1.1f, 1f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((3.1f, 1f, 0f), 0.1f, R),
        ], p);
        world.Attach(Box3DSoaAttachKind.Body, p[0], tiny, (0f, 0f, 0f));
        world.Attach(Box3DSoaAttachKind.Body, p[1], dynSensor, (0f, 0f, 0f));
        world.Attach(Box3DSoaAttachKind.Body, p[2], spinner, (0f, 0f, 0f));

        world.RemoveBody(gone);
        for (var s = 0; s < 4; s++) world.Step(Dt, 4);

        var v = world.View;
        for (var i = 0; i < 3; i++)
        {
            Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
            Assert.True(IsFinite3(v.ParticleVx[i], v.ParticleVy[i], v.ParticleVz[i]));
        }
        foreach (var b in new[] { tiny, dynSensor, spinner })
        {
            Assert.True(IsFinite3(v.PositionX[b], v.PositionY[b], v.PositionZ[b]));
            Assert.True(IsFinite3(v.ParticleImpulseX[b], v.ParticleImpulseY[b], v.ParticleImpulseZ[b]));
        }
    }

    // ---- P1 #8: rederive_topology 1e30f Dijkstra sentinel & create_distances/bends overflow -------------------------

    [Fact]
    public void Large_rest_length_pair_tether_does_not_corrupt_parent_into_other_component()
    {
        using var world = new Box3DSoaWorld(8, gravityY: 0f,
            particles: new Box3DSoaParticleCapacities(8, 8, 8, 8, 32, 2));
        var boxA = world.AddBox(1, (0f, 0f, 0f), (0.1f, 0.1f, 0.1f), 100f);
        var boxB = world.AddBox(2, (1f, 0f, 0f), (0.1f, 0.1f, 0.1f), 100f);
        var p = new Box3DSoaParticleHandle[4];
        world.CreateParticles(
        [
            // Component 0: p0-p1
            new Box3DSoaParticleDesc((0f, 0f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((1f, 0f, 0f), 0.1f, R),
            // Component 1: p2-p3 joined by valid rest = 2e30f (> old 1e30f Dijkstra sentinel)
            new Box3DSoaParticleDesc((0f, 1f, 0f), 0.1f, R),
            new Box3DSoaParticleDesc((1f, 1f, 0f), 0.1f, R),
        ], p);
        world.CreateDistances(
        [
            new Box3DSoaDistanceDesc(p[0], p[1], rest: 1f),
            new Box3DSoaDistanceDesc(p[2], p[3], rest: 2e30f),
        ]);
        var att0 = world.Attach(Box3DSoaAttachKind.Static, p[0], point: (0f, 0f, 0f), tether: true);
        var att1 = world.Attach(Box3DSoaAttachKind.Body, p[2], boxA, (0f, 0f, 0f), tether: true);
        var att2 = world.Attach(Box3DSoaAttachKind.Body, p[3], boxB, (0f, 0f, 0f), tether: true);

        var v = world.View;
        // Find the pair tether connecting att1 and att2.
        var pairIdx = -1;
        for (var t = 0; t < v.TetherCount; t++)
        {
            if (v.TetherAttachment[t] == att1.Lane && v.TetherOther[t] == att2.Lane)
            {
                pairIdx = t;
                break;
            }
        }
        Assert.True(pairIdx >= 0, "expected pair tether between att1 and att2");
        Assert.Equal(2e30f, v.TetherBound[pairIdx]);
        var parent = v.TetherParent[pairIdx];
        Assert.True(parent >= 0 && parent < pairIdx);
        // Its parent must be a route booking lane in Component 1 (att == -1, edge == 1), NOT Component 0's tether (att == att0).
        Assert.Equal(-1, v.TetherAttachment[parent]);
        Assert.Equal(1, v.TetherEdge[parent]);
        Assert.NotEqual(att0.Lane, v.TetherAttachment[parent]);
    }

    [Fact]
    public void Large_rest_pose_distances_and_bends_stay_finite_and_never_store_Inf_or_NaN()
    {
        using var world = new Box3DSoaWorld(4, gravityY: 0f,
            particles: new Box3DSoaParticleCapacities(8, 8, 8, 4, 16, 2));
        var p = new Box3DSoaParticleHandle[3];
        world.CreateParticles(
        [
            new Box3DSoaParticleDesc((0f, 0f, 0f), 1f, R),
            new Box3DSoaParticleDesc((1e20f, 0f, 0f), 1f, R),
            new Box3DSoaParticleDesc((0f, 1e20f, 0f), 1f, R),
        ], p);
        var edges = new Box3DSoaConstraintHandle[2];
        world.CreateDistances(
        [
            new Box3DSoaDistanceDesc(p[0], p[1], rest: -1f),
            new Box3DSoaDistanceDesc(p[0], p[2], rest: -1f),
        ], edges);
        var bends = new Box3DSoaConstraintHandle[1];
        world.CreateBends([new Box3DSoaBendDesc(edges[0], edges[1], compliance: 0f, maxAngle: 0.5f)], bends);

        var v = world.View;
        Assert.True(float.IsFinite(v.DistanceRest[0]) && v.DistanceRest[0] > 0f);
        Assert.True(float.IsFinite(v.DistanceRest[1]) && v.DistanceRest[1] > 0f);
        Assert.True(float.IsFinite(v.BendRest[0]));
        Assert.True(float.IsFinite(v.BendLimit[0]) && v.BendLimit[0] > 0f);

        world.Step(Dt, 1);
        v = world.View;
        for (var i = 0; i < 3; i++)
            Assert.True(IsFinite3(v.ParticleX[i], v.ParticleY[i], v.ParticleZ[i]));
    }

    // ---- P1 #9: Stale pre-step proxies in read_sensors & dangling parent lane aliasing / cycles ---------------------

    [Fact]
    public void Sensor_wet_volume_tracks_moving_body_with_zero_live_particles_without_one_tick_lag()
    {
        using var world = new Box3DSoaWorld(8, gravityY: -9.81f,
            particles: new Box3DSoaParticleCapacities(8, 0, 0, 0, 0, 2, Fluid: 8, Wets: 4, Sensors: 2));
        world.AddStaticBox(1, (0f, -0.5f, 0f), (2f, 0.5f, 2f), friction: 0.3f);
        var drop = new Box3DSoaParticleHandle[1];
        world.CreateParticles([new Box3DSoaParticleDesc((0f, R, 0f), FluidMass, R, FluidPhase)], drop);
        for (var s = 0; s < 20; s++) world.Step(Dt, 4);
        Assert.Equal(0, world.View.SupportBody[drop[0].Lane]);

        world.Settle(drop); // live_particles is now 0
        Assert.Equal(0, world.View.ParticleLive.ToArray().Count(l => l != 0));

        var anchor = world.AddAnchor(2, (0f, 5f, 0f));
        var sensor = new Box3DSoaConstraintHandle[1];
        world.CreateSensors([(anchor, (0f, 0f, 0f), 0.2f)], sensor);
        world.Step(Dt, 4);
        Assert.Equal(0f, world.View.SensorWetVolume[sensor[0]]);

        // Move the anchor straight down onto the puddle at (0, 0, 0) in a single tick.
        world.SetAnchorTarget(anchor, (0f, 0f, 0f), default, Dt);
        world.Step(Dt, 4);
        var v = world.View;
        Assert.Equal(0f, v.PositionY[anchor], 1e-4f);
        Assert.Equal(DropVolume, v.SensorWetVolume[sensor[0]], 1e-9f);
    }

    [Fact]
    public void Reused_removed_parent_lane_does_not_disable_LIMB_collision_or_form_parent_cycle()
    {
        // Limb aliasing test: A (lane 0) -> child B (lane 1, parent = 0) with LIMB particle; remove A, step once,
        // add unrelated static box X reusing lane 0 right on top of B's LIMB particle. X must push the particle out!
        using (var world = new Box3DSoaWorld(8, gravityY: 0f,
            particles: new Box3DSoaParticleCapacities(8, 0, 0, 8, 16, 2)))
        {
            var bodyA = world.AddStaticBox(1, (-5f, 0f, 0f), (0.2f, 0.2f, 0.2f));
            var bodyB = world.AddBox(2, (5f, 0f, 0f), (0.2f, 0.2f, 0.2f), 100f, parent: bodyA.Lane);
            Assert.Equal(0, bodyA.Lane);
            Assert.Equal(1, bodyB.Lane);

            // Particle at (0, 0.05, 0) with a soft LIMB attachment to bodyB (compliance = 100 so contact dominates).
            var p = new Box3DSoaParticleHandle[1];
            world.CreateParticles([new Box3DSoaParticleDesc((0f, 0.05f, 0f), 0.1f, 0.05f)], p);
            world.Attach(Box3DSoaAttachKind.Body, p[0], bodyB, (-5f, 0.05f, 0f), compliance: 100f, limb: true, oneWay: true);

            // Remove A, step once so lane 0 becomes reusable, then add unrelated static box X reusing lane 0 at (0, 0, 0).
            world.RemoveBody(bodyA);
            world.Step(Dt, 1);
            var enemyX = world.AddStaticBox(99, (0f, 0f, 0f), (0.5f, 0.5f, 0.5f));
            Assert.Equal(0, enemyX.Lane);

            // Particle started at y = 0.05 inside enemyX [-0.5, 0.5]^3; it must collide with enemyX and be pushed out to y >= 0.5!
            for (var s = 0; s < 10; s++) world.Step(Dt, 4);
            Assert.True(world.View.ParticleY[p[0].Lane] >= 0.5f,
                $"LIMB particle phased through unrelated body X in reused lane 0 (y = {world.View.ParticleY[p[0].Lane]})");
        }

        // Parent cycle test: A (lane 0) -> B (lane 1, parent = 0); remove A, step once, add C reusing lane 0 with parent = 1.
        // C is a child of B, so LIMB flesh on C must skip B (same limb tree rooted at B) and never oscillate by count parity!
        using (var world = new Box3DSoaWorld(8, gravityY: 0f,
            particles: new Box3DSoaParticleCapacities(8, 0, 0, 8, 16, 2)))
        {
            var bodyA = world.AddStaticBox(1, (-5f, 0f, 0f), (0.2f, 0.2f, 0.2f));
            var bodyB = world.AddBox(2, (0f, 0f, 0f), (0.5f, 0.5f, 0.5f), 100f, parent: bodyA.Lane);
            world.RemoveBody(bodyA);
            world.Step(Dt, 1);
            var bodyC = world.AddBox(3, (5f, 0f, 0f), (0.2f, 0.2f, 0.2f), 100f, parent: bodyB.Lane);
            Assert.Equal(0, bodyC.Lane);
            Assert.Equal(1, bodyB.Lane);

            // Particle inside B (0, 0.05, 0) with LIMB attachment to C (child of B): same limb tree (root == B), so B must be skipped!
            var p = new Box3DSoaParticleHandle[1];
            world.CreateParticles([new Box3DSoaParticleDesc((0f, 0.05f, 0f), 0.1f, 0.05f)], p);
            world.Attach(Box3DSoaAttachKind.Body, p[0], bodyC, (-5f, 0.05f, 0f), compliance: 100f, limb: true, oneWay: true);

            for (var s = 0; s < 5; s++) world.Step(Dt, 4);
            // Must remain near y = 0.05 (not ejected to y >= 0.55 by B because C's root == B's root == 1).
            Assert.True(world.View.ParticleY[p[0].Lane] < 0.2f,
                $"child C's LIMB particle was ejected by its own parent B (parent cycle broke root agreement; y = {world.View.ParticleY[p[0].Lane]})");
        }
    }

    // ---- P2 #10 safe regressions: AddJoint axis overflow & Settle/TakeWet zero managed allocation -------------------

    [Fact]
    public void AddJoint_refuses_overflowing_axis_vector()
    {
        using var world = new Box3DSoaWorld(4, jointCapacity: 4);
        var a = world.AddStaticBox(1, (0f, 0f, 0f), (0.5f, 0.5f, 0.5f));
        var b = world.AddBox(2, (1f, 0f, 0f), (0.2f, 0.2f, 0.2f), 100f);
        Assert.Throws<InvalidOperationException>(() =>
            world.AddJoint(Box3DSoaJointKind.Revolute, a, b, (0.5f, 0f, 0f), (1e20f, 0f, 0f)));
        Assert.Equal(0, world.View.JointCount);
    }

    [Fact]
    public void Settle_and_TakeWet_over_16_items_allocate_nothing_managed()
    {
        using var world = new Box3DSoaWorld(4, gravityY: -9.81f,
            particles: new Box3DSoaParticleCapacities(64, 0, 0, 0, 0, 2, Fluid: 64, Wets: 64, Sensors: 32));
        var floor = world.AddStaticBox(1, (0f, -0.5f, 0f), (5f, 0.5f, 5f), friction: 0.3f);
        var dropDescs = new Box3DSoaParticleDesc[32];
        for (var i = 0; i < 32; i++)
            dropDescs[i] = new Box3DSoaParticleDesc((-1.6f + 0.1f * i, R, 0f), FluidMass, R, FluidPhase);
        var drops = new Box3DSoaParticleHandle[32];
        var patches = new Box3DSoaConstraintHandle[32];
        var sensorDescs = new (int, (float, float, float), float)[20];
        var sensors = new Box3DSoaConstraintHandle[20];
        var asks = new float[20];
        var taken = new float[20];
        for (var i = 0; i < 20; i++)
        {
            sensorDescs[i] = (floor.Lane, (-1.6f + 0.1f * i, 0.5f, 0f), 0.04f);
            asks[i] = DropVolume * 0.5f;
        }
        world.CreateSensors(sensorDescs, sensors);

        // Warmup pass (JIT + ArrayPool)
        world.CreateParticles(dropDescs, drops);
        for (var s = 0; s < 10; s++) world.Step(Dt, 4);
        world.Settle(drops);
        world.TakeWet(sensors, asks, taken);
        world.Step(Dt, 4);

        // Measured pass: > 16 drops (default patches & explicit patches) and > 16 sensors must allocate 0 managed bytes.
        world.CreateParticles(dropDescs, drops);
        for (var s = 0; s < 10; s++) world.Step(Dt, 4);
        var before = GC.GetAllocatedBytesForCurrentThread();
        world.Settle(drops);
        world.TakeWet(sensors, asks, taken);
        var alloc1 = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0L, alloc1);

        world.Step(Dt, 4);
        world.CreateParticles(dropDescs, drops);
        for (var s = 0; s < 10; s++) world.Step(Dt, 4);
        before = GC.GetAllocatedBytesForCurrentThread();
        world.Settle(drops, patches);
        var alloc2 = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0L, alloc2);
    }
}
