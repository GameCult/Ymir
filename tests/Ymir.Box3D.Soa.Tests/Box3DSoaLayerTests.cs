using System.Numerics;
using System.Runtime.CompilerServices;

namespace Ymir.Box3D.Soa.Tests;

public sealed class Box3DSoaLayerTests
{
    private const float Dt = 1f / 60f;
    private const ulong VerseA = 1ul << 0;
    private const ulong VerseB = 1ul << 1;

    [Fact]
    public void Overlapping_verses_do_not_collide_until_SetBodyFilter_flips_lane_in_place()
    {
        using var world = new Box3DSoaWorld(capacity: 8, gravityY: -10f, jointCapacity: 4);

        var floorA = world.AddStaticBox(1, (0f, -0.5f, 0f), (5f, 0.5f, 5f), filter: Box3DSoaFilter.Layer(VerseA));
        var floorB = world.AddStaticBox(2, (0f, -0.5f, 0f), (5f, 0.5f, 5f), filter: Box3DSoaFilter.Layer(VerseB));

        // Body in VerseA drops onto floorA; an overlapping ghost in VerseB passes through floorA and rests on floorB?
        // Actually give ghostB no floor below Y=-2 at first? Wait: both floors are at Y=-0.5, so let's also add a
        // VerseB blocker at Y=1.0 overlapping bodyA's drop path to prove overlapping VerseA/VerseB bodies ignore each other.
        var blockerB = world.AddStaticBox(3, (0f, 1.0f, 0f), (2f, 0.25f, 2f), filter: Box3DSoaFilter.Layer(VerseB));
        var body = world.AddSphere(10, (0f, 1.5f, 0f), radius: 0.4f, density: 1f, filter: Box3DSoaFilter.Layer(VerseA));
        var follower = world.AddSphere(11, (1f, 1.5f, 0f), radius: 0.2f, density: 1f, filter: Box3DSoaFilter.Layer(VerseA));
        var joint = world.AddJoint(Box3DSoaJointKind.Weld, body, follower, (0.5f, 1.5f, 0f), (0f, 0f, 1f));

        // Step until body rests on floorA (passing right through overlapping blockerB in VerseB).
        for (var i = 0; i < 60; i++)
        {
            world.Step(Dt);
            var facts = world.Facts;
            foreach (var t in facts.Begin)
            {
                Assert.NotEqual(blockerB.Lane, t.LaneA);
                Assert.NotEqual(blockerB.Lane, t.LaneB);
                Assert.NotEqual(floorB.Lane, t.LaneA);
                Assert.NotEqual(floorB.Lane, t.LaneB);
            }
        }

        var view = world.View;
        Assert.InRange(view.PositionY[body], 0.35f, 0.45f);
        Assert.True(view.ContactCount[floorA] >= 1);
        Assert.Equal(0, view.ContactCount[floorB]);
        Assert.Equal(0, view.ContactCount[blockerB]);

        var genBefore = view.BodyGeneration[body];
        var velBefore = view.VelocityY[body];
        var posBefore = view.PositionY[body];

        // Flip body in place from VerseA to VerseB without RemoveBody or teleport.
        world.SetBodyFilter(body, Box3DSoaFilter.Layer(VerseB));
        Assert.Equal(genBefore, view.BodyGeneration[body]);
        Assert.Equal((uint)Box3DSoaJointKind.Weld, view.JointKind[joint]);
        Assert.Equal(posBefore, view.PositionY[body]);
        Assert.Equal(velBefore, view.VelocityY[body]);

        // Next step: End(floorA, body) and Begin(floorB, body) fire on the filter flip.
        world.Step(Dt);
        var flipFacts = world.Facts;
        Assert.Contains(flipFacts.End.ToArray(), t =>
            (t.LaneA == floorA.Lane && t.LaneB == body.Lane) ||
            (t.LaneA == body.Lane && t.LaneB == floorA.Lane));
        Assert.Contains(flipFacts.Begin.ToArray(), t =>
            (t.LaneA == floorB.Lane && t.LaneB == body.Lane) ||
            (t.LaneA == body.Lane && t.LaneB == floorB.Lane));
        Assert.Equal((uint)Box3DSoaJointKind.Weld, view.JointKind[joint]);
        Assert.Equal(body.Lane, view.JointBodyA[joint]);
        Assert.Equal(follower.Lane, view.JointBodyB[joint]);
    }

    [Fact]
    public void Filtered_CastRayClosest_and_CastCapsuleClosest_respect_ignoreLane_mask_and_symmetric_filter()
    {
        using var world = new Box3DSoaWorld(capacity: 8, gravityY: 0f);

        // Self dynamic box at X=0 in VerseA.
        var self = world.AddBox(1, (0f, 0f, 0f), (0.4f, 0.4f, 0.4f), density: 1f, filter: Box3DSoaFilter.Layer(VerseA));
        // Sensor box at X=2 in VerseA.
        var sensor = world.AddStaticBox(
            2, (2f, 0f, 0f), (0.4f, 0.4f, 0.4f),
            flags: Box3DSoaBodyFlags.IsSensor, filter: Box3DSoaFilter.Layer(VerseA));
        // VerseB static box at X=3.
        var wallB = world.AddStaticBox(3, (3f, 0f, 0f), (0.4f, 0.4f, 0.4f), filter: Box3DSoaFilter.Layer(VerseB));
        // VerseA static box at X=5 with asymmetric filter (cat=VerseA, mask=1<<2).
        var asym = world.AddStaticBox(
            4, (5f, 0f, 0f), (0.4f, 0.4f, 0.4f),
            filter: new Box3DSoaFilter(VerseA, 1ul << 2, 0));

        // 1. Ray starting at X=0 (inside self) without ignoreLane ignores initial overlap (fraction==0) and skips sensor & wallB for VerseA layer,
        //    also fails asymmetric check against asym because asym.MaskBits (1<<2) lacks query.CategoryBits (VerseA).
        var missAsymRay = world.CastRayClosest(
            (0f, 0f, 0f), (10f, 0f, 0f),
            mask: Box3DSoaQueryMask.All,
            filter: Box3DSoaQueryFilter.Layer(VerseA));
        Assert.False(missAsymRay.Hit);

        // 2. Ray with symmetric filter matching asym (query cat=1<<2, mask=VerseA) hits asym, skipping self (fraction==0), sensor (mask=All), and wallB (cat=VerseB).
        var asymRay = world.CastRayClosest(
            (0f, 0f, 0f), (10f, 0f, 0f),
            mask: Box3DSoaQueryMask.All,
            filter: new Box3DSoaQueryFilter(1ul << 2, VerseA));
        Assert.True(asymRay.Hit);
        Assert.Equal(asym.Lane, asymRay.Lane);

        // 3. Ray with Sensors enabled hits sensor at X=2, while ignoreLane=self skips self when ray starts outside self.
        var sensorRay = world.CastRayClosest(
            (-1f, 0f, 0f), (10f, 0f, 0f),
            ignoreLane: self.Lane,
            mask: Box3DSoaQueryMask.All | Box3DSoaQueryMask.Sensors,
            filter: Box3DSoaQueryFilter.Layer(VerseA));
        Assert.True(sensorRay.Hit);
        Assert.Equal(sensor.Lane, sensorRay.Lane);

        // 4. Ray in VerseB hits wallB at X=3 (skipping self, sensor, asym).
        var rayB = world.CastRayClosest(
            (-1f, 0f, 0f), (10f, 0f, 0f),
            mask: Box3DSoaQueryMask.All,
            filter: Box3DSoaQueryFilter.Layer(VerseB));
        Assert.True(rayB.Hit);
        Assert.Equal(wallB.Lane, rayB.Lane);

        // 5. Capsule cast with ignoreLane=self, All mask, symmetric query filter matching asym hits asym.
        var capAsym = world.CastCapsuleClosest(
            (0f, 0f, 0f), radius: 0.25f, halfLength: 0.25f, (10f, 0f, 0f),
            ignoreLane: self.Lane,
            mask: Box3DSoaQueryMask.All,
            filter: new Box3DSoaQueryFilter(1ul << 2, VerseA));
        Assert.True(capAsym.Hit);
        Assert.Equal(asym.Lane, capAsym.Lane);

        // 6. Capsule cast in VerseA with symmetric VerseA query filter misses asym (mask mismatch), wallB (cat mismatch), and sensor (excluded from All).
        var capMiss = world.CastCapsuleClosest(
            (0f, 0f, 0f), radius: 0.25f, halfLength: 0.25f, (10f, 0f, 0f),
            ignoreLane: self.Lane,
            mask: Box3DSoaQueryMask.All,
            filter: Box3DSoaQueryFilter.Layer(VerseA));
        Assert.False(capMiss.Hit);

        // 7. Capsule cast with Sensors enabled hits sensor.
        var capSensor = world.CastCapsuleClosest(
            (-1f, 0f, 0f), radius: 0.25f, halfLength: 0.25f, (10f, 0f, 0f),
            ignoreLane: self.Lane,
            mask: Box3DSoaQueryMask.Sensors,
            filter: Box3DSoaQueryFilter.Layer(VerseA));
        Assert.True(capSensor.Hit);
        Assert.Equal(sensor.Lane, capSensor.Lane);
    }

    [Fact]
    public void Negative_groupIndex_disables_collision_between_matching_bodies()
    {
        using var world = new Box3DSoaWorld(capacity: 4, gravityY: 0f);

        var sameGroup = new Box3DSoaFilter(VerseA, VerseA, groupIndex: -7);
        var a = world.AddSphere(1, (-0.5f, 0f, 0f), radius: 0.4f, density: 1f, velocity: (2f, 0f, 0f), filter: sameGroup);
        var b = world.AddSphere(2, (0.5f, 0f, 0f), radius: 0.4f, density: 1f, velocity: (-2f, 0f, 0f), filter: sameGroup);

        for (var i = 0; i < 30; i++)
        {
            world.Step(Dt);
            Assert.Empty(world.Facts.Begin.ToArray());
            Assert.Empty(world.Facts.Touching.ToArray());
        }

        var view = world.View;
        Assert.True(view.PositionX[a] > 0.3f);
        Assert.True(view.PositionX[b] < -0.3f);
    }

    [Fact]
    public void Sensor_emits_begin_end_on_matching_verse_skips_particles_and_is_excluded_from_All()
    {
        var particleCaps = new Box3DSoaParticleCapacities(Particles: 4, Distances: 0, Bends: 0, Attachments: 0, Tethers: 0, Materials: 1, Fluid: 4);
        using var world = new Box3DSoaWorld(capacity: 6, gravityY: -10f, particles: particleCaps);
        world.SetMaterial(0, friction: 0.6f);

        var sensor = world.AddStaticBox(
            100, (0f, 0f, 0f), (1f, 0.5f, 1f),
            flags: Box3DSoaBodyFlags.IsSensor, filter: Box3DSoaFilter.Layer(VerseA));
        var visitorB = world.AddSphere(200, (0.5f, 2f, 0f), radius: 0.25f, density: 1f, filter: Box3DSoaFilter.Layer(VerseB));
        var visitorA = world.AddSphere(300, (-0.5f, 2f, 0f), radius: 0.25f, density: 1f, filter: Box3DSoaFilter.Layer(VerseA));

        Span<Box3DSoaParticleHandle> pHandles = stackalloc Box3DSoaParticleHandle[1];
        world.CreateParticles([new Box3DSoaParticleDesc((0f, 1.5f, 0f), mass: 0.1f, radius: 0.1f, phase: Box3DSoaPhase.Of(0, fluid: true))], pHandles);

        var sawBeginA = false;
        var sawEndA = false;
        for (var i = 0; i < 90; i++)
        {
            world.Step(Dt);
            var facts = world.Facts;
            Assert.Empty(facts.Begin.ToArray()); // sensor never generates solid Begin/Touching facts
            Assert.Empty(facts.Touching.ToArray());
            foreach (var sb in facts.SensorBegin)
            {
                Assert.Equal(sensor.Lane, sb.LaneA);
                Assert.NotEqual(visitorB.Lane, sb.LaneB); // VerseB visitor never triggers VerseA sensor
                if (sb.LaneB == visitorA.Lane)
                {
                    Assert.Equal(100ul, sb.StableIdA);
                    Assert.Equal(300ul, sb.StableIdB);
                    sawBeginA = true;
                }
            }
            foreach (var se in facts.SensorEnd)
            {
                Assert.Equal(sensor.Lane, se.LaneA);
                Assert.NotEqual(visitorB.Lane, se.LaneB);
                if (se.LaneB == visitorA.Lane)
                {
                    sawEndA = true;
                }
            }
        }

        Assert.True(sawBeginA, "Expected SensorBegin when VerseA visitor entered sensor.");
        Assert.True(sawEndA, "Expected SensorEnd when VerseA visitor fell out of sensor.");

        var view = world.View;
        // Sensor never stopped visitors or fluid particle.
        Assert.True(view.PositionY[visitorA] < -1f);
        Assert.True(view.PositionY[visitorB] < -1f);
        Assert.True(view.ParticleY[pHandles[0]] < -1f);
        Assert.Equal(-1, view.SupportBody[pHandles[0]]);

        // Excluded from Box3DSoaQueryMask.All; hit when Sensors bit is included.
        Assert.False(world.CastRayClosest((0f, 3f, 0f), (0f, -6f, 0f), mask: Box3DSoaQueryMask.All).Hit);
        var sensorRay = world.CastRayClosest((0f, 3f, 0f), (0f, -6f, 0f), mask: Box3DSoaQueryMask.All | Box3DSoaQueryMask.Sensors);
        Assert.True(sensorRay.Hit);
        Assert.Equal(sensor.Lane, sensorRay.Lane);

        // Retired visitor attribution: move visitor inside sensor, step for SensorBegin, RemoveBody, then Step for SensorEnd.
        var tempVisitor = world.AddSphere(400, (0f, 0f, 0f), radius: 0.2f, density: 1f, filter: Box3DSoaFilter.Layer(VerseA));
        world.Step(Dt);
        Assert.Contains(world.Facts.SensorBegin.ToArray(), s => s.LaneA == sensor.Lane && s.LaneB == tempVisitor.Lane);

        world.RemoveBody(tempVisitor);
        world.Step(Dt);
        Assert.Contains(world.Facts.SensorEnd.ToArray(), s =>
            s.LaneA == sensor.Lane && s.LaneB == tempVisitor.Lane && s.StableIdA == 100ul && s.StableIdB == 400ul);
    }

    [Fact]
    public unsafe void Invalid_filter_and_sensor_calls_are_refused()
    {
        using var world = new Box3DSoaWorld(capacity: 6, gravityY: 0f);

        var anchor = world.AddAnchor(1, (0f, 0f, 0f));
        var boxA = world.AddBox(2, (0f, 0f, 0f), (0.5f, 0.5f, 0.5f), density: 1f, filter: Box3DSoaFilter.None);
        var boxB = world.AddBox(3, (0f, 0f, 0f), (0.5f, 0.5f, 0.5f), density: 1f, filter: Box3DSoaFilter.Default);

        // Box3DSoaFilter.None=(0,0,0) collides with nothing, even Default.
        world.Step(Dt);
        Assert.Empty(world.Facts.Begin.ToArray());
        Assert.Empty(world.Facts.Touching.ToArray());

        // SetBodyFilter refuses Anchor, Removed, stale generation, and null native filter.
        Assert.Throws<InvalidOperationException>(() => world.SetBodyFilter(anchor, Box3DSoaFilter.Default));
        world.RemoveBody(boxA);
        Assert.Throws<InvalidOperationException>(() => world.SetBodyFilter(boxA, Box3DSoaFilter.Default));
        Assert.Throws<InvalidOperationException>(() => world.SetBodyFilter(new Box3DSoaBodyHandle(boxB.Lane, boxB.Generation + 1), Box3DSoaFilter.Default));

        // IsSensor on Anchor and null filter are refused at the native boundary.
        Assert.Equal(0, Box3DSoaNative.ymir_box3d_soa_create(4, 0, 0f, -10f, 0f, 8, 1f, null, out var rawWorld));
        try
        {
            var anchorSensorDesc = new Box3DSoaBodyDesc
            {
                StableId = 99,
                Kind = (uint)Box3DSoaKind.Anchor,
                Parent = -1,
                Flags = (uint)Box3DSoaBodyFlags.IsSensor,
                RotationW = 1f,
                Filter = Box3DSoaFilter.Default,
            };
            Assert.Equal(1, Box3DSoaNative.ymir_box3d_soa_add_body(rawWorld, in anchorSensorDesc, out _));

            var boxDesc = new Box3DSoaBodyDesc
            {
                StableId = 100,
                Kind = (uint)Box3DSoaKind.StaticBox,
                Parent = -1,
                RotationW = 1f,
                Size0 = 0.5f,
                Size1 = 0.5f,
                Size2 = 0.5f,
                Filter = Box3DSoaFilter.Default,
            };
            Assert.Equal(0, Box3DSoaNative.ymir_box3d_soa_add_body(rawWorld, in boxDesc, out var rawLane));
            Assert.Equal(1, Box3DSoaNative.ymir_box3d_soa_set_body_filter(rawWorld, rawLane, 0, in Unsafe.NullRef<Box3DSoaFilter>()));
        }
        finally
        {
            Box3DSoaNative.ymir_box3d_soa_destroy(rawWorld);
        }

        Assert.Throws<InvalidOperationException>(() => world.CastRayClosest((0f, 0f, 0f), (1f, 0f, 0f), mask: 0));
        Assert.Throws<InvalidOperationException>(() => world.CastRayClosest((0f, 0f, 0f), (1f, 0f, 0f), mask: (Box3DSoaQueryMask)0x80u));
        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 0f, 0f), 0.2f, 0.2f, (1f, 0f, 0f), mask: 0));
        Assert.Throws<InvalidOperationException>(() => world.CastCapsuleClosest((0f, 0f, 0f), 0.2f, 0.2f, (1f, 0f, 0f), mask: (Box3DSoaQueryMask)0x80u));
    }

    [Fact]
    public void StaticHeightField_and_StaticMesh_support_SetBodyFilter_and_preserve_filter_on_swap()
    {
        using var world = new Box3DSoaWorld(capacity: 6, gravityY: -10f);

        var heights = new float[] { 0f, 0f, 0f, 0f };
        var hf = world.AddStaticHeightField(
            10, (-2f, 0f, -2f), heights, countX: 2, countZ: 2,
            scale: (4f, 1f, 4f), minHeight: -1f, maxHeight: 1f);
        world.SetBodyFilter(hf, Box3DSoaFilter.Layer(VerseB));

        Vector3[] verts =
        [
            new(9f, 0f, -1f),
            new(11f, 0f, -1f),
            new(11f, 0f, 1f),
            new(9f, 0f, 1f),
        ];
        int[] indices = [0, 2, 1, 0, 3, 2];
        var mesh = world.AddStaticMesh(20, (0f, 0f, 0f), verts, indices);
        world.SetBodyFilter(mesh, Box3DSoaFilter.Layer(VerseB));

        // Ray in VerseA misses both; ray in VerseB hits both.
        Assert.False(world.CastRayClosest((0f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseA)).Hit);
        Assert.Equal(hf.Lane, world.CastRayClosest((0f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseB)).Lane);

        Assert.False(world.CastRayClosest((10f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseA)).Hit);
        Assert.Equal(mesh.Lane, world.CastRayClosest((10f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseB)).Lane);

        // Swapping heightfield and mesh preserves the VerseB filter.
        using var compiledHf = Box3DSoaWorld.CompileHeightField(heights, 2, 2, (4f, 1f, 4f), -1f, 1f);
        using var compiledMesh = Box3DSoaWorld.CompileMesh(verts, indices);
        hf = world.SwapStaticHeightField(hf, (-2f, 0f, -2f), compiledHf);
        mesh = world.SwapStaticMesh(mesh, (0f, 0f, 0f), compiledMesh);

        Assert.False(world.CastRayClosest((0f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseA)).Hit);
        Assert.Equal(hf.Lane, world.CastRayClosest((0f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseB)).Lane);
        Assert.False(world.CastRayClosest((10f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseA)).Hit);
        Assert.Equal(mesh.Lane, world.CastRayClosest((10f, 2f, 0f), (0f, -4f, 0f), filter: Box3DSoaQueryFilter.Layer(VerseB)).Lane);
    }
}
