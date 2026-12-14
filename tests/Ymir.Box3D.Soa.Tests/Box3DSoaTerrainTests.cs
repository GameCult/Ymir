using System.Numerics;
using Ymir.Box3D;

namespace Ymir.Box3D.Soa.Tests;

public sealed class Box3DSoaTerrainTests
{
    private const float Dt = 1f / 60f;
    private const float G = 10f;

    /// <summary>
    /// Smooth bowl heightfield: h(x, z) = 0.04 * (dx^2 + dz^2) where dx = x - cx, dz = z - cz.
    /// Grid vertex (gx, gz) sits in world space at origin + (gx * scaleX, h(gx, gz) * scaleY, gz * scaleZ).
    /// </summary>
    private static float[] BuildBowlHeights(int countX, int countZ, float scaleX, float scaleZ, out float minH, out float maxH)
    {
        var cx = 0.5f * (countX - 1) * scaleX;
        var cz = 0.5f * (countZ - 1) * scaleZ;
        var heights = new float[countX * countZ];
        minH = float.PositiveInfinity;
        maxH = float.NegativeInfinity;
        for (var gz = 0; gz < countZ; gz++)
        {
            for (var gx = 0; gx < countX; gx++)
            {
                var dx = gx * scaleX - cx;
                var dz = gz * scaleZ - cz;
                var h = 0.04f * (dx * dx + dz * dz);
                heights[gz * countX + gx] = h;
                if (h < minH) minH = h;
                if (h > maxH) maxH = h;
            }
        }
        return heights;
    }

    private static (Vector3[] Vertices, int[] Indices) BuildBoxPrismMesh(float hx, float hy, float hz)
    {
        // CCW outward winding matching Box3D b3CreateBoxMesh.
        var vertices = new Vector3[]
        {
            new( hx,  hy,  hz), // 0: +x +y +z
            new(-hx,  hy,  hz), // 1: -x +y +z
            new(-hx, -hy,  hz), // 2: -x -y +z
            new( hx, -hy,  hz), // 3: +x -y +z
            new( hx,  hy, -hz), // 4: +x +y -z
            new(-hx,  hy, -hz), // 5: -x +y -z
            new(-hx, -hy, -hz), // 6: -x -y -z
            new( hx, -hy, -hz), // 7: +x -y -z
        };
        var indices = new[]
        {
            0, 1, 3, 1, 2, 3, // +Z front
            0, 4, 1, 1, 4, 5, // +Y top
            0, 3, 7, 4, 0, 7, // +X right
            4, 7, 5, 6, 5, 7, // -Z back
            1, 5, 2, 6, 2, 5, // -X left
            3, 2, 7, 6, 7, 2, // -Y bottom
        };
        return (vertices, indices);
    }

    [Fact]
    public void Dynamic_box_and_sphere_dropped_20m_onto_bowl_heightfield_land_and_rest_at_expected_elevation()
    {
        const int countX = 25;
        const int countZ = 25;
        const float scaleX = 1f;
        const float scaleZ = 1f;
        const float scaleY = 1f;
        var origin = (-12f, 2f, -12f); // bowl centre sits at world (0, 2, 0)
        var heights = BuildBowlHeights(countX, countZ, scaleX, scaleZ, out var minH, out var maxH);

        using var world = new Box3DSoaWorld(capacity: 8, gravityY: -G);
        var terrain = world.AddStaticHeightField(
            1001, origin, heights, countX, countZ, (scaleX, scaleY, scaleZ), minH, maxH, friction: 0.25f);
        const float sphereRadius = 0.5f;
        const float boxHalfY = 0.4f;
        // Sphere dropped off-centre at x = 4, z = 0 from y = 22 (20 m above the bowl base y = 2):
        // it lands on the slope and slides down into the bowl centre (x = 0, z = 0, terrain y = 2).
        var sphere = world.AddSphere(2001, (4f, 22f, 0f), sphereRadius, density: 1f, friction: 0.25f);
        // Box dropped straight onto the bowl centre at (0, 22, 0): rests flat at y = 2 + boxHalfY.
        var box = world.AddBox(2002, (0f, 22f, 0f), (0.5f, boxHalfY, 0.5f), density: 1f, friction: 0.8f);

        var view = world.View;
        Assert.Equal((uint)Box3DSoaKind.StaticHeightField, view.Kind[terrain]);
        Assert.Equal(0f, view.Mass[terrain]);
        Assert.Equal(origin, (view.PositionX[terrain], view.PositionY[terrain], view.PositionZ[terrain]));

        var minSphereY = float.PositiveInfinity;
        var minBoxY = float.PositiveInfinity;
        for (var i = 0; i < 600; i++)
        {
            world.Step(Dt);
            if (view.PositionY[sphere] < minSphereY) minSphereY = view.PositionY[sphere];
            if (view.PositionY[box] < minBoxY) minBoxY = view.PositionY[box];
        }

        // Zero tunneling: neither body ever fell below the bowl floor.
        Assert.True(minSphereY >= origin.Item2 + sphereRadius - 0.1f, $"sphere tunneled: minY={minSphereY}");
        Assert.True(minBoxY >= origin.Item2 + boxHalfY - 0.1f, $"box tunneled: minY={minBoxY}");

        // Sphere slid down the slope toward the bowl centre and sits on the terrain surface.
        Assert.True(MathF.Abs(view.PositionX[sphere]) < 1.5f, $"sphere did not slide toward bowl centre: x={view.PositionX[sphere]}");
        var sphereTerrainY = origin.Item2 + 0.04f * (view.PositionX[sphere] * view.PositionX[sphere] + view.PositionZ[sphere] * view.PositionZ[sphere]);
        Assert.InRange(view.PositionY[sphere], sphereTerrainY + sphereRadius - 0.05f, sphereTerrainY + sphereRadius + 0.1f);

        // Box rests on the bowl centre at y = 2 + boxHalfY (slightly lifted at corners by bowl curvature).
        Assert.InRange(view.PositionY[box], origin.Item2 + boxHalfY - 0.02f, origin.Item2 + boxHalfY + 0.08f);
        Assert.True(MathF.Abs(view.VelocityY[box]) < 0.05f);
        Assert.True(view.ContactCount[terrain] >= 1);
    }

    [Fact]
    public void Dynamic_box_collides_cleanly_with_static_mesh_roof_and_wall_without_penetrating()
    {
        var (vertices, indices) = BuildBoxPrismMesh(hx: 2f, hy: 2f, hz: 2f);
        var buildingOrigin = (10f, 2f, 0f); // occupies x in [8, 12], y in [0, 4], z in [-2, 2]

        using var world = new Box3DSoaWorld(capacity: 8, gravityY: -G);
        world.AddStaticBox(1, (0f, -0.5f, 0f), (40f, 0.5f, 40f)); // floor top y = 0
        var building = world.AddStaticMesh(1002, buildingOrigin, vertices, indices, friction: 0.6f);

        // Roof drop: box dropped onto the mesh roof (y = 4) from y = 10.
        var roofBox = world.AddBox(2001, (10f, 10f, 0f), (0.5f, 0.5f, 0.5f), density: 1f);
        // Wall drive: box on the floor at x = 4 pushed in +X toward the building's -X wall at x = 8.
        var wallBox = world.AddBox(2002, (4f, 0.5f, 0f), (0.5f, 0.5f, 0.5f), density: 1f, friction: 0.1f);

        var view = world.View;
        Assert.Equal((uint)Box3DSoaKind.StaticMesh, view.Kind[building]);
        Assert.Equal(0f, view.Mass[building]);

        for (var i = 0; i < 240; i++)
        {
            if (i < 120)
            {
                view.ForceX[wallBox] = 80f;
            }
            world.Step(Dt);
            // Wall box must never penetrate past the building's -X wall (x = 8 - 0.5 = 7.5).
            Assert.True(view.PositionX[wallBox] <= 7.5f + 0.03f, $"wall penetration at step {i}: x={view.PositionX[wallBox]}");
        }

        // Roof box rests cleanly on top of the mesh roof (y = 4 + 0.5 = 4.5).
        Assert.InRange(view.PositionY[roofBox], 4.5f - 0.03f, 4.5f + 0.03f);
        Assert.True(MathF.Abs(view.VelocityY[roofBox]) < 0.05f);
        // Wall box stopped flush against the -X wall.
        Assert.InRange(view.PositionX[wallBox], 7.4f, 7.53f);
    }

    [Fact]
    public void CastRayClosest_hits_both_static_heightfield_and_static_mesh_with_accurate_point_normal_and_identity()
    {
        // Sloped plane heightfield: h(x, z) = 0.5 * x, so surface normal is (-0.5, 1, 0) / sqrt(1.25).
        const int countX = 5;
        const int countZ = 5;
        var heights = new float[countX * countZ];
        for (var gz = 0; gz < countZ; gz++)
        {
            for (var gx = 0; gx < countX; gx++)
            {
                heights[gz * countX + gx] = 0.5f * gx;
            }
        }
        var hfOrigin = (-2f, 1f, -2f);
        const ulong hfStableId = 7001ul;

        var (vertices, indices) = BuildBoxPrismMesh(hx: 1.5f, hy: 2f, hz: 1.5f);
        var meshOrigin = (20f, 2f, 0f); // -X face at x = 18.5, normal (-1, 0, 0)
        const ulong meshStableId = 7002ul;

        using var world = new Box3DSoaWorld(capacity: 8, gravityY: -G);
        var hf = world.AddStaticHeightField(hfStableId, hfOrigin, heights, countX, countZ, (1f, 1f, 1f), 0f, 2f);
        var mesh = world.AddStaticMesh(meshStableId, meshOrigin, vertices, indices);

        // Ray straight down at world (0.25, 10, 0.25) -> local (2.25, 9, 2.25) -> terrain height = 1 + 0.5 * 2.25 = 2.125.
        var hfHit = world.CastRayClosest((0.25f, 10f, 0.25f), (0f, -20f, 0f));
        Assert.True(hfHit.Hit);
        Assert.Equal(hf.Lane, hfHit.Lane);
        Assert.Equal(hfStableId, hfHit.StableId);
        Assert.InRange(hfHit.Point.X, 0.249f, 0.251f);
        Assert.InRange(hfHit.Point.Y, 2.125f - 0.002f, 2.125f + 0.002f);
        Assert.InRange(hfHit.Point.Z, 0.249f, 0.251f);
        var invLen = 1f / MathF.Sqrt(1.25f);
        Assert.InRange(hfHit.Normal.X, -0.5f * invLen - 0.005f, -0.5f * invLen + 0.005f);
        Assert.InRange(hfHit.Normal.Y, 1.0f * invLen - 0.005f, 1.0f * invLen + 0.005f);
        Assert.InRange(hfHit.Normal.Z, -0.005f, 0.005f);

        // Ray in +X toward the mesh's -X face at x = 18.5.
        var meshHit = world.CastRayClosest((15f, 2f, 0.25f), (10f, 0f, 0f));
        Assert.True(meshHit.Hit);
        Assert.Equal(mesh.Lane, meshHit.Lane);
        Assert.Equal(meshStableId, meshHit.StableId);
        Assert.InRange(meshHit.Point.X, 18.499f, 18.501f);
        Assert.InRange(meshHit.Point.Y, 1.999f, 2.001f);
        Assert.InRange(meshHit.Normal.X, -1.001f, -0.999f);
        Assert.InRange(meshHit.Normal.Y, -0.001f, 0.001f);
        Assert.InRange(meshHit.Normal.Z, -0.001f, 0.001f);
    }

    [Fact]
    public void Repeated_add_step_remove_and_dispose_cycles_leave_no_crashes_or_stale_handles()
    {
        var flatHeights = new float[9];
        var (vertices, indices) = BuildBoxPrismMesh(hx: 1f, hy: 1f, hz: 1f);

        for (var worldCycle = 0; worldCycle < 10; worldCycle++)
        {
            using var world = new Box3DSoaWorld(
                capacity: 6, gravityY: -G,
                particles: new Box3DSoaParticleCapacities(4, 0, 0, 0, 0, 1));
            // Live particle ensures ymir_soa_gather_proxies walks static heightfield & mesh lanes safely.
            world.CreateParticles([new((10f, 5f, 0f), 0.1f, 0.05f)]);

            for (var cycle = 0; cycle < 20; cycle++)
            {
                var hfId = (ulong)(100 + cycle * 2);
                var meshId = (ulong)(101 + cycle * 2);
                var hf = world.AddStaticHeightField(hfId, (-1f, 0f, -1f), flatHeights, 3, 3, (1f, 1f, 1f), -1f, 1f);
                var mesh = world.AddStaticMesh(meshId, (5f, 1f, 0f), vertices, indices);
                var ball = world.AddSphere((ulong)(1000 + cycle), (0f, 0.4f, 0f), 0.5f, density: 1f);

                world.Step(Dt);
                Assert.True(world.View.ContactCount[hf] >= 1);

                world.RemoveBody(hf);
                world.RemoveBody(mesh);
                world.RemoveBody(ball);
                Assert.Throws<InvalidOperationException>(() => world.RemoveBody(hf));
                Assert.Throws<InvalidOperationException>(() => world.RemoveBody(mesh));

                world.Step(Dt);
                Assert.Equal(3, world.Facts.BodiesRemoved.Length);
                Assert.Contains(world.Facts.End.ToArray(), e => e.StableIdA == hfId || e.StableIdB == hfId);
            }
        }
    }

    [Fact]
    public unsafe void Invalid_heightfield_and_mesh_inputs_are_refused_cleanly()
    {
        using var world = new Box3DSoaWorld(capacity: 2);
        var heights = new float[4];
        var (vertices, indices) = BuildBoxPrismMesh(1f, 1f, 1f);

        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 1, 4, (1f, 1f, 1f), -1f, 1f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (0f, 1f, 1f), -1f, 1f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1f, 1f, 1f), 2f, 1f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), [0f, float.NaN, 0f, 0f], 2, 2, (1f, 1f, 1f), -1f, 1f));
        Assert.Throws<ArgumentException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), new float[3], 2, 2, (1f, 1f, 1f), -1f, 1f));
        // Height range and scaled-bound float overflow / >= 1e5f limits.
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1f, 1f, 1f), -2e38f, 2e38f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1e5f, 1f, 1f), -1f, 1f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1f, 1f, 1e5f), -1f, 1f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1f, 1e4f, 1f), -10f, 10f));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticHeightField(1, (0f, 0f, 0f), heights, 2, 2, (1f, 1e20f, 1f), 1e20f, 1e20f));

        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), vertices.AsSpan(0, 2), [0, 1, 0]));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), vertices, [0, 1, 99]));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), [Vector3.Zero, new(float.NaN, 0f, 0f), Vector3.UnitZ], [0, 1, 2]));
        Assert.Throws<ArgumentException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), vertices, [0, 1]));
        // Degenerate meshes (collinear or repeated-index triangles) and out-of-bounds vertex coordinates must be refused before b3CreateMesh.
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), [Vector3.Zero, Vector3.UnitX, new(2f, 0f, 0f)], [0, 1, 2]));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), [Vector3.Zero, Vector3.UnitX, Vector3.UnitZ], [0, 1, 0, 1, 2, 2]));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), [Vector3.Zero, new(1.5e5f, 0f, 0f), Vector3.UnitZ], [0, 1, 2]));
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(2, (0f, 0f, 0f), [Vector3.Zero, new(50000f, 0f, 0f), Vector3.UnitZ], [0, 1, 2]));

        // Native cap refusals (YMIR_SOA_INVALID_ARGUMENT == 1) without allocating 200+ MB in tests.
        var nativeHandle = (nint)typeof(Box3DSoaWorld)
            .GetField("_handle", System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance)!
            .GetValue(world)!;
        fixed (float* hPtr = heights)
        fixed (Vector3* vPtr = vertices)
        fixed (int* iPtr = indices)
        {
            Assert.Equal(1, Box3DSoaNative.ymir_box3d_soa_add_static_heightfield(
                nativeHandle, 3, 0f, 0f, 0f, hPtr, 8192, 8193, 1f, 1f, 1f, -1f, 1f, 0.6f, 0f, 0, out _));
            Assert.Equal(1, Box3DSoaNative.ymir_box3d_soa_add_static_mesh(
                nativeHandle, 4, 0f, 0f, 0f, (float*)vPtr, vertices.Length, iPtr, 16 * 1024 * 1024 + 1, 0.6f, 0f, 0, out _));
            Assert.Equal(1, Box3DSoaNative.ymir_box3d_soa_add_static_mesh(
                nativeHandle, 5, 0f, 0f, 0f, (float*)vPtr, 32 * 1024 * 1024 + 1, iPtr, 1, 0.6f, 0f, 0, out _));
        }

        // Valid additions still fit because refusals consumed no slots.
        world.AddStaticHeightField(10, (0f, 0f, 0f), heights, 2, 2, (1f, 1f, 1f), -1f, 1f);
        world.AddStaticMesh(11, (10f, 0f, 0f), vertices, indices);
        Assert.Throws<InvalidOperationException>(() =>
            world.AddStaticMesh(12, (20f, 0f, 0f), vertices, indices)); // full
    }

    [Fact]
    public void Off_thread_8_way_compile_heightfield_and_mesh_matches_synchronous_add_bit_for_bit()
    {
        const int countX = 25;
        const int countZ = 25;
        var heights = BuildBowlHeights(countX, countZ, 1f, 1f, out var minH, out var maxH);
        var (vertices, indices) = BuildBoxPrismMesh(hx: 2f, hy: 2f, hz: 2f);

        const int workers = 8;
        var compiledHfs = new Box3DCompiledHeightField[workers];
        var compiledMeshes = new Box3DCompiledMesh[workers];

        Parallel.For(0, workers, new ParallelOptions { MaxDegreeOfParallelism = workers }, i =>
        {
            compiledHfs[i] = Box3DSoaWorld.CompileHeightField(heights, countX, countZ, (1f, 1f, 1f), minH, maxH);
            compiledMeshes[i] = Box3DSoaWorld.CompileMesh(vertices, indices);
        });

        try
        {
            using var syncWorld = new Box3DSoaWorld(capacity: 16, gravityY: -G);
            using var asyncWorld = new Box3DSoaWorld(capacity: 16, gravityY: -G);

            syncWorld.AddStaticHeightField(1001, (-12f, 2f, -12f), heights, countX, countZ, (1f, 1f, 1f), minH, maxH, friction: 0.35f, materialId: 7);
            syncWorld.AddStaticMesh(1002, (10f, 2f, 0f), vertices, indices, friction: 0.45f, materialId: 9);
            var syncSphere = syncWorld.AddSphere(2001, (3f, 14f, 0f), 0.5f, density: 1f, friction: 0.35f);
            var syncBox = syncWorld.AddBox(2002, (10f, 8f, 0f), (0.4f, 0.4f, 0.4f), density: 1f, friction: 0.45f);

            asyncWorld.AddStaticHeightField(1001, (-12f, 2f, -12f), compiledHfs[0], friction: 0.35f, materialId: 7);
            asyncWorld.AddStaticMesh(1002, (10f, 2f, 0f), compiledMeshes[0], friction: 0.45f, materialId: 9);
            var asyncSphere = asyncWorld.AddSphere(2001, (3f, 14f, 0f), 0.5f, density: 1f, friction: 0.35f);
            var asyncBox = asyncWorld.AddBox(2002, (10f, 8f, 0f), (0.4f, 0.4f, 0.4f), density: 1f, friction: 0.45f);

            Assert.True(compiledHfs[0].IsDisposed);
            Assert.True(compiledMeshes[0].IsDisposed);
            Assert.Throws<ObjectDisposedException>(() => asyncWorld.AddStaticHeightField(9991, (0f, 0f, 0f), compiledHfs[0]));
            Assert.Throws<ObjectDisposedException>(() => asyncWorld.AddStaticMesh(9992, (0f, 0f, 0f), compiledMeshes[0]));

            for (var step = 0; step < 180; step++)
            {
                syncWorld.Step(Dt);
                asyncWorld.Step(Dt);
            }

            var sv = syncWorld.View;
            var av = asyncWorld.View;
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionX[syncSphere]), BitConverter.SingleToInt32Bits(av.PositionX[asyncSphere]));
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionY[syncSphere]), BitConverter.SingleToInt32Bits(av.PositionY[asyncSphere]));
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionZ[syncSphere]), BitConverter.SingleToInt32Bits(av.PositionZ[asyncSphere]));
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionX[syncBox]), BitConverter.SingleToInt32Bits(av.PositionX[asyncBox]));
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionY[syncBox]), BitConverter.SingleToInt32Bits(av.PositionY[asyncBox]));
            Assert.Equal(BitConverter.SingleToInt32Bits(sv.PositionZ[syncBox]), BitConverter.SingleToInt32Bits(av.PositionZ[asyncBox]));

            var syncRayHf = syncWorld.CastRayClosest((0f, 20f, 0f), (0f, -30f, 0f));
            var asyncRayHf = asyncWorld.CastRayClosest((0f, 20f, 0f), (0f, -30f, 0f));
            Assert.Equal(syncRayHf, asyncRayHf);

            var syncRayMesh = syncWorld.CastRayClosest((10f, 20f, 0f), (0f, -30f, 0f));
            var asyncRayMesh = asyncWorld.CastRayClosest((10f, 20f, 0f), (0f, -30f, 0f));
            Assert.Equal(syncRayMesh, asyncRayMesh);
        }
        finally
        {
            for (var i = 0; i < workers; i++)
            {
                compiledHfs[i]?.Dispose();
                compiledHfs[i]?.Dispose(); // idempotent double-dispose
                compiledMeshes[i]?.Dispose();
                compiledMeshes[i]?.Dispose();
            }
        }
    }

    [Fact]
    public void SwapStaticHeightField_and_SwapStaticMesh_preserve_lane_bump_generation_wake_bodies_and_emit_end_touch()
    {
        var flatLow = new float[9];
        var flatHigh = Enumerable.Repeat(4f, 9).ToArray();
        var (box2, idx2) = BuildBoxPrismMesh(hx: 2f, hy: 2f, hz: 2f);
        var (box1, idx1) = BuildBoxPrismMesh(hx: 1f, hy: 1f, hz: 1f);

        using var world = new Box3DSoaWorld(capacity: 4, gravityY: -G);
        using var hf0 = Box3DSoaWorld.CompileHeightField(flatHigh, 3, 3, (2f, 1f, 2f), 0f, 4f);
        using var mesh0 = Box3DSoaWorld.CompileMesh(box2, idx2);

        var hfHandle = world.AddStaticHeightField(101, (-2f, 0f, -2f), hf0, friction: 0.5f, materialId: 1);
        var meshHandle = world.AddStaticMesh(102, (10f, 2f, 0f), mesh0, friction: 0.5f, materialId: 2);
        var sphereOnHf = world.AddSphere(201, (0f, 4.55f, 0f), 0.5f, density: 1f);
        var sphereOnMesh = world.AddSphere(202, (10f, 4.55f, 0f), 0.5f, density: 1f);

        Assert.Equal(0, world.FreeBodySlots);

        for (var i = 0; i < 60; i++) world.Step(Dt);
        Assert.True(world.View.ContactCount[hfHandle] >= 1);
        Assert.True(world.View.ContactCount[meshHandle] >= 1);

        // Swap both in place while world has 0 free slots: must succeed without freeing/reallocating lanes.
        using var hf1 = Box3DSoaWorld.CompileHeightField(flatLow, 3, 3, (2f, 1f, 2f), 0f, 4f);
        using var mesh1 = Box3DSoaWorld.CompileMesh(box1, idx1);
        var hfSwapped = world.SwapStaticHeightField(hfHandle, (-2f, 0f, -2f), hf1, friction: 0.6f, materialId: 11);
        var meshSwapped = world.SwapStaticMesh(meshHandle, (10f, 1f, 0f), mesh1, friction: 0.6f, materialId: 12);

        Assert.Equal(hfHandle.Lane, hfSwapped.Lane);
        Assert.Equal(hfHandle.Generation + 1u, hfSwapped.Generation);
        Assert.Equal(meshHandle.Lane, meshSwapped.Lane);
        Assert.Equal(meshHandle.Generation + 1u, meshSwapped.Generation);
        Assert.Equal(0, world.FreeBodySlots);
        Assert.Equal(11ul, world.View.MaterialId[hfSwapped]);
        Assert.Equal(12ul, world.View.MaterialId[meshSwapped]);
        Assert.Equal(1f, world.View.PositionY[meshSwapped]);

        // Stale generation and mismatched kind must be refused without consuming the compiled handle.
        using var extraHf = Box3DSoaWorld.CompileHeightField(flatLow, 3, 3, (2f, 1f, 2f), 0f, 4f);
        Assert.Throws<InvalidOperationException>(() => world.SwapStaticHeightField(hfHandle, (-2f, 0f, -2f), extraHf));
        Assert.Throws<InvalidOperationException>(() => world.SwapStaticHeightField(meshSwapped, (10f, 1f, 0f), extraHf));
        Assert.False(extraHf.IsDisposed);

        // Multiple swaps in one step must grow retired_shapes cleanly beyond initial capacity (4).
        var curHf = hfSwapped;
        for (var s = 0; s < 6; s++)
        {
            using var nextHf = Box3DSoaWorld.CompileHeightField(flatLow, 3, 3, (2f, 1f, 2f), 0f, 4f);
            curHf = world.SwapStaticHeightField(curHf, (-2f, 0f, -2f), nextHf, friction: 0.6f, materialId: 11);
        }

        world.Step(Dt);
        Assert.Empty(world.Facts.BodiesRemoved.ToArray());
        Assert.Contains(world.Facts.End.ToArray(), e => e.StableIdA == 101ul || e.StableIdB == 101ul);
        Assert.Contains(world.Facts.End.ToArray(), e => e.StableIdA == 102ul || e.StableIdB == 102ul);

        // Both spheres fall onto the lowered surfaces after the swap.
        for (var i = 0; i < 90; i++) world.Step(Dt);
        Assert.True(world.View.PositionY[sphereOnHf] < 1.0f, $"sphere on swapped HF did not fall: y={world.View.PositionY[sphereOnHf]}");
        Assert.True(world.View.PositionY[sphereOnMesh] < 3.0f, $"sphere on swapped mesh did not fall: y={world.View.PositionY[sphereOnMesh]}");
    }

    [Fact]
    public void Full_world_leaves_compiled_handles_valid_for_retry_after_slot_freed()
    {
        var heights = new float[4];
        var (vertices, indices) = BuildBoxPrismMesh(1f, 1f, 1f);

        using var world = new Box3DSoaWorld(capacity: 1, gravityY: -G);
        var blocker = world.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));

        using var compiledHf = Box3DSoaWorld.CompileHeightField(heights, 2, 2, (1f, 1f, 1f), -1f, 1f);
        using var compiledMesh = Box3DSoaWorld.CompileMesh(vertices, indices);

        // World is full (YMIR_SOA_FULL): handles must stay intact.
        Assert.Throws<InvalidOperationException>(() => world.AddStaticHeightField(2, (0f, 0f, 0f), compiledHf));
        Assert.Throws<InvalidOperationException>(() => world.AddStaticMesh(3, (5f, 0f, 0f), compiledMesh));
        Assert.False(compiledHf.IsDisposed);
        Assert.False(compiledMesh.IsDisposed);

        // Free the slot, advance one step so the tombstone is reusable, then attach compiledHf cleanly.
        world.RemoveBody(blocker);
        world.Step(Dt);
        var attached = world.AddStaticHeightField(2, (0f, 0f, 0f), compiledHf);
        Assert.True(compiledHf.IsDisposed);
        Assert.Equal((uint)Box3DSoaKind.StaticHeightField, world.View.Kind[attached]);
    }

    [Fact]
    public async Task Concurrent_Dispose_during_failing_AddStatic_never_reverts_IsDisposed_or_leaks()
    {
        var heights = new float[4];
        var (vertices, indices) = BuildBoxPrismMesh(1f, 1f, 1f);

        using var fullWorld = new Box3DSoaWorld(capacity: 1, gravityY: -G);
        fullWorld.AddStaticBox(1, (0f, -10f, 0f), (1f, 1f, 1f));

        int revertedToNotDisposed = 0;
        for (int iter = 0; iter < 500; iter++)
        {
            var hf = Box3DSoaWorld.CompileHeightField(heights, 2, 2, (1f, 1f, 1f), -1f, 1f);
            var mesh = Box3DSoaWorld.CompileMesh(vertices, indices);
            using var start = new ManualResetEventSlim(false);

            var disposeTask = Task.Run(() =>
            {
                start.Wait();
                hf.Dispose();
                mesh.Dispose();
            });

            start.Set();
            try { fullWorld.AddStaticHeightField(2, (0f, 0f, 0f), hf); } catch (InvalidOperationException) { }
            try { fullWorld.AddStaticMesh(3, (5f, 0f, 0f), mesh); } catch (InvalidOperationException) { }

            await disposeTask;

            if (!hf.IsDisposed) Interlocked.Increment(ref revertedToNotDisposed);
            if (!mesh.IsDisposed) Interlocked.Increment(ref revertedToNotDisposed);
        }

        Assert.Equal(0, revertedToNotDisposed);
    }
}
