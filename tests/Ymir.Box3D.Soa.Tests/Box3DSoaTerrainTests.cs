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
}
