# Ymir

Ymir is GameCult's 3D physics boundary around a pinned Box3D release (`extern/box3d`), consumed directly by `Lodur` and `BadDaySimulator`.

Box3D owns rigid-body integration, collision geometry, broadphase, joints, and contact solving. Ymir adds a C17 native SoA wrapper (`native/Ymir.Box3D`) with an embedded XPBD solid + SPH fluid particle solver (`ymir_particles.c`) and a managed `.NET 8` binding (`src/Ymir.Box3D`, package `GameCult.Ymir.Box3D`).

## Entry Points

- `src/Ymir.Box3D/Box3DSoaWorld.cs`: managed 3D SoA world (`Box3DSoaWorld`, `Box3DSoaView`, `Box3DSoaFacts`) exposing contiguous body, joint, particle, constraint, wet-patch, and sensor lanes read in place.
- `native/Ymir.Box3D/ymir_box3d_soa.c` and `native/Ymir.Box3D/ymir_particles.c`: native SoA world (ABI 21) and PBD/SPH particle engine built into `ymir_box3d` (`ymir_box3d.dll` / `libymir_box3d.so` / `libymir_box3d.dylib`).
- `tests/Ymir.Box3D.Soa.Tests/`: xUnit verification suite covering rigid dynamics, joints, grabs, contact facts, impulses, removals, particles, cloth/rope coupling, fluids, wet patches, and sensors.
- `docs/soa-world.md`: SoA world contract, lane semantics, and measured bounds.
- `docs/box3d-parity.md`: pinned Box3D fork provenance (`extern/box3d`) and observed upstream behavior.

## Build And Test

Initialize the pinned Box3D submodule and build/test with CMake + a C17 compiler:

```powershell
git submodule update --init --recursive
dotnet test Ymir.slnx
```

Box3D is MIT licensed; its license is retained in `extern/box3d/LICENSE` and packed in `GameCult.Ymir.Box3D`.
