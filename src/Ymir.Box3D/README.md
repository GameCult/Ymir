# GameCult.Ymir.Box3D

Managed and native 3D SoA rigid-body + PBD/SPH particle boundary around pinned Box3D (`extern/box3d`), consumed by `Lodur` and `BadDaySimulator`.

The NuGet package bundles the compiled native library under `runtimes/<rid>/native`, so package consumers do not need CMake, a C compiler, or the Box3D submodule. Source builds use CMake to compile `native/Ymir.Box3D` (`ymir_box3d_soa.c`, `ymir_particles.c`, and `extern/box3d`).

Box3D is MIT licensed; its license is included in the package.
