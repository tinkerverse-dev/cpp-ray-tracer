# cpp-ray-tracer

[![CI](https://github.com/tinkerverse-dev/cpp-ray-tracer/actions/workflows/ci.yml/badge.svg)](https://github.com/tinkerverse-dev/cpp-ray-tracer/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

A deterministic, multi-threaded Monte Carlo path tracer written in C++20 using only the C++ standard library (`std::thread`, `std::atomic`, `std::mt19937_64`). It builds a Bounding Volume Hierarchy (`BVH`) over scene primitives, evaluates Lambertian diffuse, fuzzy metal, Snell/Schlick dielectric glass, and emissive materials, and exports binary `PPM` (`P6`) and 24-bit `BMP` images without external dependencies.

## Architecture

```text
  Camera::get_ray(u, v)
           |
           v
  +------------------+     row work queue (std::atomic<int>)
  |  Worker Threads  |---> per-scanline SplitMix64 + mt19937_64 seed
  +------------------+
           |
           v
  +------------------+     slab test (parallel & degenerate ray safe)
  |     BvhNode      |---> Sphere / XzPlane intersection -> HitRecord
  +------------------+
           |
           v
  +------------------+     Lambertian (Solid / Checker), Metal,
  | Material Scatter |---> Dielectric (Snell + TIR + Schlick), DiffuseLight
  +------------------+
           |
           v
  ImageBuffer (gamma-2 RGB) ---> to_ppm_p6() / to_bmp() (BGR + 4B pad)
```

## Module Layout

- `include/raytracer.hpp`: math types (`Vec3`, `Ray`, `Aabb`), texture/material interfaces, primitives, `BvhNode`, `Camera`, `RenderConfig`, and `ImageBuffer`
- `src/bvh.cpp`: slab AABB test, `Sphere`/`XzPlane` intersections, `HittableList`, and median-split `BvhNode`
- `src/renderer.cpp`: recursive path tracing, Fresnel/Snell optics, lock-free scanline scheduler, and `PPM`/`BMP` encoders
- `src/main.cpp`: CLI binary supporting `.ppm` and `.bmp` output paths with error reporting
- `tests/test_main.cpp`: 9 unit tests covering optics, BVH vs brute-force parity, thread determinism, and binary image encoding

## Build, Run, and Test

```sh
make all
./build/ray_tracer output.ppm
./build/ray_tracer output.bmp
make test
make sanitize
```

Sample output:

```text
Rendered 160x90 (PPM) to output.ppm
```

## Design Trade-offs

- **Offline CPU rendering for portable headless CI**: writing `PPM` and `BMP` buffers directly removes OpenGL/SDL/libpng dependencies so builds, sanitizers, and thread checks run in headless Linux and macOS environments.
- **Per-scanline deterministic seeding**: seeding each scanline from `(cfg.seed, row)` produces bit-identical output across single-threaded and multi-threaded runs, at the small cost of constructing one PRNG per scanline.
- **Median-split BVH**: splitting on the bounding box longest axis keeps construction short and predictable for small scenes; larger triangle meshes would benefit from a Surface Area Heuristic (`SAH`) builder.

## Credits

Inspired by *Ray Tracing in One Weekend* (`CC0-1.0`). See `NOTICE` for details.

## License

MIT
