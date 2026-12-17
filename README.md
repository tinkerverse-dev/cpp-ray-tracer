# cpp-ray-tracer

A multi-threaded Monte Carlo path tracer implemented in pure C++20 using only the C++ standard library (`std::thread`, `std::atomic`, `std::mt19937_64`). It features a bounding volume hierarchy (`BVH`) acceleration structure, `Lambertian`, `Metal`, `Dielectric` (Snell law and Schlick approximation), and `DiffuseLight` materials, checkerboard procedural textures, and `PPM` (`P6`) / 24-bit `BMP` image export.

## Features

- `Vec3`, `Ray`, orthonormal camera basis with configurable vertical FOV
- Shapes: `Sphere` and axis-aligned `XzRect` / `XyRect`
- Bounding Volume Hierarchy (`BvhNode`) for fast ray-scene intersection
- Materials: `Lambertian` diffuse (solid and `CheckerTexture`), `Metal`, `Dielectric` glass refraction, `DiffuseLight`
- Lock-free multi-threaded scanline rendering across hardware workers
- Binary `PPM` (`P6`) and uncompressed 24-bit `BMP` serialization

## Build and Test

```sh
make all
./build/ray_tracer output.ppm
make test
make sanitize
```

## Credits

Inspired by *Ray Tracing in One Weekend* (`CC0-1.0`). See `NOTICE` for details.

## License

MIT
