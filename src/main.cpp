#include "raytracer.hpp"

#include <fstream>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    std::string out_path = "render.ppm";
    if (argc == 2) {
        std::string arg = argv[1];
        if (arg == "-h" || arg == "--help") {
            std::cout << "Usage: ray_tracer [output.ppm|output.bmp]\n";
            return 0;
        }
        if (!arg.empty() && arg[0] == '-') {
            std::cerr << "Unknown option: " << arg << "\n";
            return 1;
        }
        out_path = arg;
    } else if (argc > 2) {
        std::cerr << "Usage: ray_tracer [output.ppm|output.bmp]\n";
        return 1;
    }

    auto scene = rt::make_demo_scene();
    rt::BvhNode bvh(scene.objects);
    rt::Camera cam({0.0, 0.6, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);
    rt::RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 90;
    cfg.samples_per_pixel = 12;
    cfg.max_depth = 8;

    auto img = rt::render_scene(bvh, cam, cfg);
    bool as_bmp = out_path.size() >= 4U && out_path.substr(out_path.size() - 4U) == ".bmp";
    auto bytes = as_bmp ? img.to_bmp() : img.to_ppm_p6();

    std::ofstream out(out_path, std::ios::binary);
    if (!out) {
        std::cerr << "Failed to open output file: " << out_path << "\n";
        return 1;
    }
    out.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (!out) {
        std::cerr << "Failed to write image bytes to: " << out_path << "\n";
        return 1;
    }
    std::cout << "Rendered " << img.width << "x" << img.height << " (" << (as_bmp ? "BMP" : "PPM")
              << ") to " << out_path << "\n";
    return 0;
}
