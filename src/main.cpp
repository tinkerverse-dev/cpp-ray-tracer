#include "raytracer.hpp"

#include <fstream>
#include <iostream>

int main(int argc, char** argv) {
    std::string out_path = (argc >= 2) ? argv[1] : "render.ppm";
    auto scene = rt::make_demo_scene();
    rt::BvhNode bvh(scene.objects);
    rt::Camera cam({0.0, 0.6, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);
    rt::RenderConfig cfg;
    cfg.width = 160;
    cfg.height = 90;
    cfg.samples_per_pixel = 12;
    cfg.max_depth = 8;

    auto img = rt::render_scene(bvh, cam, cfg);
    auto ppm = img.to_ppm_p6();
    std::ofstream out(out_path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(ppm.data()), static_cast<std::streamsize>(ppm.size()));
    std::cout << "Rendered " << img.width << "x" << img.height << " to " << out_path << "\n";
    return 0;
}
