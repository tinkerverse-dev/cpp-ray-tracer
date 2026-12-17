#include "raytracer.hpp"

#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
#include <set>

static void test_vec3_and_dielectric_optics() {
    rt::Vec3 a{1.0, 2.0, 3.0};
    rt::Vec3 b{4.0, -5.0, 6.0};
    assert(std::fabs(a.dot(b) - 12.0) < 1e-9);
    rt::Vec3 c = a.cross(b);
    assert(std::fabs(c.dot(a)) < 1e-9 && std::fabs(c.dot(b)) < 1e-9);

    rt::Vec3 refr = rt::refract_vec(rt::Vec3{0.5, -0.8660254, 0.0}.normalized(), {0.0, 1.0, 0.0}, 1.0 / 1.5);
    assert(refr.y < 0.0);
    double r0 = rt::Dielectric::reflectance(1.0, 1.5);
    assert(std::fabs(r0 - 0.04) < 1e-6);

    rt::Dielectric glass(1.5);
    rt::HitRecord rec;
    rec.p = {0.0, 0.0, 0.0};
    rec.normal = {0.0, 1.0, 0.0};
    rec.front_face = true;
    std::mt19937_64 rng(7);
    rt::Vec3 att;
    rt::Ray sc;
    assert(glass.scatter(rt::Ray{{0.0, 1.0, 0.0}, {0.2, -1.0, 0.0}}, rec, att, sc, rng));
    assert(att.x == 1.0 && att.y == 1.0 && att.z == 1.0);
}

static void test_bvh_matches_brute_force() {
    auto list = rt::make_demo_scene();
    rt::BvhNode bvh(list.objects);
    rt::Camera cam({0.0, 0.5, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);

    for (int j = 0; j < 10; j++) {
        for (int i = 0; i < 16; i++) {
            rt::Ray r = cam.get_ray(i / 15.0, j / 9.0);
            rt::HitRecord rec_list, rec_bvh;
            bool h1 = list.hit(r, 0.001, 1e9, rec_list);
            bool h2 = bvh.hit(r, 0.001, 1e9, rec_bvh);
            assert(h1 == h2);
            if (h1) {
                assert(std::fabs(rec_list.t - rec_bvh.t) < 1e-9);
            }
        }
    }
}

static void test_multithreaded_render_ppm_and_bmp() {
    auto list = rt::make_demo_scene();
    rt::BvhNode bvh(list.objects);
    rt::Camera cam({0.0, 0.6, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);
    rt::RenderConfig cfg;
    cfg.width = 48;
    cfg.height = 27;
    cfg.samples_per_pixel = 4;
    cfg.max_depth = 6;
    cfg.num_threads = 4;

    auto img = rt::render_scene(bvh, cam, cfg);
    auto ppm = img.to_ppm_p6();
    assert(ppm.size() == 13U + 48U * 27U * 3U);
    assert(ppm[0] == 'P' && ppm[1] == '6');

    auto bmp = img.to_bmp();
    assert(bmp.size() == 54U + 48U * 27U * 3U);
    assert(bmp[0] == 'B' && bmp[1] == 'M');

    std::set<uint32_t> distinct;
    for (size_t i = 0; i + 2U < img.rgb.size(); i += 3U) {
        distinct.insert((uint32_t(img.rgb[i]) << 16) | (uint32_t(img.rgb[i + 1U]) << 8) | img.rgb[i + 2U]);
    }
    assert(distinct.size() > 15U);
}

int main() {
    test_vec3_and_dielectric_optics();
    test_bvh_matches_brute_force();
    test_multithreaded_render_ppm_and_bmp();
    std::cout << "cpp-ray-tracer: 3/3 suites passed\n";
    return 0;
}
