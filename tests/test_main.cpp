#include "raytracer.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

int g_tests_run = 0;

void require(bool cond, const char* expr, int line) {
    if (!cond) {
        std::cerr << "FAIL at line " << line << ": " << expr << "\n";
        std::exit(1);
    }
}

#define CHECK(cond) require((cond), #cond, __LINE__)

uint32_t read_le32(const std::vector<uint8_t>& buf, size_t off) {
    return static_cast<uint32_t>(buf[off]) |
           (static_cast<uint32_t>(buf[off + 1U]) << 8) |
           (static_cast<uint32_t>(buf[off + 2U]) << 16) |
           (static_cast<uint32_t>(buf[off + 3U]) << 24);
}

void test_vec3_and_ray_math() {
    rt::Vec3 a{1.0, 2.0, 3.0};
    rt::Vec3 b{4.0, -5.0, 6.0};
    CHECK(std::fabs(a.dot(b) - 12.0) < 1e-9);

    rt::Vec3 c = a.cross(b);
    CHECK(std::fabs(c.dot(a)) < 1e-9);
    CHECK(std::fabs(c.dot(b)) < 1e-9);

    rt::Vec3 z{0.0, 0.0, 0.0};
    CHECK(z.near_zero());
    rt::Vec3 zn = z.normalized();
    CHECK(std::fabs(zn.length() - 1.0) < 1e-9);

    rt::Ray r{{1.0, 2.0, 3.0}, {0.5, -1.0, 2.0}};
    rt::Vec3 p = r.at(2.0);
    CHECK(std::fabs(p.x - 2.0) < 1e-9 && std::fabs(p.y - 0.0) < 1e-9 && std::fabs(p.z - 7.0) < 1e-9);
}

void test_aabb_parallel_and_degenerate_rays() {
    rt::Aabb box{{-1.0, -1.0, -1.0}, {1.0, 2.0, 4.0}};
    CHECK(box.longest_axis() == 2);

    // Axis-parallel ray along +Z inside X/Y slab must hit.
    CHECK(box.hit(rt::Ray{{0.0, 0.5, -5.0}, {0.0, 0.0, 1.0}}, 0.001, 100.0));
    // Axis-parallel ray right on X=min_pt boundary must hit without NaN.
    CHECK(box.hit(rt::Ray{{-1.0, 0.5, -5.0}, {0.0, 0.0, 1.0}}, 0.001, 100.0));
    // Axis-parallel ray outside X slab must miss even when dir.x == 0.
    CHECK(!box.hit(rt::Ray{{2.5, 0.5, -5.0}, {0.0, 0.0, 1.0}}, 0.001, 100.0));
    // Zero-direction degenerate ray must never hit.
    CHECK(!box.hit(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}, 0.001, 100.0));
    // Inverted t interval must miss.
    CHECK(!box.hit(rt::Ray{{0.0, 0.0, -5.0}, {0.0, 0.0, 1.0}}, 10.0, 2.0));
    // Zero-thickness axis-aligned slab must hit; default inverted Aabb must miss.
    rt::Aabb flat_slab{{0.0, 0.0, 0.0}, {1.0, 0.0, 1.0}};
    CHECK(flat_slab.hit(rt::Ray{{0.5, 1.0, 0.5}, {0.0, -1.0, 0.0}}, 0.001, 10.0));
    rt::Aabb default_empty;
    CHECK(!default_empty.hit(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}, 0.001, 100.0));

    rt::Aabb b2{{-3.0, 0.0, 0.0}, {0.0, 5.0, 1.0}};
    rt::Aabb merged = rt::Aabb::surrounding(box, b2);
    CHECK(std::fabs(merged.min_pt.x - (-3.0)) < 1e-9 && std::fabs(merged.max_pt.y - 5.0) < 1e-9);
}

void test_sphere_and_plane_intersections() {
    auto mat = std::make_shared<rt::Lambertian>(rt::Vec3{0.5, 0.5, 0.5});
    rt::Sphere s({0.0, 0.0, -3.0}, 1.0, mat);
    rt::HitRecord rec;

    CHECK(s.hit(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, 0.001, 100.0, rec));
    CHECK(std::fabs(rec.t - 2.0) < 1e-9);
    CHECK(rec.front_face);
    CHECK(std::fabs(rec.normal.z - 1.0) < 1e-9);

    // Back-face hit from inside sphere.
    CHECK(s.hit(rt::Ray{{0.0, 0.0, -3.0}, {0.0, 0.0, -1.0}}, 0.001, 100.0, rec));
    CHECK(std::fabs(rec.t - 1.0) < 1e-9);
    CHECK(!rec.front_face);
    CHECK(std::fabs(rec.normal.z - 1.0) < 1e-9);

    CHECK(!s.hit(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}, 0.001, 100.0, rec));
    rt::Sphere deg({0.0, 0.0, -3.0}, 0.0, mat);
    CHECK(!deg.hit(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}}, 0.001, 100.0, rec));

    rt::XzPlane plane(2.0, -2.0, -4.0, 4.0, -1.0, mat);
    CHECK(!plane.hit(rt::Ray{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 0.001, 100.0, rec));
    CHECK(plane.hit(rt::Ray{{0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}}, 0.001, 100.0, rec));
    CHECK(std::fabs(rec.t - 2.0) < 1e-9);
    CHECK(std::fabs(rec.u - 0.5) < 1e-9 && std::fabs(rec.v - 0.5) < 1e-9);
}

void test_bvh_empty_single_and_bruteforce_parity() {
    bool threw_empty = false;
    try {
        std::vector<std::shared_ptr<rt::Hittable>> empty;
        rt::BvhNode node(empty);
        (void)node;
    } catch (const std::invalid_argument&) {
        threw_empty = true;
    }
    CHECK(threw_empty);

    bool threw_null = false;
    try {
        std::vector<std::shared_ptr<rt::Hittable>> bad{nullptr};
        rt::BvhNode node(bad);
        (void)node;
    } catch (const std::invalid_argument&) {
        threw_null = true;
    }
    CHECK(threw_null);

    auto mat = std::make_shared<rt::Lambertian>(rt::Vec3{0.2, 0.7, 0.3});
    auto single_sphere = std::make_shared<rt::Sphere>(rt::Vec3{0.0, 0.0, -2.0}, 0.5, mat);
    rt::BvhNode single_bvh({single_sphere});
    rt::HitRecord r1, r2;
    rt::Ray probe{{0.0, 0.0, 0.0}, {0.0, 0.0, -1.0}};
    CHECK(single_sphere->hit(probe, 0.001, 100.0, r1));
    CHECK(single_bvh.hit(probe, 0.001, 100.0, r2));
    CHECK(std::fabs(r1.t - r2.t) < 1e-9);

    auto list = rt::make_demo_scene();
    rt::BvhNode bvh(list.objects);
    rt::Camera cam({0.0, 0.5, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);

    for (int j = 0; j < 12; j++) {
        for (int i = 0; i < 20; i++) {
            rt::Ray r = cam.get_ray(i / 19.0, j / 11.0);
            rt::HitRecord rec_list, rec_bvh;
            bool h1 = list.hit(r, 0.001, 1e9, rec_list);
            bool h2 = bvh.hit(r, 0.001, 1e9, rec_bvh);
            CHECK(h1 == h2);
            if (h1) {
                CHECK(std::fabs(rec_list.t - rec_bvh.t) < 1e-9);
                CHECK(std::fabs(rec_list.normal.dot(rec_bvh.normal) - 1.0) < 1e-9);
            }
        }
    }

    std::vector<rt::Ray> axis_rays = {
        {{0.0, 0.0, 2.0}, {0.0, 0.0, -1.0}},
        {{-1.1, 0.0, 2.0}, {0.0, 0.0, -1.0}},
        {{0.0, 5.0, -1.0}, {0.0, -1.0, 0.0}},
        {{5.0, 0.0, -1.0}, {-1.0, 0.0, 0.0}},
        {{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}},
    };
    for (const auto& r : axis_rays) {
        rt::HitRecord rec_list, rec_bvh;
        bool h1 = list.hit(r, 0.001, 1e9, rec_list);
        bool h2 = bvh.hit(r, 0.001, 1e9, rec_bvh);
        CHECK(h1 == h2);
        if (h1) {
            CHECK(std::fabs(rec_list.t - rec_bvh.t) < 1e-9);
        }
    }
}

void test_lambertian_metal_and_checker_texture() {
    rt::CheckerTexture checker(1.0, {1.0, 1.0, 1.0}, {0.0, 0.0, 0.0});
    rt::Vec3 c1 = checker.value(0.0, 0.0, {0.5, 0.5, 0.5});
    rt::Vec3 c2 = checker.value(0.0, 0.0, {-0.5, 0.5, 0.5});
    CHECK(std::fabs(c1.x - 1.0) < 1e-9 && std::fabs(c2.x - 0.0) < 1e-9);

    rt::CheckerTexture safe_checker(0.0, {0.2, 0.2, 0.2}, {0.8, 0.8, 0.8});
    rt::Vec3 sc_col = safe_checker.value(0.0, 0.0, {0.5, 0.5, 0.5});
    CHECK(std::isfinite(sc_col.x));

    std::mt19937_64 rng(42);
    rt::HitRecord rec;
    rec.p = {0.0, 0.0, 0.0};
    rec.normal = {0.0, 1.0, 0.0};
    rec.front_face = true;

    rt::Lambertian diff(rt::Vec3{0.4, 0.6, 0.8});
    rt::Vec3 att;
    rt::Ray scattered;
    CHECK(diff.scatter(rt::Ray{{0.0, 1.0, 0.0}, {0.0, -1.0, 0.0}}, rec, att, scattered, rng));
    CHECK(std::fabs(att.y - 0.6) < 1e-9);
    CHECK(!scattered.dir.near_zero());

    rt::Metal mirror({0.9, 0.8, 0.7}, -0.5);
    rt::Ray incoming{{-1.0, 1.0, 0.0}, rt::Vec3{1.0, -1.0, 0.0}.normalized()};
    CHECK(mirror.scatter(incoming, rec, att, scattered, rng));
    rt::Vec3 expected_ref = rt::Vec3{1.0, 1.0, 0.0}.normalized();
    CHECK((scattered.dir.normalized() - expected_ref).length() < 1e-9);
    CHECK(std::fabs(att.x - 0.9) < 1e-9);
}

void test_dielectric_snell_tir_and_schlick() {
    rt::Vec3 in_dir = rt::Vec3{0.6, -0.8, 0.0}.normalized();
    rt::Vec3 normal{0.0, 1.0, 0.0};
    rt::Vec3 refr = rt::refract_vec(in_dir, normal, 1.0 / 1.5);
    double sin_in = std::fabs(in_dir.x);
    double sin_out = std::fabs(refr.x);
    CHECK(refr.y < 0.0);
    CHECK(std::fabs(1.0 * sin_in - 1.5 * sin_out) < 1e-9);

    CHECK(std::fabs(rt::Dielectric::reflectance(1.0, 1.5) - 0.04) < 1e-6);
    CHECK(std::fabs(rt::Dielectric::reflectance(0.0, 1.5) - 1.0) < 1e-9);

    // Total internal reflection inside glass (n=1.5) at steep angle (sin=0.9 > 1/1.5).
    rt::Dielectric glass(1.5);
    rt::HitRecord inside_rec;
    inside_rec.p = {0.0, 0.0, 0.0};
    inside_rec.normal = {0.0, -1.0, 0.0};
    inside_rec.front_face = false;
    rt::Ray steep_ray{{0.0, -1.0, 0.0}, rt::Vec3{0.9, std::sqrt(1.0 - 0.81), 0.0}};

    std::mt19937_64 rng(99);
    for (int trial = 0; trial < 32; trial++) {
        rt::Vec3 att;
        rt::Ray sc;
        CHECK(glass.scatter(steep_ray, inside_rec, att, sc, rng));
        CHECK(att.x == 1.0 && att.y == 1.0 && att.z == 1.0);
        CHECK(sc.dir.dot(inside_rec.normal) > 0.0);
    }
}

void test_diffuse_light_material() {
    rt::DiffuseLight light({3.0, 2.5, 1.0});
    rt::HitRecord rec;
    rt::Vec3 att;
    rt::Ray sc;
    std::mt19937_64 rng(1);
    CHECK(!light.scatter(rt::Ray{{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}}, rec, att, sc, rng));
    rt::Vec3 em = light.emitted(0.5, 0.5, {0.0, 0.0, 0.0});
    CHECK(std::fabs(em.x - 3.0) < 1e-9 && std::fabs(em.y - 2.5) < 1e-9 && std::fabs(em.z - 1.0) < 1e-9);
}

void test_multithreaded_determinism_and_edge_dimensions() {
    auto list = rt::make_demo_scene();
    rt::BvhNode bvh(list.objects);
    rt::Camera cam({0.0, 0.6, 1.8}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}, 45.0, 16.0 / 9.0);

    rt::RenderConfig cfg;
    cfg.width = 40;
    cfg.height = 24;
    cfg.samples_per_pixel = 4;
    cfg.max_depth = 6;
    cfg.seed = 0xCAFEBABE12345678ULL;

    cfg.num_threads = 1;
    auto img1 = rt::render_scene(bvh, cam, cfg);

    cfg.num_threads = 4;
    auto img4 = rt::render_scene(bvh, cam, cfg);

    CHECK(img1.rgb.size() == 40U * 24U * 3U);
    CHECK(img1.rgb == img4.rgb);

    std::set<uint32_t> distinct;
    for (size_t i = 0; i + 2U < img4.rgb.size(); i += 3U) {
        distinct.insert((uint32_t(img4.rgb[i]) << 16) | (uint32_t(img4.rgb[i + 1U]) << 8) | img4.rgb[i + 2U]);
    }
    CHECK(distinct.size() > 15U);

    rt::RenderConfig tiny = cfg;
    tiny.width = 1;
    tiny.height = 1;
    tiny.num_threads = 4;
    auto img_1x1 = rt::render_scene(bvh, cam, tiny);
    CHECK(img_1x1.width == 1 && img_1x1.height == 1 && img_1x1.rgb.size() == 3U);

    rt::RenderConfig invalid = cfg;
    invalid.width = 0;
    auto img_empty = rt::render_scene(bvh, cam, invalid);
    CHECK(img_empty.rgb.empty());
    CHECK(img_empty.to_ppm_p6().empty());
    CHECK(img_empty.to_bmp().empty());

    // Vertical look-at singularity (vup parallel to view axis) keeps orthonormal non-zero viewport.
    rt::Camera top_down({0.0, 10.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, 45.0, 1.0);
    CHECK(top_down.horizontal.length() > 0.1 && top_down.vertical.length() > 0.1);
    CHECK(std::fabs(top_down.horizontal.dot(top_down.vertical)) < 1e-9);

    // Non-finite background values clamp safely without NaN float-cast UB.
    rt::RenderConfig nan_cfg = tiny;
    nan_cfg.background = {std::numeric_limits<double>::quiet_NaN(), -5.0, std::numeric_limits<double>::infinity()};
    auto img_nan = rt::render_scene(bvh, top_down, nan_cfg);
    CHECK(img_nan.rgb.size() == 3U);
}

void test_ppm_and_bmp_row_padding_and_bgr_layout() {
    // 5x3 image -> row_bytes = 15 -> pad = 1 -> stride = 16 -> img_bytes = 48 -> total = 102.
    rt::ImageBuffer img;
    img.width = 5;
    img.height = 3;
    img.rgb.assign(5U * 3U * 3U, 0U);

    img.rgb[0] = 10U;
    img.rgb[1] = 20U;
    img.rgb[2] = 30U;
    size_t br = (2U * 5U + 4U) * 3U;
    img.rgb[br] = 200U;
    img.rgb[br + 1U] = 150U;
    img.rgb[br + 2U] = 100U;

    auto ppm = img.to_ppm_p6();
    std::string expected_hdr = "P6\n5 3\n255\n";
    CHECK(ppm.size() == expected_hdr.size() + 45U);
    CHECK(std::string(ppm.begin(), ppm.begin() + static_cast<std::ptrdiff_t>(expected_hdr.size())) == expected_hdr);
    CHECK(ppm[expected_hdr.size()] == 10U && ppm[expected_hdr.size() + 1U] == 20U && ppm[expected_hdr.size() + 2U] == 30U);

    auto bmp = img.to_bmp();
    CHECK(bmp.size() == 54U + 48U);
    CHECK(bmp[0] == 'B' && bmp[1] == 'M');
    CHECK(read_le32(bmp, 2U) == 102U);
    CHECK(read_le32(bmp, 10U) == 54U);
    CHECK(read_le32(bmp, 14U) == 40U);
    CHECK(read_le32(bmp, 18U) == 5U);
    CHECK(read_le32(bmp, 22U) == 3U);
    CHECK(bmp[26] == 1U && bmp[28] == 24U);
    CHECK(read_le32(bmp, 34U) == 48U);

    size_t bmp_br = 54U + 4U * 3U;
    CHECK(bmp[bmp_br] == 100U && bmp[bmp_br + 1U] == 150U && bmp[bmp_br + 2U] == 200U);
    CHECK(bmp[54U + 15U] == 0U);

    size_t bmp_tl = 54U + 2U * 16U;
    CHECK(bmp[bmp_tl] == 30U && bmp[bmp_tl + 1U] == 20U && bmp[bmp_tl + 2U] == 10U);
    CHECK(bmp[54U + 2U * 16U + 15U] == 0U);
}

#define RUN_TEST(fn)                                       \
    do {                                                   \
        fn();                                              \
        g_tests_run++;                                     \
        std::cout << "  [PASS] " << #fn << "\n";           \
    } while (false)

}  // namespace

int main() {
    RUN_TEST(test_vec3_and_ray_math);
    RUN_TEST(test_aabb_parallel_and_degenerate_rays);
    RUN_TEST(test_sphere_and_plane_intersections);
    RUN_TEST(test_bvh_empty_single_and_bruteforce_parity);
    RUN_TEST(test_lambertian_metal_and_checker_texture);
    RUN_TEST(test_dielectric_snell_tir_and_schlick);
    RUN_TEST(test_diffuse_light_material);
    RUN_TEST(test_multithreaded_determinism_and_edge_dimensions);
    RUN_TEST(test_ppm_and_bmp_row_padding_and_bgr_layout);
    std::cout << "cpp-ray-tracer: " << g_tests_run << "/" << g_tests_run << " tests passed\n";
    return 0;
}
