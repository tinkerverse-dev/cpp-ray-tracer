#include "raytracer.hpp"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <thread>

namespace rt {

namespace {

uint64_t splitmix64(uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

double rand01(std::mt19937_64& rng) {
    std::uniform_real_distribution<double> dist(0.0, 1.0);
    return dist(rng);
}

Vec3 random_unit_vector(std::mt19937_64& rng) {
    std::uniform_real_distribution<double> dist(-1.0, 1.0);
    while (true) {
        Vec3 p{dist(rng), dist(rng), dist(rng)};
        double len2 = p.length_squared();
        if (len2 > 1e-12 && len2 <= 1.0) {
            return p / std::sqrt(len2);
        }
    }
}

Vec3 reflect_vec(const Vec3& v, const Vec3& n) {
    return v - 2.0 * v.dot(n) * n;
}

Vec3 trace_ray(const Ray& r, const Vec3& bg, const Hittable& world, int depth, std::mt19937_64& rng) {
    if (depth <= 0) {
        return {0.0, 0.0, 0.0};
    }
    HitRecord rec;
    if (!world.hit(r, 0.001, 1e20, rec)) {
        double t = 0.5 * (r.dir.normalized().y + 1.0);
        return (1.0 - t) * Vec3{1.0, 1.0, 1.0} + t * bg;
    }

    if (!rec.mat) {
        return {0.0, 0.0, 0.0};
    }
    Vec3 emitted = rec.mat->emitted(rec.u, rec.v, rec.p);
    Ray scattered;
    Vec3 attenuation;
    if (!rec.mat->scatter(r, rec, attenuation, scattered, rng)) {
        return emitted;
    }
    return emitted + attenuation * trace_ray(scattered, bg, world, depth - 1, rng);
}

}  // namespace

Vec3 CheckerTexture::value(double, double, const Vec3& p) const {
    double sines = std::sin(inv_scale_ * p.x) * std::sin(inv_scale_ * p.y) * std::sin(inv_scale_ * p.z);
    return (sines < 0.0) ? odd_ : even_;
}

bool Lambertian::scatter(const Ray&, const HitRecord& rec, Vec3& attenuation,
                         Ray& scattered, std::mt19937_64& rng) const {
    Vec3 scatter_dir = rec.normal + random_unit_vector(rng);
    if (scatter_dir.near_zero()) {
        scatter_dir = rec.normal;
    }
    scattered = {rec.p, scatter_dir};
    attenuation = tex_ ? tex_->value(rec.u, rec.v, rec.p) : Vec3{1.0, 1.0, 1.0};
    return true;
}

bool Metal::scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                    Ray& scattered, std::mt19937_64& rng) const {
    Vec3 reflected = reflect_vec(r_in.dir.normalized(), rec.normal);
    Vec3 dir = (fuzz_ > 0.0) ? (reflected + fuzz_ * random_unit_vector(rng)) : reflected;
    scattered = {rec.p, dir};
    attenuation = albedo_;
    return scattered.dir.dot(rec.normal) > 0.0;
}

Vec3 refract_vec(const Vec3& uv, const Vec3& n, double etai_over_etat) {
    double cos_theta = std::fmin((-uv).dot(n), 1.0);
    Vec3 r_out_perp = etai_over_etat * (uv + cos_theta * n);
    Vec3 r_out_parallel = -std::sqrt(std::fabs(1.0 - r_out_perp.length_squared())) * n;
    return r_out_perp + r_out_parallel;
}

double Dielectric::reflectance(double cosine, double ref_idx) {
    double r0 = (1.0 - ref_idx) / (1.0 + ref_idx);
    r0 = r0 * r0;
    return r0 + (1.0 - r0) * std::pow(1.0 - cosine, 5.0);
}

bool Dielectric::scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                         Ray& scattered, std::mt19937_64& rng) const {
    attenuation = {1.0, 1.0, 1.0};
    double ratio = rec.front_face ? (1.0 / ir_) : ir_;
    Vec3 unit_dir = r_in.dir.normalized();
    double cos_theta = std::fmin((-unit_dir).dot(rec.normal), 1.0);
    double sin_theta = std::sqrt(std::max(0.0, 1.0 - cos_theta * cos_theta));

    bool cannot_refract = (ratio * sin_theta) > 1.0;
    Vec3 dir = (cannot_refract || reflectance(cos_theta, ratio) > rand01(rng))
                   ? reflect_vec(unit_dir, rec.normal)
                   : refract_vec(unit_dir, rec.normal, ratio);
    scattered = {rec.p, dir};
    return true;
}

Camera::Camera(Vec3 lookfrom, Vec3 lookat, Vec3 vup, double vfov_deg, double aspect) {
    constexpr double pi = 3.14159265358979323846;
    double theta = vfov_deg * pi / 180.0;
    double h = std::tan(theta / 2.0);
    double viewport_h = 2.0 * h;
    double viewport_w = aspect * viewport_h;

    Vec3 w = (lookfrom - lookat).normalized();
    Vec3 up_ref = vup;
    if (up_ref.cross(w).length_squared() <= 1e-12) {
        up_ref = (std::fabs(w.x) < 0.9) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 0.0, 1.0};
    }
    Vec3 u = up_ref.cross(w).normalized();
    Vec3 v = w.cross(u);

    origin = lookfrom;
    horizontal = viewport_w * u;
    vertical = viewport_h * v;
    lower_left = origin - horizontal / 2.0 - vertical / 2.0 - w;
}

Ray Camera::get_ray(double s, double t) const {
    return {origin, lower_left + s * horizontal + t * vertical - origin};
}

std::vector<uint8_t> ImageBuffer::to_ppm_p6() const {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const size_t expected_rgb = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    if (rgb.size() < expected_rgb) {
        return {};
    }
    char hdr[64];
    int hlen = std::snprintf(hdr, sizeof(hdr), "P6\n%d %d\n255\n", width, height);
    if (hlen <= 0 || static_cast<size_t>(hlen) >= sizeof(hdr)) {
        return {};
    }
    std::vector<uint8_t> out(static_cast<size_t>(hlen) + expected_rgb);
    std::copy(hdr, hdr + hlen, out.begin());
    std::copy_n(rgb.begin(), expected_rgb, out.begin() + hlen);
    return out;
}

std::vector<uint8_t> ImageBuffer::to_bmp() const {
    if (width <= 0 || height <= 0) {
        return {};
    }
    const size_t expected_rgb = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    if (rgb.size() < expected_rgb) {
        return {};
    }
    const int row_bytes = width * 3;
    const int pad = (4 - (row_bytes % 4)) % 4;
    const uint32_t img_bytes = static_cast<uint32_t>((row_bytes + pad) * height);
    const uint32_t file_bytes = 54U + img_bytes;

    std::vector<uint8_t> out(file_bytes, 0U);
    out[0] = 'B';
    out[1] = 'M';
    auto write_u32 = [&out](size_t off, uint32_t v) {
        out[off] = static_cast<uint8_t>(v & 0xFFU);
        out[off + 1U] = static_cast<uint8_t>((v >> 8) & 0xFFU);
        out[off + 2U] = static_cast<uint8_t>((v >> 16) & 0xFFU);
        out[off + 3U] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    };
    write_u32(2U, file_bytes);
    write_u32(10U, 54U);
    write_u32(14U, 40U);
    write_u32(18U, static_cast<uint32_t>(width));
    write_u32(22U, static_cast<uint32_t>(height));
    out[26] = 1U;
    out[28] = 24U;
    write_u32(34U, img_bytes);

    size_t pos = 54U;
    for (int y = height - 1; y >= 0; y--) {
        for (int x = 0; x < width; x++) {
            size_t idx = (static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x)) * 3U;
            out[pos++] = rgb[idx + 2U];
            out[pos++] = rgb[idx + 1U];
            out[pos++] = rgb[idx];
        }
        pos += static_cast<size_t>(pad);
    }
    return out;
}

ImageBuffer render_scene(const Hittable& world, const Camera& cam, const RenderConfig& cfg) {
    ImageBuffer img;
    if (cfg.width <= 0 || cfg.height <= 0 || cfg.samples_per_pixel <= 0) {
        return img;
    }
    img.width = cfg.width;
    img.height = cfg.height;
    img.rgb.resize(static_cast<size_t>(cfg.width) * static_cast<size_t>(cfg.height) * 3U, 0U);

    const double denom_w = static_cast<double>(std::max(1, cfg.width - 1));
    const double denom_h = static_cast<double>(std::max(1, cfg.height - 1));
    const double inv_spp = 1.0 / static_cast<double>(cfg.samples_per_pixel);

    std::atomic<int> next_row{0};
    int workers = std::max(1, std::min(cfg.num_threads, cfg.height));
    std::vector<std::thread> threads;
    threads.reserve(static_cast<size_t>(workers));

    for (int tid = 0; tid < workers; tid++) {
        threads.emplace_back([&]() {
            for (;;) {
                int j = next_row.fetch_add(1, std::memory_order_relaxed);
                if (j >= cfg.height) {
                    break;
                }
                std::mt19937_64 rng(splitmix64(cfg.seed ^ (static_cast<uint64_t>(j) * 0xD1B54A32D192ED03ULL)));
                int img_y = cfg.height - 1 - j;
                for (int i = 0; i < cfg.width; i++) {
                    Vec3 col{0.0, 0.0, 0.0};
                    for (int s = 0; s < cfg.samples_per_pixel; s++) {
                        double u = (cfg.width > 1) ? ((static_cast<double>(i) + rand01(rng)) / denom_w) : 0.5;
                        double v = (cfg.height > 1) ? ((static_cast<double>(j) + rand01(rng)) / denom_h) : 0.5;
                        Ray r = cam.get_ray(u, v);
                        col = col + trace_ray(r, cfg.background, world, cfg.max_depth, rng);
                    }
                    auto safe_gamma = [inv_spp](double c) {
                        double v = std::isfinite(c) ? (c * inv_spp) : 0.0;
                        return std::sqrt(std::clamp(v, 0.0, 0.999));
                    };
                    double r_c = safe_gamma(col.x);
                    double g_c = safe_gamma(col.y);
                    double b_c = safe_gamma(col.z);

                    size_t idx = (static_cast<size_t>(img_y) * static_cast<size_t>(cfg.width) + static_cast<size_t>(i)) * 3U;
                    img.rgb[idx] = static_cast<uint8_t>(256.0 * r_c);
                    img.rgb[idx + 1U] = static_cast<uint8_t>(256.0 * g_c);
                    img.rgb[idx + 2U] = static_cast<uint8_t>(256.0 * b_c);
                }
            }
        });
    }
    for (auto& th : threads) {
        th.join();
    }
    return img;
}

HittableList make_demo_scene() {
    HittableList world;
    auto checker = std::make_shared<CheckerTexture>(0.45, Vec3{0.2, 0.3, 0.1}, Vec3{0.9, 0.9, 0.9});
    world.add(std::make_shared<XzPlane>(-25.0, 25.0, -25.0, 25.0, -0.5, std::make_shared<Lambertian>(checker)));
    world.add(std::make_shared<Sphere>(Vec3{0.0, 0.0, -1.2}, 0.5, std::make_shared<Lambertian>(Vec3{0.7, 0.3, 0.2})));
    world.add(std::make_shared<Sphere>(Vec3{-1.1, 0.0, -1.0}, 0.5, std::make_shared<Dielectric>(1.5)));
    world.add(std::make_shared<Sphere>(Vec3{1.1, 0.0, -1.0}, 0.5, std::make_shared<Metal>(Vec3{0.8, 0.7, 0.4}, 0.15)));
    world.add(std::make_shared<Sphere>(Vec3{0.0, 2.2, -1.0}, 0.6, std::make_shared<DiffuseLight>(Vec3{2.5, 2.4, 2.2})));
    return world;
}

}  // namespace rt
