#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

namespace rt {

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
    constexpr Vec3 operator*(double t) const { return {x * t, y * t, z * t}; }
    constexpr Vec3 operator/(double t) const { return {x / t, y / t, z / t}; }

    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    double length_squared() const { return dot(*this); }
    double length() const { return std::sqrt(length_squared()); }
    Vec3 normalized() const {
        double len = length();
        return (len > 1e-12) ? (*this / len) : Vec3{0.0, 1.0, 0.0};
    }
    bool near_zero() const {
        return std::fabs(x) < 1e-8 && std::fabs(y) < 1e-8 && std::fabs(z) < 1e-8;
    }
    double axis(int i) const { return (i == 0) ? x : (i == 1 ? y : z); }
};

inline Vec3 operator*(double t, const Vec3& v) { return v * t; }

struct Ray {
    Vec3 origin;
    Vec3 dir;
    Vec3 at(double t) const { return origin + t * dir; }
};

struct Aabb {
    Vec3 min_pt{1e30, 1e30, 1e30};
    Vec3 max_pt{-1e30, -1e30, -1e30};

    bool hit(const Ray& r, double t_min, double t_max) const;
    static Aabb surrounding(const Aabb& a, const Aabb& b);
    int longest_axis() const;
};

class Texture {
public:
    virtual ~Texture() = default;
    virtual Vec3 value(double u, double v, const Vec3& p) const = 0;
};

class SolidColor final : public Texture {
public:
    explicit SolidColor(Vec3 c) : color_(c) {}
    Vec3 value(double, double, const Vec3&) const override { return color_; }
private:
    Vec3 color_;
};

class CheckerTexture final : public Texture {
public:
    CheckerTexture(double scale, Vec3 even_col, Vec3 odd_col)
        : inv_scale_((std::fabs(scale) > 1e-12) ? (1.0 / scale) : 1.0),
          even_(even_col),
          odd_(odd_col) {}
    Vec3 value(double, double, const Vec3& p) const override;
private:
    double inv_scale_;
    Vec3 even_;
    Vec3 odd_;
};

class Material;

struct HitRecord {
    Vec3 p;
    Vec3 normal;
    double t{0.0};
    double u{0.0};
    double v{0.0};
    bool front_face{true};
    std::shared_ptr<Material> mat;

    void set_face_normal(const Ray& r, const Vec3& outward_normal) {
        front_face = r.dir.dot(outward_normal) < 0.0;
        normal = front_face ? outward_normal : -outward_normal;
    }
};

class Material {
public:
    virtual ~Material() = default;
    virtual bool scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                         Ray& scattered, std::mt19937_64& rng) const = 0;
    virtual Vec3 emitted(double, double, const Vec3&) const { return {0.0, 0.0, 0.0}; }
};

class Lambertian final : public Material {
public:
    explicit Lambertian(Vec3 albedo) : tex_(std::make_shared<SolidColor>(albedo)) {}
    explicit Lambertian(std::shared_ptr<Texture> tex) : tex_(std::move(tex)) {}
    bool scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                 Ray& scattered, std::mt19937_64& rng) const override;
private:
    std::shared_ptr<Texture> tex_;
};

class Metal final : public Material {
public:
    Metal(Vec3 albedo, double fuzz) : albedo_(albedo), fuzz_(std::clamp(fuzz, 0.0, 1.0)) {}
    bool scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                 Ray& scattered, std::mt19937_64& rng) const override;
private:
    Vec3 albedo_;
    double fuzz_;
};

class Dielectric final : public Material {
public:
    explicit Dielectric(double ir) : ir_(ir > 1e-6 ? ir : 1.0) {}
    bool scatter(const Ray& r_in, const HitRecord& rec, Vec3& attenuation,
                 Ray& scattered, std::mt19937_64& rng) const override;
    static double reflectance(double cosine, double ref_idx);
private:
    double ir_;
};

class DiffuseLight final : public Material {
public:
    explicit DiffuseLight(Vec3 emit_col) : emit_(emit_col) {}
    bool scatter(const Ray&, const HitRecord&, Vec3&, Ray&, std::mt19937_64&) const override {
        return false;
    }
    Vec3 emitted(double, double, const Vec3&) const override { return emit_; }
private:
    Vec3 emit_;
};

class Hittable {
public:
    virtual ~Hittable() = default;
    virtual bool hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const = 0;
    virtual bool bounding_box(Aabb& out_box) const = 0;
};

class Sphere final : public Hittable {
public:
    Sphere(Vec3 center, double radius, std::shared_ptr<Material> mat)
        : center_(center), radius_(radius), mat_(std::move(mat)) {}
    bool hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const override;
    bool bounding_box(Aabb& out_box) const override;
private:
    Vec3 center_;
    double radius_;
    std::shared_ptr<Material> mat_;
};

class XzPlane final : public Hittable {
public:
    XzPlane(double x0, double x1, double z0, double z1, double y, std::shared_ptr<Material> mat)
        : x0_(std::min(x0, x1)),
          x1_(std::max(x0, x1)),
          z0_(std::min(z0, z1)),
          z1_(std::max(z0, z1)),
          y_(y),
          mat_(std::move(mat)) {}
    bool hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const override;
    bool bounding_box(Aabb& out_box) const override;
private:
    double x0_, x1_, z0_, z1_, y_;
    std::shared_ptr<Material> mat_;
};

class HittableList final : public Hittable {
public:
    std::vector<std::shared_ptr<Hittable>> objects;
    void add(std::shared_ptr<Hittable> obj) { objects.push_back(std::move(obj)); }
    bool hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const override;
    bool bounding_box(Aabb& out_box) const override;
};

class BvhNode final : public Hittable {
public:
    explicit BvhNode(const std::vector<std::shared_ptr<Hittable>>& objs);
    bool hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const override;
    bool bounding_box(Aabb& out_box) const override { out_box = box_; return true; }
private:
    BvhNode(std::vector<std::shared_ptr<Hittable>>& objs, size_t start, size_t end);
    std::shared_ptr<Hittable> left_;
    std::shared_ptr<Hittable> right_;
    Aabb box_;
};

struct Camera {
    Vec3 origin;
    Vec3 lower_left;
    Vec3 horizontal;
    Vec3 vertical;

    Camera(Vec3 lookfrom, Vec3 lookat, Vec3 vup, double vfov_deg, double aspect);
    Ray get_ray(double s, double t) const;
};

struct RenderConfig {
    int width{160};
    int height{90};
    int samples_per_pixel{8};
    int max_depth{8};
    int num_threads{4};
    Vec3 background{0.55, 0.72, 0.92};
    uint64_t seed{0x9E3779B97F4A7C15ULL};
};

struct ImageBuffer {
    int width{0};
    int height{0};
    std::vector<uint8_t> rgb;

    std::vector<uint8_t> to_ppm_p6() const;
    std::vector<uint8_t> to_bmp() const;
};

ImageBuffer render_scene(const Hittable& world, const Camera& cam, const RenderConfig& cfg);
HittableList make_demo_scene();
Vec3 refract_vec(const Vec3& uv, const Vec3& n, double etai_over_etat);

}  // namespace rt
