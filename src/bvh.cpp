#include "raytracer.hpp"

#include <algorithm>
#include <stdexcept>

namespace rt {

bool Aabb::hit(const Ray& r, double t_min, double t_max) const {
    if (t_max <= t_min) {
        return false;
    }
    if (r.dir.length_squared() <= 1e-24) {
        return false;
    }
    for (int a = 0; a < 3; a++) {
        double dir_a = r.dir.axis(a);
        double orig_a = r.origin.axis(a);
        double min_a = min_pt.axis(a);
        double max_a = max_pt.axis(a);
        if (min_a > max_a) {
            return false;
        }
        if (std::fabs(dir_a) < 1e-12) {
            if (orig_a < min_a || orig_a > max_a) {
                return false;
            }
            continue;
        }
        double inv_d = 1.0 / dir_a;
        double t0 = (min_a - orig_a) * inv_d;
        double t1 = (max_a - orig_a) * inv_d;
        if (inv_d < 0.0) {
            std::swap(t0, t1);
        }
        t_min = t0 > t_min ? t0 : t_min;
        t_max = t1 < t_max ? t1 : t_max;
        if (t_max < t_min) {
            return false;
        }
    }
    return true;
}

Aabb Aabb::surrounding(const Aabb& a, const Aabb& b) {
    return {
        {std::fmin(a.min_pt.x, b.min_pt.x), std::fmin(a.min_pt.y, b.min_pt.y), std::fmin(a.min_pt.z, b.min_pt.z)},
        {std::fmax(a.max_pt.x, b.max_pt.x), std::fmax(a.max_pt.y, b.max_pt.y), std::fmax(a.max_pt.z, b.max_pt.z)},
    };
}

int Aabb::longest_axis() const {
    double dx = max_pt.x - min_pt.x;
    double dy = max_pt.y - min_pt.y;
    double dz = max_pt.z - min_pt.z;
    if (dx > dy && dx > dz) {
        return 0;
    }
    return (dy > dz) ? 1 : 2;
}

bool Sphere::hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const {
    double a = r.dir.length_squared();
    if (a <= 1e-24 || radius_ <= 0.0) {
        return false;
    }
    Vec3 oc = r.origin - center_;
    double half_b = oc.dot(r.dir);
    double c = oc.length_squared() - radius_ * radius_;
    double disc = half_b * half_b - a * c;
    if (disc < 0.0) {
        return false;
    }
    double sqrtd = std::sqrt(disc);
    double root = (-half_b - sqrtd) / a;
    if (root < t_min || root > t_max) {
        root = (-half_b + sqrtd) / a;
        if (root < t_min || root > t_max) {
            return false;
        }
    }
    rec.t = root;
    rec.p = r.at(root);
    Vec3 outward = (rec.p - center_) / radius_;
    rec.set_face_normal(r, outward);
    rec.u = 0.5 + std::atan2(-outward.z, outward.x) / (2.0 * 3.14159265358979323846);
    rec.v = std::acos(std::clamp(-outward.y, -1.0, 1.0)) / 3.14159265358979323846;
    rec.mat = mat_;
    return true;
}

bool Sphere::bounding_box(Aabb& out_box) const {
    Vec3 rvec{std::fabs(radius_), std::fabs(radius_), std::fabs(radius_)};
    out_box = {center_ - rvec, center_ + rvec};
    return true;
}

bool XzPlane::hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const {
    if (std::fabs(r.dir.y) < 1e-10) {
        return false;
    }
    double t = (y_ - r.origin.y) / r.dir.y;
    if (t < t_min || t > t_max) {
        return false;
    }
    double x = r.origin.x + t * r.dir.x;
    double z = r.origin.z + t * r.dir.z;
    if (x < x0_ || x > x1_ || z < z0_ || z > z1_) {
        return false;
    }
    double dx = x1_ - x0_;
    double dz = z1_ - z0_;
    rec.u = (dx > 1e-12) ? ((x - x0_) / dx) : 0.0;
    rec.v = (dz > 1e-12) ? ((z - z0_) / dz) : 0.0;
    rec.t = t;
    rec.p = r.at(t);
    rec.set_face_normal(r, {0.0, 1.0, 0.0});
    rec.mat = mat_;
    return true;
}

bool XzPlane::bounding_box(Aabb& out_box) const {
    out_box = {{x0_, y_ - 0.001, z0_}, {x1_, y_ + 0.001, z1_}};
    return true;
}

bool HittableList::hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const {
    HitRecord temp;
    bool hit_anything = false;
    double closest = t_max;
    for (const auto& obj : objects) {
        if (obj && obj->hit(r, t_min, closest, temp)) {
            hit_anything = true;
            closest = temp.t;
            rec = temp;
        }
    }
    return hit_anything;
}

bool HittableList::bounding_box(Aabb& out_box) const {
    if (objects.empty()) {
        return false;
    }
    Aabb temp;
    bool first = true;
    for (const auto& obj : objects) {
        if (!obj || !obj->bounding_box(temp)) {
            return false;
        }
        out_box = first ? temp : Aabb::surrounding(out_box, temp);
        first = false;
    }
    return true;
}

BvhNode::BvhNode(const std::vector<std::shared_ptr<Hittable>>& objs) {
    if (objs.empty()) {
        throw std::invalid_argument("BVH cannot be constructed from empty object list");
    }
    for (const auto& obj : objs) {
        Aabb tmp;
        if (!obj || !obj->bounding_box(tmp)) {
            throw std::invalid_argument("BVH requires non-null bounded primitives");
        }
    }
    auto copy = objs;
    *this = BvhNode(copy, 0, copy.size());
}

BvhNode::BvhNode(std::vector<std::shared_ptr<Hittable>>& objs, size_t start, size_t end) {
    Aabb span_box;
    bool first = true;
    for (size_t i = start; i < end; i++) {
        Aabb b;
        objs[i]->bounding_box(b);
        span_box = first ? b : Aabb::surrounding(span_box, b);
        first = false;
    }
    int axis = span_box.longest_axis();
    size_t span = end - start;

    if (span == 1U) {
        left_ = objs[start];
        right_ = nullptr;
        left_->bounding_box(box_);
        return;
    } else if (span == 2U) {
        Aabb ba, bb;
        objs[start]->bounding_box(ba);
        objs[start + 1U]->bounding_box(bb);
        if (ba.min_pt.axis(axis) < bb.min_pt.axis(axis)) {
            left_ = objs[start];
            right_ = objs[start + 1U];
        } else {
            left_ = objs[start + 1U];
            right_ = objs[start];
        }
    } else {
        std::sort(objs.begin() + static_cast<std::ptrdiff_t>(start),
                  objs.begin() + static_cast<std::ptrdiff_t>(end),
                  [axis](const auto& a, const auto& b) {
                      Aabb ba, bb;
                      a->bounding_box(ba);
                      b->bounding_box(bb);
                      return ba.min_pt.axis(axis) < bb.min_pt.axis(axis);
                  });
        size_t mid = start + span / 2U;
        left_ = std::shared_ptr<BvhNode>(new BvhNode(objs, start, mid));
        right_ = std::shared_ptr<BvhNode>(new BvhNode(objs, mid, end));
    }

    Aabb bl, br;
    left_->bounding_box(bl);
    right_->bounding_box(br);
    box_ = Aabb::surrounding(bl, br);
}

bool BvhNode::hit(const Ray& r, double t_min, double t_max, HitRecord& rec) const {
    if (!box_.hit(r, t_min, t_max)) {
        return false;
    }
    bool hit_left = left_ && left_->hit(r, t_min, t_max, rec);
    bool hit_right = right_ && right_->hit(r, t_min, hit_left ? rec.t : t_max, rec);
    return hit_left || hit_right;
}

}  // namespace rt
