//
// Created by Ivan on 19.12.25.
//
#pragma once

#include "options/camera_options.h"
#include "options/render_options.h"
#include "image.h"
#include "scene.h"
#include "render_kNormal.h"
#include "geometry.h"
#include <iostream>

#ifndef SHAD_CPP0_RENDER_FULL_H
#define SHAD_CPP0_RENDER_FULL_H

const double kEps = 1e-6;

struct IntersObject {
    Intersection intersection;
    const Object* triangle = nullptr;
    const SphereObject* sphere = nullptr;
    const Material* material = nullptr;
};

std::optional<IntersObject> TraceRay(const Ray& ray, const Scene& scene) {
    double mn = std::numeric_limits<double>::max();
    std::optional<IntersObject> result = std::nullopt;

    for (const auto& obj : scene.GetObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.polygon);

        if (!cur_intersection || cur_intersection->GetDistance() <= kEps) {
            continue;
        }

        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersObject{*cur_intersection, &obj, nullptr, obj.material};
        }
    }

    for (const auto& obj : scene.GetSphereObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.sphere);
        if (!cur_intersection || cur_intersection->GetDistance() <= kEps) {
            continue;
        }
        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersObject{*cur_intersection, nullptr, &obj, obj.material};
        }
    }

    return result;
}

Vector GetFullNormal(const IntersObject& obj) {
    Vector normal = obj.intersection.GetNormal();

    if (obj.triangle) {
        const auto& t = *obj.triangle;
        const Vector* n0 = t.GetNormal(0);
        const Vector* n1 = t.GetNormal(1);
        const Vector* n2 = t.GetNormal(2);

        if (n0 && n1 && n2 && Length(*n1) > kEps && Length(*n2) > kEps && Length(*n0) > kEps) {
            Vector bary_coord = GetBarycentricCoords(t.polygon, obj.intersection.GetPosition());
            normal = (*n0) * bary_coord[0] + (*n1) * bary_coord[1] + (*n2) * bary_coord[2];
            normal.Normalize();

            // std::cout << *n0 << " --- " << *n1 << " --- " << *n2 << '\n';
        }
    }

    return normal;
}

bool IsInShadow(const Vector& point, const Vector& to_light, double dist_to_light,
                const Scene& scene) {
    Vector shadow = point + to_light * kEps;
    Ray shadow_ray(shadow, to_light);
    auto obj = TraceRay(shadow_ray, scene);

    if (!obj) {
        return false;
    }

    if (obj->intersection.GetDistance() < dist_to_light) {
        return true;
    }

    return false;
}

Vector Phong(const Scene& scene, const IntersObject& obj, const Ray& ray) {
    Vector normal = GetFullNormal(obj);
    normal.Normalize();
    Vector point = obj.intersection.GetPosition();
    Vector dir = ray.GetDirection();
    dir.Normalize();

    Vector ka = obj.material->ambient_color;
    Vector kd = obj.material->diffuse_color;
    Vector ks = obj.material->specular_color;
    double ns = obj.material->specular_exponent;
    Vector ke = obj.material->intensity;

    Vector diffuse_sum(0.0, 0.0, 0.0);
    Vector specular_sum(0.0, 0.0, 0.0);

    for (const auto& light : scene.GetLights()) {
        Vector l = light.position - point;
        double distance = Length(l);
        l.Normalize();

        if (IsInShadow(point, l, distance, scene)) {
            continue;
        }

        diffuse_sum = diffuse_sum + light.intensity * std::max(0.0, DotProduct(l, normal));
        // std::cout << DotProduct(L, normal) << '\n';
        Vector vlr = Reflect(l, normal);
        specular_sum =
            specular_sum + light.intensity * pow(std::max(0.0, DotProduct(dir, vlr)), ns);

        // std::cout << light.intensity[0] << ' ' << light.intensity[1] << ' ' << light.intensity[2]
        // << '\n';
    }

    double al0 = obj.material->albedo[0];
    Vector color = (kd * diffuse_sum + ks * specular_sum) * al0 + ka + ke;
    // std::cout << diffuse_sum[0] << ' ' << diffuse_sum[1] << ' ' << diffuse_sum[2] << '\n';
    return color;
}

Vector RecursiveTraceRay(const Scene& scene, const Ray& ray, int depth, int max_depth) {
    if (depth == max_depth) {
        return Vector(0.0, 0.0, 0.0);
    }

    auto cur_object = TraceRay(ray, scene);
    if (!cur_object) {
        return Vector(0.0, 0.0, 0.0);
    }
    // std::cout << "HEREEEEE\n";
    IntersObject obj = *cur_object;

    bool inside = false;
    Vector normal = GetFullNormal(obj);
    Vector point = obj.intersection.GetPosition();
    Vector color = Phong(scene, obj, ray);

    // std::cout << color[0] << ' ' << color[1] << ' ' << color[2] << '\n';

    // double al0 = obj.material->albedo[0];
    double al1 = obj.material->albedo[1];
    double al2 = obj.material->albedo[2];

    if (obj.sphere) {
        double dn = DotProduct(ray.GetDirection(), normal);
        inside = (dn >= 0.0);
        if (inside) {

            al1 = 0.0;
            al2 = 1.0;
        }
    }

    if (al1 > kEps) {
        Vector reflect_dir = Reflect(ray.GetDirection(), normal);
        reflect_dir.Normalize();
        Ray reflect_ray(point + reflect_dir * kEps, reflect_dir);
        Vector reflect_color = RecursiveTraceRay(scene, reflect_ray, depth + 1, max_depth);
        color = color + reflect_color * al1;
        // std::cout << reflect_color << "   " << al1 << '\n';
    }

    if (al2 > kEps) {
        double n1 = inside ? obj.material->refraction_index : 1.0;
        double n2 = inside ? 1.0 : obj.material->refraction_index;
        double eta = n1 / n2;

        if (inside) {
            normal = -normal;
        }

        auto refract = Refract(ray.GetDirection(), normal, eta);
        if (refract) {
            Vector refract_dir = *refract;
            refract_dir.Normalize();
            Vector origin = point + refract_dir * kEps;

            Ray refract_ray(origin, refract_dir);
            Vector refract_color = RecursiveTraceRay(scene, refract_ray, depth + 1, max_depth);
            color = color + refract_color * al2;
        }
    }

    return color;
}

void VGamma(Vector& a) {
    double st = 1.0 / 2.2;
    a[0] = pow(std::clamp(a[0], 0.0, 1.0), st);
    a[1] = pow(std::clamp(a[1], 0.0, 1.0), st);
    a[2] = pow(std::clamp(a[2], 0.0, 1.0), st);
}

void ToneMapping(Vector& a, double c) {
    for (int i = 0; i < 3; i++) {
        a[i] = (a[i] * (1.0 + a[i] / (c * c))) / (1 + a[i]);
    }
}

Ray GenerateRay2(const CameraOptions& camera_options, int i, int j, const Vector& view,
                 const Vector right, const Vector& up) {
    double width = camera_options.screen_width;
    double height = camera_options.screen_height;
    double image_aspect = width / height;
    double scale = std::tan(camera_options.fov * 0.5);

    double x = (2.0 * (i + 0.5) / width - 1.0) * image_aspect * scale;
    double y = (1.0 - 2.0 * (j + 0.5) / height) * scale;

    Vector point(x, y, kFocalLength);
    // point.Normalize();
    Vector point_world = right * point[0] + up * point[1] + view * point[2];
    // point_world = point;
    point_world.Normalize();

    return Ray(camera_options.look_from, point_world);
}

int RgbTransform2(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return static_cast<int>(x * 255.0);
}

void RenderFull(const Scene& scene, const CameraOptions& camera_options, const Vector& view,
                const Vector& right, const Vector& up, int depth, Image& image) {
    std::vector<Vector> buffer(camera_options.screen_width * camera_options.screen_height);
    double c = 0.0;

    for (int i = 0; i < camera_options.screen_width; i++) {
        for (int j = 0; j < camera_options.screen_height; j++) {
            Ray ray = GenerateRay2(camera_options, i, j, view, right, up);
            Vector col = RecursiveTraceRay(scene, ray, 0, depth);
            buffer[j * camera_options.screen_width + i] = col;

            c = std::max(c, std::max({col[0], col[1], col[2]}));

            // if (std::max({col[0], col[1], col[2]}) < kEps) {
            //     std::cout << i << ' ' << j << '\n';
            // }
        }
    }

    if (c < kEps) {
        return;
    }

    for (int i = 0; i < camera_options.screen_width; i++) {
        for (int j = 0; j < camera_options.screen_height; j++) {
            Vector vin = buffer[j * camera_options.screen_width + i];
            ToneMapping(vin, c);
            VGamma(vin);
            RGB cur{RgbTransform2(vin[0]), RgbTransform2(vin[1]), RgbTransform2(vin[2])};

            image.SetPixel(cur, j, i);
        }
    }
}

#endif  // SHAD_CPP0_RENDER_FULL_H
