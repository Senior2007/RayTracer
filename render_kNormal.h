//
// Created by Ivan on 23.10.25.
//

#pragma once

#include "options/camera_options.h"
#include "options/render_options.h"
#include "image.h"
#include "scene.h"
#include "render_kNormal.h"
#include "geometry.h"
#include <iostream>

#ifndef SHAD_CPP0_RENDER_KNORMAL_H
#define SHAD_CPP0_RENDER_KNORMAL_H

// constexpr double kEps = std::numeric_limits<double>::epsilon();
constexpr double kFocalLength = 1.0;

int Gamma(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return static_cast<int>(x * 255.0);
}

struct IntersectObject {
    Intersection intersection;
    const Object* triangle = nullptr;
    const SphereObject* sphere = nullptr;
};

Ray GetRay(const CameraOptions& camera_options, int i, int j, const Vector& view,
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

std::optional<IntersectObject> FindNearestObject(const Ray& ray, const Scene& scene) {
    double mn = std::numeric_limits<double>::max();
    std::optional<IntersectObject> result;

    for (const auto& obj : scene.GetObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.polygon);
        if (!cur_intersection || cur_intersection->GetDistance() <= 1e-6) {
            continue;
        }

        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersectObject{*cur_intersection, &obj, nullptr};
        }
    }

    for (const auto& obj : scene.GetSphereObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.sphere);
        if (!cur_intersection || cur_intersection->GetDistance() <= 1e-6) {
            continue;
        }
        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersectObject{*cur_intersection, nullptr, &obj};
        }
    }

    return result;
}

Vector GetFinalNormal(const IntersectObject& obj, const Ray& ray) {
    Vector normal = obj.intersection.GetNormal();
    (void)ray;

    if (obj.triangle) {
        const auto& t = *obj.triangle;
        const Vector* n0 = t.GetNormal(0);
        const Vector* n1 = t.GetNormal(1);
        const Vector* n2 = t.GetNormal(2);

        if (n0 && n1 && n2 && Length(*n1) > 1e-6 && Length(*n2) > 1e-6 && Length(*n0) > 1e-6) {
            Vector bary_coord = GetBarycentricCoords(t.polygon, obj.intersection.GetPosition());
            normal = (*n0) * bary_coord[0] + (*n1) * bary_coord[1] + (*n2) * bary_coord[2];
            normal.Normalize();
        }
    }

    if (DotProduct(normal, ray.GetDirection()) > 0.0) {
        normal = -normal;
    }

    return normal;
}

void RenderNormal(const Scene& scene, const CameraOptions& camera_options, const Vector& view,
                  const Vector& right, const Vector& up, Image& image) {
    // int cnt = 0;
    for (int i = 0; i < camera_options.screen_width; i++) {
        for (int j = 0; j < camera_options.screen_height; j++) {
            const Ray ray = GetRay(camera_options, i, j, view, right, up);
            const auto obj = FindNearestObject(ray, scene);

            Vector color(0.0, 0.0, 0.0);
            if (obj) {
                Vector normal = GetFinalNormal(*obj, ray);
                for (int k = 0; k < 3; k++) {
                    color[k] = normal[k] * 0.5 + 0.5;
                }
                // cnt++;
            }

            RGB cur{Gamma(color[0]), Gamma(color[1]), Gamma(color[2])};
            image.SetPixel(cur, j, i);
        }
    }
}

#endif  // SHAD_CPP0_RENDER_KNORMAL_H
