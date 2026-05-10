//
// Created by Ivan on 23.10.25.
//
#pragma once

#include "options/camera_options.h"
#include "options/render_options.h"
#include "image.h"
#include "scene.h"
#include "geometry.h"
#include <iostream>

#ifndef SHAD_CPP0_RENDER_DEPTH_H
#define SHAD_CPP0_RENDER_DEPTH_H

constexpr double kEpsilon = std::numeric_limits<double>::epsilon();
constexpr double kLength = 1.0;

int RgbTransform(double x) {
    x = std::clamp(x, 0.0, 1.0);
    return static_cast<int>(x * 255.0);
}

struct IntersectObjectDepth {
    Intersection intersection;
    const Object* triangle = nullptr;
    const SphereObject* sphere = nullptr;
};

Ray GenerateRay(const CameraOptions& camera_options, int i, int j, const Vector& view,
                const Vector right, const Vector& up) {
    double width = camera_options.screen_width;
    double height = camera_options.screen_height;
    double image_aspect = width / height;
    double scale = std::tan(camera_options.fov * 0.5);

    double x = (2.0 * (i + 0.5) / width - 1.0) * image_aspect * scale;
    double y = (1.0 - 2.0 * (j + 0.5) / height) * scale;

    Vector point(x, y, kLength);
    // point.Normalize();
    Vector point_world = right * point[0] + up * point[1] + view * point[2];
    // point_world = point;
    point_world.Normalize();

    return Ray(camera_options.look_from, point_world);
}

std::optional<IntersectObjectDepth> FindObject(const Ray& ray, const Scene& scene) {
    double mn = std::numeric_limits<double>::max();
    std::optional<IntersectObjectDepth> result;

    for (const auto& obj : scene.GetObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.polygon);
        if (!cur_intersection || cur_intersection->GetDistance() <= kEpsilon) {
            continue;
        }

        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersectObjectDepth{*cur_intersection, &obj, nullptr};
        }
    }

    for (const auto& obj : scene.GetSphereObjects()) {
        auto cur_intersection = GetIntersection(ray, obj.sphere);
        if (!cur_intersection || cur_intersection->GetDistance() <= kEpsilon) {
            continue;
        }
        if (cur_intersection->GetDistance() < mn) {
            mn = cur_intersection->GetDistance();
            result = IntersectObjectDepth{*cur_intersection, nullptr, &obj};
        }
    }

    return result;
}

void RenderDepth(const Scene& scene, const CameraOptions& camera_options, const Vector& view,
                 const Vector& right, const Vector& up, Image& image) {
    // int cnt = 0;
    double pixel[1001][1001];

    double mx = -1.0;
    for (int i = 0; i < camera_options.screen_width; i++) {
        for (int j = 0; j < camera_options.screen_height; j++) {
            const Ray ray = GenerateRay(camera_options, i, j, view, right, up);
            const auto obj = FindObject(ray, scene);

            Vector color(1.0, 1.0, 1.0);
            if (obj) {
                for (int k = 0; k < 3; k++) {
                    color[k] = (*obj).intersection.GetDistance();
                    mx = std::max(mx, color[k]);
                }
                // cnt++;
            }

            // image.SetPixel(cur, j, i);
            pixel[i][j] = color[0];
        }
    }

    for (int i = 0; i < camera_options.screen_width; i++) {
        for (int j = 0; j < camera_options.screen_height; j++) {
            double d = pixel[i][j];
            if (mx != 0.0 && d != 1.0) {
                d /= mx;
            }
            RGB cur{RgbTransform(d), RgbTransform(d), RgbTransform(d)};
            image.SetPixel(cur, j, i);
        }
    }
}
#endif  // SHAD_CPP0_RENDER_DEPTH_H
