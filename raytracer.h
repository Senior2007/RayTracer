#pragma once

#include "options/camera_options.h"
#include "options/render_options.h"
#include "image.h"
#include "scene.h"
#include "render_kNormal.h"
#include "render_depth.h"
#include "render_full.h"
#include <filesystem>

void CameraBasis(const CameraOptions& camera_options, Vector& view, Vector& up, Vector& right) {
    view = camera_options.look_to - camera_options.look_from;
    view.Normalize();
    if (std::fabs(DotProduct(view, {0.0, 1.0, 0.0})) > 0.999) {
        if (view[1] > 0.0) {
            right = CrossProduct(view, {0.0, 0.0, 1.0});
        } else {
            right = CrossProduct(view, {0.0, 0.0, -1.0});
        }
    } else {
        right = CrossProduct(view, {0.0, 1.0, 0.0});
    }

    right.Normalize();
    up = CrossProduct(right, view);
    up.Normalize();
}

Image Render(const std::filesystem::path& path, const CameraOptions& camera_options,
             const RenderOptions& render_options) {
    const Scene scene = ReadScene(path);
    Vector view, right, up;
    CameraBasis(camera_options, view, up, right);
    Image image(camera_options.screen_width, camera_options.screen_height);

    if (render_options.mode == RenderMode::kNormal) {
        RenderNormal(scene, camera_options, view, right, up, image);
    }

    if (render_options.mode == RenderMode::kDepth) {
        RenderDepth(scene, camera_options, view, right, up, image);
    }

    if (render_options.mode == RenderMode::kFull) {
        RenderFull(scene, camera_options, view, right, up, render_options.depth, image);
    }

    // image.Write("/Users/senior/Desktop/Ivan.png");
    return image;
}
