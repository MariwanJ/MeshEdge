// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_VIEW_H
#define MESHEDGE_VIEW_H

#include "MeshEdge.h"
#include <SDL.h>

enum class view_axis_t {
    x,
    y,
    z,
    negative_x,
    negative_y,
    negative_z
};

struct MeshEdge_view {
    static st_t default_view(const st_t& state);
    static glm::mat4 projection(const st_t& state, int width, int height);
    static glm::mat4 perspective(const st_t& state, int width, int height);
    static glm::mat4 model_transformations(const st_t& state, int width, int height);
    static st_t aim(const st_t& state);
    static st_t along(view_axis_t axis, const st_t& state);
    static st_t align_to_selection(const st_t& state);
    static st_t align_to_selection(const glm::vec3& normal, const st_t& state);
    static float arccos(float value);
    static float arcsin(float value);
    static float to_degrees(float angle);

    // Event handlers
    static st_t handle_key_event(const st_t& state, const SDL_KeyboardEvent& event);
    static st_t handle_mouse_button_down(const st_t& state, const SDL_MouseButtonEvent& event);
    static st_t handle_mouse_motion(const st_t& state, const SDL_MouseMotionEvent& event);
};

#endif // MESHEDGE_VIEW_H