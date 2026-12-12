// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_ROTATE_H
#define MESHEDGE_ROTATE_H

#include "MeshEdge.h"

struct rotate_target_t {
    glm::vec3 center = glm::vec3(0.0f);
    glm::vec3 axis = glm::vec3(0.0f);
    std::vector<int> vertices;
};

struct rotate_shape_setup_t {
    int shape_id = 0;
    std::vector<rotate_target_t> targets;
};

struct rotate_setup_t {
    std::vector<rotate_shape_setup_t> shapes;
};

struct MeshEdge_rotate {
    face_loop_t ordered_face_loop(int face_id, const we_t& we);
    static  glm::vec3 normalized(const glm::vec3& vector, const char* message);
    static std::set<int> selected_vertices(const std::string& mode, const std::set<int>& selection, const we_t& we);
    static glm::vec3 rotation_axis(const std::string& type);
    static rotate_setup_t setup(const std::string& type, const st_t& state);
    static glm::vec3 rotate_point(const glm::vec3& point, const glm::vec3& center, const glm::vec3& axis, double angle_degrees);
    static st_t apply_delta(const rotate_setup_t& setup, double delta, const st_t& original_state);
    static st_t commit(const st_t& preview_state);
};

#endif // MESHEDGE_ROTATE_H
