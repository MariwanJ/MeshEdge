// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_SCALE_H
#define MESHEDGE_SCALE_H

#include "MeshEdge_move.h"

#include <map>
#include <string>
#include <vector>

struct scale_shape_setup_t {
    int shape_id = 0;
    bool transform_shape = false;
    glm::vec3 center = glm::vec3(0.0f);
    glm::vec3 axis_mask = glm::vec3(1.0f);
    glm::vec3 base_scale = glm::vec3(1.0f);
    std::vector<move_target_t> targets;
};

struct scale_setup_t {
    std::string type;
    double minimum = -1.0;
    double maximum = 1.0e200;
    std::vector<scale_shape_setup_t> shapes;
};

using bevel_face_selection_t = std::map<int, std::map<int, std::set<int>>>;

namespace  MeshEdge_scale {
    scale_setup_t setup(const std::string& type, const st_t& state);
    scale_setup_t bevel_face(const bevel_face_selection_t& move_edges,
                             const st_t& state);
    scale_setup_t inset(const st_t& state);

    std::vector<move_target_t> scale_vertices(const std::string& type,
                                              const std::set<int>& vertices,
                                              const we_t& we);
    st_t apply_delta(const scale_setup_t& setup, double delta,
                     const st_t& original_state);
    st_t commit(const st_t& preview_state);
};

#endif // MESHEDGE_SCALE_H
