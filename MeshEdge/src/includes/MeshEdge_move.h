// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_MOVE_H
#define MESHEDGE_MOVE_H

#include "MeshEdge.h"

enum class move_type_t {
    axis,
    normal,
    free,
    intrude
};

enum class move_constraint_kind_t {
    none,
    view_dependent,
    range
};

struct move_constraint_t {
    move_constraint_kind_t kind = move_constraint_kind_t::none;
    double minimum = 0.0;
    double maximum = 0.0;
};

struct move_target_t {
    glm::vec3 vector = glm::vec3(0.0f);
    std::set<int> vertices;
};

struct shape_move_targets_t {
    int shape_id = 0;
    bool transform_shape = false;
    std::vector<move_target_t> targets;
};

struct move_setup_t {
    move_type_t type = move_type_t::axis;
    glm::vec3 axis = glm::vec3(0.0f);
    move_constraint_t constraint;
    std::vector<shape_move_targets_t> shapes;
};

namespace MeshEdge_move {
    move_setup_t setup(const std::string& type, const st_t& state);

    std::vector<move_target_t> vertices_to_vertices(
        const std::set<int>& vertices, const we_t& we, move_type_t type, const glm::vec3& axis);
    std::vector<move_target_t> edges_to_vertices(
        const std::set<int>& edges, const we_t& we, move_type_t type, const glm::vec3& axis);
    std::vector<move_target_t> faces_to_vertices(
        const std::set<int>& faces, const we_t& we, move_type_t type, const glm::vec3& axis);
};

#endif // MESHEDGE_MOVE_H
