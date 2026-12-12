// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_VERTEX_CMD_H
#define MESHEDGE_VERTEX_CMD_H

#include "MeshEdge.h"
#include "MeshEdge_move.h"

struct tighten_shape_setup_t {
    int shape_id = 0;
    std::vector<move_target_t> targets;
};

struct tighten_setup_t {
    std::vector<tighten_shape_setup_t> shapes;
};

struct bevel_target_t {
    int vertex_id = 0;
    glm::vec3 direction = glm::vec3(0.0f);
};

struct bevel_shape_setup_t {
    int shape_id = 0;
    std::vector<bevel_target_t> targets;
};

struct bevel_setup_t {
    double maximum_distance = 0.0;
    std::vector<bevel_shape_setup_t> shapes;
};

struct vertex_star_entry_t {
    int edge_id;
    int face_id;
    edge_t edge;
    int neighbor;
};

namespace MeshEdge_vertex_cmd {
    glm::vec3 normalize_or_zero(const glm::vec3& vector);
    glm::vec3 plane_normal(const glm::vec3& plane);
    we_t extrude_vertices(const std::set<int>& vertices, we_t& source);
    std::vector<vertex_star_entry_t> vertex_star(int vertex, const we_t& mesh);
    bool same_or_opposite(const glm::vec3& first, const glm::vec3& second);
    std::vector<int> incident_faces(int vertex, const we_t& mesh);
    we_t collapse_vertex(int vertex, const we_t& source, std::set<int>& selected_faces, const st_t& state, int shape_id);
    st_t flatten(const glm::vec3& plane_normal, const st_t& state);
    st_t extrude(const std::string& direction, const st_t& state);
    std::pair<st_t, bevel_setup_t> bevel_setup(const st_t& state);
    st_t apply_bevel_delta(const bevel_setup_t& setup, double delta,
                           const st_t& original_state);
    st_t collapse(const st_t& state);
    st_t connect(const st_t& state);
    st_t tighten(const st_t& state);

    tighten_setup_t tighten_setup(const st_t& state);
    st_t apply_tighten_delta(const tighten_setup_t& setup,
                             double delta,
                             const st_t& original_state);
    glm::vec3 normalized_cross(const glm::vec3& first, const glm::vec3& second);
};

#endif // MESHEDGE_VERTEX_CMD_H
