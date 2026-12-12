// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_FACE_CMD_H
#define MESHEDGE_FACE_CMD_H

#include "MeshEdge.h"
#include "MeshEdge_extrude_face.h"

namespace MeshEdge_face_cmd {
    face_loop_t ordered_face_loop(int face_id, const we_t& we);
    std::vector<int> ordered_face_vertices(int face_id, const we_t& we);
    std::pair<we_t, std::map<int, int>> merge_for_bridge(const shape_t& shape_a, const shape_t& shape_b);
    std::vector<std::vector<int>> boundary_loops(const std::set<int>& faces, const we_t& we);
    std::vector<face_input_t> retained_faces(const std::set<int>& selected, const we_t& we);
    st_t extrude_selection(const st_t& state, bool by_region, const std::string& drag);
    std::pair<we_t, std::set<int>> dissolve_selected_faces(const std::set<int>& faces, const we_t& source);
    std::pair<we_t, std::set<int>> smooth_mesh(const std::set<int>& selected_faces, const we_t& source);
    st_t select_material(int material, const st_t& state);
    st_t set_material(int material, const st_t& state);
    st_t extrude(const std::string& type, const st_t& state);
    st_t extrude_region(const std::string& type, const st_t& state);
    st_t inset(const st_t& state);
    st_t collapse(const st_t& state);
    st_t extract_region(const std::string& type, const st_t& state);
    st_t dissolve(const st_t& state);
    st_t bridge(const st_t& state);
    st_t intrude(const st_t& state);
    st_t mirror(const st_t& state);
    st_t bevel_faces(const st_t& state);
    st_t smooth(const st_t& state);
    st_t flatten(const st_t& state, const glm::vec3& plane_normal = glm::vec3(0.0f));
    bool are_neighbors(int face_a, int face_b, const we_t& we);
};

#endif // MESHEDGE_FACE_CMD_H
