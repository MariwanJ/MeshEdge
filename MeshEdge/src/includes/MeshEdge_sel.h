// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_SEL_H
#define MESHEDGE_SEL_H

#include "MeshEdge.h"

struct MeshEdge_sel {
    static st_t convert_selection(const std::string& type, const st_t& state);
    static st_t select_all(const st_t& state, const std::string& mode);
    static st_t select_more(const st_t& state);
    static st_t select_less(const st_t& state);
    static st_t select_hard_edges(const st_t& state);
    static st_t select_vertices_with(int edge_count, const st_t& state);
    static st_t select_faces_with(int vertex_count, const st_t& state);
    static st_t select_similar(const st_t& state);
    static st_t select_random(int percentage, const st_t& state);
    static st_t save_selection(const st_t& state);
    static st_t load_selection(const st_t& state);
    static st_t exchange_selection(const st_t& state);
    static st_t combine_saved_selection(const std::string& operation,
                                        const st_t& state);
    static std::vector<glm::vec3> centers(const st_t& state);
    static std::vector<std::vector<int>> find_face_regions(
        const std::set<int>& faces, const we_t& we);
    static std::vector<std::vector<int>> find_face_regions(const we_t& we);
    static bool is_member(int face, const we_t& we);
};

#endif // MESHEDGE_SEL_H
