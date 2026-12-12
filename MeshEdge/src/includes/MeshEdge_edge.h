// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_EDGE_H
#define MESHEDGE_EDGE_H

#include "MeshEdge.h"

#include <optional>
#include <string>

namespace MeshEdge_edge {
    st_t convert_selection(st_t& state);
    st_t select_more(st_t& state);
    st_t select_less(st_t& state);
    std::set<int> to_vertices(const std::set<int>& edges, const we_t& we);
    std::set<int> select_loop(std::set<int>& edges, we_t& we);
    st_t select_loop(st_t& state);

    std::pair<we_t, int> fast_cut(int edge, we_t& we);
    std::pair<we_t, int> fast_cut(int edge, const glm::vec3& position, we_t& we);
    st_t cut(int parts, st_t& state);
    st_t connect(st_t& state);
    st_t dissolve(st_t& state);
    st_t collapse(st_t& state);
    we_t dissolve_edges(const std::set<int>& edges, const we_t& source);
    we_t collapse_edge(int edge, const we_t& source);
    st_t loop_cut(st_t& state);
    st_t hardness(const std::string& hardness, st_t& state);
    std::set<int> hardness(int edge, const std::string& hardness,
                           std::set<int>& hard_edges);

    std::set<int> collect_faces(int face, std::set<int>& cut_edges, we_t& we);
    bool proper_division(std::set<int>& left, std::set<int>& right, we_t& we);
}

#endif // MESHEDGE_EDGE_H