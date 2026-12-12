// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_FACE_H_INCLUDED
#define MESHEDGE_FACE_H_INCLUDED

#include "MeshEdge.h"

#include <functional>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace MeshEdge_face {
    struct face_iterator_t {
        int edge = 0;
        int face = 0;
    };

    struct face_step_t {
        int vertex = 0;
        int edge = 0;
        edge_t record;
        face_iterator_t next;
    };

    st_t convert_selection(const st_t& state);
    st_t select_more(const st_t& state);
    st_t select_less(const st_t& state);

    int other(int face, const edge_t& edge);
    size_t vertices(int face, const we_t& we);
    glm::vec3 normal(int face, const we_t& we);
    glm::vec3 face_normal(const std::vector<int>& vertices,
                          const std::map<int, vtx_t>& vertex_table);
    glm::vec3 face_normal(const std::vector<glm::vec3>& positions);
    bool good_normal(int face, const we_t& we);
    std::set<int> to_vertices(const std::set<int>& faces, const we_t& we);
    std::vector<int> surrounding_vertices(int face, const we_t& we);
    std::set<int> bordering_faces(const std::set<int>& faces, const we_t& we);
    std::vector<int> inner_edges(const std::set<int>& faces, const we_t& we);
    std::vector<int> outer_edges(const std::set<int>& faces, const we_t& we);

    face_iterator_t iterator(int face, const we_t& we);
    face_iterator_t skip_to_edge(int edge, face_iterator_t iterator, const we_t& we);
    face_iterator_t skip_to_cw(int vertex, face_iterator_t iterator, const we_t& we);
    face_iterator_t skip_to_ccw(int vertex, face_iterator_t iterator, const we_t& we);
    face_step_t next_cw(face_iterator_t iterator, const we_t& we);
    face_step_t next_ccw(face_iterator_t iterator, const we_t& we);

    std::set<int> faces(const std::set<int>& selected, const we_t& we);
    std::set<int> bordering(const std::set<int>& selected, const we_t& we);
    std::vector<int> inner_edges(const std::set<int>& selected, const we_t& we);
    std::vector<int> outer_edges(const std::set<int>& selected, const we_t& we);

    face_iterator_t start(int face, const we_t& we);
    face_iterator_t end(const we_t& we);
};

#endif // MESHEDGE_FACE_H_INCLUDED
