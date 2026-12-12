// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_WE_H
#define MESHEDGE_WE_H

#include "MeshEdge.h"
#include <tuple>
#include <utility>

namespace MeshEdge_we {
    // build
    we_t build(const faces_t& Faces, const std::vector<glm::vec3>& Vs);
    we_t build(const faces_t& Faces, const std::vector<glm::vec3>& Vs,
               const std::vector<edge_name_t>& HardEdges);
    we_t build(faces_t& Faces, std::vector<glm::vec3>& Vs);
    we_t build(faces_t& Faces, std::vector<glm::vec3>& Vs, std::vector<edge_name_t>& HardEdges);
    we_t build(mat_t* Matrix, faces_t& Faces, std::vector<glm::vec3>& Vs, std::vector<edge_name_t>& HardEdges);      // Matrix == nullptr -> identity
    std::vector<numbered_edge_t> build_edges_only(faces_t& Faces);
    we_t build_rest(std::vector<numbered_edge_t>& Es, faces_t& Fs,
                    std::vector<glm::vec3>& Vs, std::vector<edge_name_t>& HardEdges);
    std::set<int> vpairs_to_edges(std::vector<edge_name_t>& HardEdges,
                                  std::vector<numbered_edge_t>& Es);

    std::pair<std::vector<raw_edge_t>, std::vector<bad_edge_t>> build_edges(faces_t& Faces);
    std::vector<std::pair<int, int>> pairs(std::vector<int>& Vs);
    edge_name_t edge_name(edge_name_t& E);
    std::vector<numbered_edge_t> number_edges(std::vector<raw_edge_t>& Es);
    faces_t fill_holes(std::vector<bad_edge_t>& Es, faces_t& Acc);
    std::tuple<std::map<int, int>, std::map<int, edge_t>, std::map<int, int>>
        build_tables(std::vector<numbered_edge_t>& Es);

    // ids
    std::pair<std::vector<int>, we_t> new_wrap_range(int Items, int Inc, we_t& We);
    int id(int N, std::vector<int>& Ids);
    std::vector<int> bump_id(std::vector<int>& Ids);
    std::pair<int, we_t> new_id(we_t& We);
    std::pair<std::vector<int>, we_t> new_ids(int N, const we_t& We);

    we_t invert_normals(we_t& We);

    // merge / renumber
    we_t merge(we_t& We0, we_t& We1);
    we_t merge(std::vector<we_t>& Wes);
    std::tuple<std::vector<we_t>, int, int> merge_renumber(std::vector<we_t>& Wes0);
    we_t renumber(we_t& We);
    we_t renumber(we_t& We, int Id);
    std::pair<we_t, rootset_t> renumber(we_t& We, int Id, rootset_t& RootSet0);
    std::pair<std::map<int, int>, int> make_map(const std::vector<int>& Keys, int Id0);
    std::pair<int, vtx_t> renum_vertex(int V0, const vtx_t& Rec0,
                                       const std::map<int, int>& Emap,
                                       const std::map<int, int>& Vmap);
    std::pair<int, edge_t> renum_edge(int Edge0, const edge_t& Rec0,
                                      const std::map<int, int>& Emap,
                                      const std::map<int, int>& Vmap,
                                      const std::map<int, int>& Fmap);
    std::pair<int, face_t> renum_face(int Face0, const face_t& Rec0,
                                      const std::map<int, int>& Emap,
                                      const std::map<int, int>& Fmap);
    int renum_hard_edge(int Edge0, const std::map<int, int>& Emap);

    std::vector<we_t> separate(const we_t& We);
    we_t transform_vs(mat_t& Matrix, we_t& We);
    std::vector<face_normals_t> normals(we_t& We);
    std::set<int> new_items(item_kind_t Kind, we_t& OldWe, we_t& NewWe);
};

#endif