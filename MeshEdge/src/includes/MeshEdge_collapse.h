// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef MESHEDGE_COLLAPSE_H
#define MESHEDGE_COLLAPSE_H

#include "MeshEdge.h"
#include <string>
#include <vector>

 // Fold utility function for traversing edges connected to a vertex
 // Returns pair of (last_edge_id, accumulated_value)
template<typename Func>
std::pair<int, int> fold(Func func, int initial_acc, int target_vertex, const we_t& we);

namespace MeshEdge_collapse {
    // Main collapse command - collapses based on current selection mode
    st_t collapse(const st_t& state);

    template<typename Func>
    std::pair<int, int> fold(Func func, int initial_acc, int target_vertex, const we_t& we);

    // Collapse a single vertex into a face (removes vertex, creates new face)
    we_t collapse_vertex(int vertex_id, const we_t& mesh);

    // Collapse an edge by merging its two vertices
    we_t collapse_edge(int edge_id, const we_t& mesh);

    // Helper functions for internal operations
    std::pair<we_t, std::set<int>> collapse_faces(int shape_id, const std::set<int>& faces, const we_t& mesh);

    we_t collapse_face(int face_id, we_t& mesh);

    std::pair<we_t, std::set<int>> collapse_edges(int shape_id, const std::set<int>& edges, const we_t& mesh);

    we_t collapse_edge_internal(int edge_id, const we_t& mesh);

    bool is_waist(int va, int vb, const we_t& we);

    std::pair<we_t, std::set<int>> collapse_vertices(int shape_id, const std::set<int>& vertices, const we_t& mesh);

    we_t collapse_vertex_internal(int vertex_id, const we_t& mesh, std::set<int>& selection);

    // Delete degenerate faces (faces with only 2 edges)
    we_t delete_degenerate_face(int face_id, const we_t& mesh);

    // Get all edges incident to a vertex
    std::vector<int> get_vertex_edges(int vertex_id, const we_t& we);

    // Find closest vertices from a point
    int get_closest(const glm::vec3& pt, const std::vector<int>& vlist, const we_t& we);

    // Check if vertices are on the same plane
    bool get_on_same_plane(const std::vector<int>& ordered, const we_t& we);

    // Patch vertex references in edges when a vertex is removed
    std::pair<we_t, we_t> patch_vtx_refs(int old_v, int new_v, const we_t& we, std::pair<we_t, we_t>& acc);

    std::vector<int> get_face_vertices(int face_id, const we_t& we);

    std::vector<std::pair<int, int>> make_pairs(const std::vector<int>& ordered);

    // Compute center position of a set of vertices
    glm::vec3 compute_center(const std::set<int>& vertices, const we_t& we);
}

#endif // MESHEDGE_COLLAPSE_H