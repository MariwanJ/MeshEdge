// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

// ============================================================================
// Mesh cleaning utilities - Global functions (matching Erlang module-level functions)
// ============================================================================

#include "e3d.h"
#include <vector>
#include <string>
#include <map>
#include <set>
#include <algorithm>
#include <memory>

std::pair<int, int> normalized_edge(int first, int second) {
    return first < second ? std::make_pair(first, second)
        : std::make_pair(second, first);
}

std::vector<size_t> interior_bad_faces(const std::vector<e3d_face_t>& faces) {
    std::map<std::pair<int, int>, std::vector<std::pair<size_t, int>>> edge_faces;
    for (size_t face_id = 0; face_id < faces.size(); ++face_id) {
        const std::vector<int>& vertices = faces[face_id].vs;
        if (vertices.size() < 2) continue;
        for (size_t i = 0; i < vertices.size(); ++i) {
            const int first = vertices[i];
            const int second = vertices[(i + 1) % vertices.size()];
            const std::pair<int, int> edge = normalized_edge(first, second);
            const int direction = first < second ? 1 : -1;
            edge_faces[edge].push_back({ face_id, direction });
        }
    }

    std::set<size_t> bad;
    for (const auto& [edge, occurrences] : edge_faces) {
        (void)edge;
        if (occurrences.size() < 2) continue;
        int first_direction = occurrences.front().second;
        for (const auto& [face_id, direction] : occurrences) {
            if (direction == first_direction) bad.insert(face_id);
            else bad.insert(face_id);
        }
    }

    std::vector<size_t> result(bad.begin(), bad.end());
    return result;
}

std::vector<e3d_face_t> turn_normals(size_t face,
                                     const std::vector<size_t>& bad_faces,
                                     const std::vector<e3d_face_t>& faces,
                                     std::vector<e3d_face_t>& acc) {
    std::set<size_t> bad(bad_faces.begin(), bad_faces.end());
    acc.reserve(faces.size());
    for (size_t face_id = face; face_id < faces.size(); ++face_id) {
        e3d_face_t record = faces[face_id];
        if (bad.count(face_id)) std::reverse(record.vs.begin(), record.vs.end());
        acc.push_back(std::move(record));
    }
    return acc;
}

e3d_mesh_t* e3d__meshclean(e3d_mesh_t* Mesh) {
    // Clean mesh by fixing interior bad faces

    if (!Mesh) return nullptr;

    auto InteriorBad = interior_bad_faces(Mesh->fs);

    std::vector<e3d_face_t> acc;
    auto FsResult = turn_normals(0, InteriorBad, Mesh->fs, acc);
    std::vector<e3d_face_t> Fs = FsResult;

    e3d_mesh_t* Result = new e3d_mesh_t();
    Result->type = Mesh->type;
    Result->vs = Mesh->vs;
    Result->fs = Fs;
    Result->tx = Mesh->tx;
    Result->he = Mesh->he;

    return Result;
}