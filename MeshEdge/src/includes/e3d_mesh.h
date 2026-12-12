// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_MESH_H_INCLUDED
#define E3D_MESH_H_INCLUDED

#include "e3d.h"
#include <vector>

using Corner = std::pair<const e3d_face_t*, size_t>;

namespace e3d_mesh {
    e3d_face_t make_face(const e3d_face_t& base, const std::vector<Corner>& corners, int vis);
    std::vector<std::array<size_t, 3>> ear_clip(const e3d_mesh_t* M, const e3d_face_t& F);
    e3d_mesh_t* clean(e3d_mesh_t* Mesh);
    std::vector<e3d_face_t> triangulate(e3d_mesh_t* Mesh);
    std::vector<e3d_face_t> make_quads(e3d_mesh_t* Mesh);
    std::vector<glm::vec3> vertex_normals(e3d_mesh_t* Mesh);
    glm::vec3 pos(const e3d_mesh_t* M, int i);
    glm::vec3 sub(const glm::vec3& a, const glm::vec3& b);
    glm::vec3 cross(const glm::vec3& a, const glm::vec3& b);
    float dot(const glm::vec3& a, const glm::vec3& b);
    float length(const glm::vec3& a);
    glm::vec3 newell(const std::vector<glm::vec3>& P);
    bool valid_face(const e3d_mesh_t* M, const e3d_face_t& F);
};

#endif // E3D_MESH_H_INCLUDED