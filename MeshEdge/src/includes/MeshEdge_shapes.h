// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_SHAPES_H
#define MESHEDGE_SHAPES_H

#include "MeshEdge.h"
#include <string>
#include <vector>

struct MeshEdge_shapes {
    static st_t build_shape(const std::string& prefix,
                            const std::vector<std::vector<int>>& face_indices,
                            const std::vector<glm::vec3>& vertices,
                            const st_t& state);

    static st_t tetrahedron(const st_t& state);
    static st_t octahedron(const st_t& state);
    static st_t dodecahedron(const st_t& state);
    static st_t icosahedron(const st_t& state);
    static st_t cube(const st_t& state);
    static st_t cylinder(const st_t& state, int sections = 16);
    static st_t cone(const st_t& state, int sections = 16);
    static st_t sphere(const st_t& state, int sections = 16, int slices = 8);
    static st_t torus(const st_t& state, int sections = 16, int slices = 8);
    static st_t grid(const st_t& state, int size = 10);

    static std::vector<std::vector<int>> cylinder_faces(int sections);
    static std::vector<glm::vec3> cylinder_vertices(int sections);
    static std::vector<std::vector<int>> cone_faces(int sections);
    static std::vector<glm::vec3> cone_vertices(int sections);
    static std::vector<std::vector<int>> sphere_faces(int sections, int slices);
    static std::vector<glm::vec3> sphere_vertices(int sections, int slices);
    static std::vector<std::vector<int>> torus_faces(int sections, int slices);
    static std::vector<glm::vec3> torus_vertices(int sections, int slices);
    static std::vector<std::vector<int>> grid_faces(int size);
    static std::vector<glm::vec3> grid_vertices(int size);
    static std::vector<glm::vec3> circle(int sections, float y, float radius = 1.0f);

    static we_t build_cylinder(int sections);
    static we_t build_cone(int sections);
    static we_t build_sphere(int sections, int slices);
    static we_t build_torus(int sections, int slices);
    static we_t build_grid(int size);
};

#endif // MESHEDGE_SHAPES_H
