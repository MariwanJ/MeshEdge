// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_shapes.h"
#include "MeshEdge_we.h"

#include <cmath>
#include <stdexcept>
#include <utility>

constexpr float pi = 3.14159265358979323846f;

void require_sections(int sections) {
    if (sections < 3) {
        throw std::invalid_argument("primitive requires at least 3 sections");
    }
}

void require_sphere_dimensions(int sections, int slices) {
    require_sections(sections);
    if (slices < 3) {
        throw std::invalid_argument("sphere requires at least 3 slices");
    }
}

void require_torus_dimensions(int sections, int slices) {
    require_sections(sections);
    if (slices < 2) {
        throw std::invalid_argument("torus requires at least 2 slices");
    }
}

faces_t make_faces(const std::vector<std::vector<int>>& face_indices) {
    faces_t faces;
    faces.reserve(face_indices.size());
    for (const auto& indices : face_indices) {
        faces.emplace_back(MAT_DEFAULT, indices);
    }
    return faces;
}

st_t MeshEdge_shapes::build_shape(const std::string& prefix,
                               const std::vector<std::vector<int>>& face_indices,
                               const std::vector<glm::vec3>& vertices,
                               const st_t& state) {
    we_t mesh = MeshEdge_we::build(make_faces(face_indices), vertices);
    if (state.shapes.find(state.onext) != state.shapes.end() ||
        state.hidden.find(state.onext) != state.hidden.end()) {
        throw std::logic_error("next shape id is already in use");
    }

    st_t updated = state;
    shape_t shape;
    shape.id = updated.onext;
    shape.name = prefix + std::to_string(shape.id);
    shape.sh = std::move(mesh);
    updated.shapes.emplace(shape.id, std::move(shape));
    ++updated.onext;
    return updated;
}

st_t MeshEdge_shapes::tetrahedron(const st_t& state) {
    const std::vector<std::vector<int>> faces = {
        { 2, 1, 0 },{ 1, 2, 3 },{ 1, 3, 0 },{ 3, 2, 0 }
    };
    const std::vector<glm::vec3> vertices = {
        { 0.0f, 2.0f, 0.0f },
        { 0.0f, -0.33333f * 2.0f, 0.942809f * 2.0f },
        { -0.816497f * 2.0f, -0.333333f * 2.0f, -0.471405f * 2.0f },
        { 0.816497f * 2.0f, -0.333333f * 2.0f, -0.471405f * 2.0f }
    };
    return build_shape("tetrahedron", faces, vertices, state);
}

st_t MeshEdge_shapes::octahedron(const st_t& state) {
    const std::vector<std::vector<int>> faces = {
        { 2, 4, 0 },{ 4, 2, 1 },{ 4, 3, 0 },{ 3, 4, 1 },
        { 5, 2, 0 },{ 2, 5, 1 },{ 3, 5, 0 },{ 5, 3, 1 }
    };
    const std::vector<glm::vec3> vertices = {
        { 2.0f, 0.0f, 0.0f },{ -2.0f, 0.0f, 0.0f },
        { 0.0f, 2.0f, 0.0f },{ 0.0f, -2.0f, 0.0f },
        { 0.0f, 0.0f, 2.0f },{ 0.0f, 0.0f, -2.0f }
    };
    return build_shape("octahedron", faces, vertices, state);
}

st_t MeshEdge_shapes::dodecahedron(const st_t& state) {
    const float root5 = std::sqrt(5.0f);
    const float alpha = std::sqrt(2.0f / (3.0f + root5));
    const float beta = 1.0f + std::sqrt(6.0f / (3.0f + root5) - 2.0f + 2.0f * alpha);
    const std::vector<std::vector<int>> faces = {
        { 0,1,9,16,5 },{ 1,0,3,18,7 },{ 1,7,11,10,9 },{ 11,7,18,19,6 },
        { 8,17,16,9,10 },{ 2,14,15,6,19 },{ 2,13,12,4,14 },{ 2,19,18,3,13 },
        { 3,0,5,12,13 },{ 6,15,8,10,11 },{ 4,17,8,15,14 },{ 4,12,5,16,17 }
    };
    const std::vector<glm::vec3> vertices = {
        { -alpha, 0.0f, beta },{ alpha, 0.0f, beta },
        { -1.0f, -1.0f, -1.0f },{ -1.0f, -1.0f, 1.0f },
        { -1.0f, 1.0f, -1.0f },{ -1.0f, 1.0f, 1.0f },
        { 1.0f, -1.0f, -1.0f },{ 1.0f, -1.0f, 1.0f },
        { 1.0f, 1.0f, -1.0f },{ 1.0f, 1.0f, 1.0f },
        { beta, alpha, 0.0f },{ beta, -alpha, 0.0f },
        { -beta, alpha, 0.0f },{ -beta, -alpha, 0.0f },
        { -alpha, 0.0f, -beta },{ alpha, 0.0f, -beta },
        { 0.0f, beta, alpha },{ 0.0f, beta, -alpha },
        { 0.0f, -beta, alpha },{ 0.0f, -beta, -alpha }
    };
    return build_shape("dodecahedron", faces, vertices, state);
}

st_t MeshEdge_shapes::icosahedron(const st_t& state) {
    constexpr float x = 1.05146f;
    constexpr float z = 1.70130f;
    const std::vector<std::vector<int>> faces = {
        { 1,4,0 },{ 4,9,0 },{ 4,5,9 },{ 8,5,4 },{ 1,8,4 },{ 1,10,8 },
        { 10,3,8 },{ 8,3,5 },{ 3,2,5 },{ 3,7,2 },{ 3,10,7 },{ 10,6,7 },
        { 6,11,7 },{ 6,0,11 },{ 6,1,0 },{ 10,1,6 },{ 11,0,9 },
        { 2,11,9 },{ 5,2,9 },{ 11,2,7 }
    };
    const std::vector<glm::vec3> vertices = {
        { -x, 0.0f, z },{ x, 0.0f, z },{ -x, 0.0f, -z },{ x, 0.0f, -z },
        { 0.0f, z, x },{ 0.0f, z, -x },{ 0.0f, -z, x },{ 0.0f, -z, -x },
        { z, x, 0.0f },{ -z, x, 0.0f },{ z, -x, 0.0f },{ -z, -x, 0.0f }
    };
    return build_shape("icosahedron", faces, vertices, state);
}

st_t MeshEdge_shapes::cube(const st_t& state) {
    const std::vector<std::vector<int>> faces = {
        { 0,3,2,1 },{ 2,3,7,6 },{ 0,4,7,3 },
        { 1,2,6,5 },{ 4,5,6,7 },{ 0,1,5,4 }
    };
    const std::vector<glm::vec3> vertices = {
        { -1.0f, -1.0f, 1.0f },{ -1.0f, 1.0f, 1.0f },
        { 1.0f, 1.0f, 1.0f },{ 1.0f, -1.0f, 1.0f },
        { -1.0f, -1.0f, -1.0f },{ -1.0f, 1.0f, -1.0f },
        { 1.0f, 1.0f, -1.0f },{ 1.0f, -1.0f, -1.0f }
    };
    return build_shape("cube", faces, vertices, state);
}

st_t MeshEdge_shapes::cylinder(const st_t& state, int sections) {
    return build_shape("cylinder", cylinder_faces(sections), cylinder_vertices(sections), state);
}

std::vector<std::vector<int>> MeshEdge_shapes::cylinder_faces(int sections) {
    require_sections(sections);
    std::vector<int> upper;
    std::vector<int> lower;
    upper.reserve(sections);
    lower.reserve(sections);
    for (int i = sections - 1; i >= 0; --i) {
        upper.push_back(i);
    }
    for (int i = sections; i < 2 * sections; ++i) {
        lower.push_back(i);
    }

    std::vector<std::vector<int>> faces = { upper, lower };
    for (int i = sections - 1; i >= 0; --i) {
        const int next = (i + 1) % sections;
        faces.push_back({ i, next, sections + next, sections + i });
    }
    return faces;
}

std::vector<glm::vec3> MeshEdge_shapes::cylinder_vertices(int sections) {
    require_sections(sections);
    std::vector<glm::vec3> vertices = circle(sections, 1.0f);
    const std::vector<glm::vec3> lower = circle(sections, -1.0f);
    vertices.insert(vertices.end(), lower.begin(), lower.end());
    return vertices;
}

st_t MeshEdge_shapes::cone(const st_t& state, int sections) {
    return build_shape("cone", cone_faces(sections), cone_vertices(sections), state);
}

std::vector<std::vector<int>> MeshEdge_shapes::cone_faces(int sections) {
    require_sections(sections);
    std::vector<int> base;
    base.reserve(sections);
    for (int i = 0; i < sections; ++i) {
        base.push_back(i);
    }

    std::vector<std::vector<int>> faces = { base };
    for (int i = 0; i < sections; ++i) {
        faces.push_back({ sections, (i + 1) % sections, i });
    }
    return faces;
}

std::vector<glm::vec3> MeshEdge_shapes::cone_vertices(int sections) {
    require_sections(sections);
    std::vector<glm::vec3> vertices = circle(sections, -1.0f);
    vertices.emplace_back(0.0f, 1.0f, 0.0f);
    return vertices;
}

st_t MeshEdge_shapes::sphere(const st_t& state, int sections, int slices) {
    return build_shape("sphere", sphere_faces(sections, slices),
                       sphere_vertices(sections, slices), state);
}

std::vector<std::vector<int>> MeshEdge_shapes::sphere_faces(int sections, int slices) {
    require_sphere_dimensions(sections, slices);
    const int top = (slices - 1) * sections;
    const int bottom = top + 1;
    std::vector<std::vector<int>> faces;
    faces.reserve(sections * slices);

    for (int i = 0; i < sections; ++i) {
        faces.push_back({ top, (i + 1) % sections, i });
    }
    for (int i = 0; i < sections; ++i) {
        faces.push_back({ bottom, top - sections + i,
                          top - sections + (i + 1) % sections });
    }
    for (int j = 0; j <= slices - 3; ++j) {
        for (int i = 0; i < sections; ++i) {
            faces.push_back({
                (i + 1) % sections + j * sections,
                (i + 1) % sections + (j + 1) * sections,
                i + (j + 1) * sections,
                i + j * sections
                            });
        }
    }
    return faces;
}

std::vector<glm::vec3> MeshEdge_shapes::sphere_vertices(int sections, int slices) {
    require_sphere_dimensions(sections, slices);
    std::vector<glm::vec3> vertices;
    vertices.reserve((slices - 1) * sections + 2);
    const float delta = pi / static_cast<float>(slices);
    for (int i = 1; i < slices; ++i) {
        const float y = std::cos(static_cast<float>(i) * delta);
        const float radius = std::sin(static_cast<float>(i) * delta);
        const std::vector<glm::vec3> ring = circle(sections, y, radius);
        vertices.insert(vertices.end(), ring.begin(), ring.end());
    }
    vertices.emplace_back(0.0f, 1.0f, 0.0f);
    vertices.emplace_back(0.0f, -1.0f, 0.0f);
    return vertices;
}

st_t MeshEdge_shapes::torus(const st_t& state, int sections, int slices) {
    return build_shape("torus", torus_faces(sections, slices),
                       torus_vertices(sections, slices), state);
}

std::vector<std::vector<int>> MeshEdge_shapes::torus_faces(int sections, int slices) {
    require_torus_dimensions(sections, slices);
    const int rings = slices * 2;
    std::vector<std::vector<int>> faces;
    faces.reserve(sections * rings);
    for (int j = 0; j < rings; ++j) {
        for (int i = 0; i < sections; ++i) {
            faces.push_back({
                (i + 1) % sections + j * sections,
                i + j * sections,
                i + ((j + 1) % rings) * sections,
                (i + 1) % sections + ((j + 1) % rings) * sections
                            });
        }
    }
    return faces;
}

std::vector<glm::vec3> MeshEdge_shapes::torus_vertices(int sections, int slices) {
    require_torus_dimensions(sections, slices);
    const int rings = slices * 2;
    const float delta = 2.0f * pi / static_cast<float>(rings);
    std::vector<glm::vec3> vertices;
    vertices.reserve(sections * rings);
    for (int i = 0; i < rings; ++i) {
        const float angle = static_cast<float>(i) * delta;
        const float y = 0.25f * std::sin(angle);
        const float radius = 0.75f + 0.25f * std::cos(angle);
        const std::vector<glm::vec3> ring = circle(sections, y, radius);
        vertices.insert(vertices.end(), ring.begin(), ring.end());
    }
    return vertices;
}

st_t MeshEdge_shapes::grid(const st_t& state, int size) {
    return build_shape("grid", grid_faces(size), grid_vertices(size), state);
}

std::vector<glm::vec3> MeshEdge_shapes::grid_vertices(int size) {
    if (size < 2) {
        throw std::invalid_argument("grid size must be at least 2");
    }
    const float half_spacing = 0.25f;
    const float height = 0.1f;
    std::vector<glm::vec3> vertices;
    const int row_size = size + 1;
    vertices.reserve(row_size * row_size + 4);

    for (int j = -size; j <= size; j += 2) {
        for (int i = -size; i <= size; i += 2) {
            vertices.emplace_back(i * half_spacing, height, j * half_spacing);
        }
    }
    for (const int j : { -size, size }) {
        for (const int i : { -size, size }) {
            vertices.emplace_back(i * half_spacing, -height, j * half_spacing);
        }
    }
    return vertices;
}

std::vector<std::vector<int>> MeshEdge_shapes::grid_faces(int size) {
    if (size < 2) {
        throw std::invalid_argument("grid size must be at least 2");
    }
    const int row_size = size + 1;
    const int top_vertex_count = row_size * row_size;
    const int bottom = top_vertex_count;
    std::vector<std::vector<int>> top_faces;
    top_faces.reserve(size * size);
    for (int i = 0; i < size; ++i) {
        for (int j = 0; j < size; ++j) {
            top_faces.push_back({
                row_size * j + i + 1,
                row_size * j + i,
                row_size * (j + 1) + i,
                row_size * (j + 1) + i + 1
                                });
        }
    }

    std::vector<int> north = { bottom + 1, bottom };
    for (int i = 0; i <= size; ++i) {
        north.push_back(i);
    }

    std::vector<int> west = { bottom, bottom + 2 };
    for (int i = top_vertex_count - row_size; i >= 0; i -= row_size) {
        west.push_back(i);
    }

    std::vector<int> south = { bottom + 2, bottom + 3 };
    for (int i = top_vertex_count - 1; i >= top_vertex_count - row_size; --i) {
        south.push_back(i);
    }

    std::vector<int> east = { bottom + 3, bottom + 1 };
    for (int i = row_size - 1; i < top_vertex_count; i += row_size) {
        east.push_back(i);
    }

    std::vector<std::vector<int>> faces;
    faces.reserve(size * size + 5);
    faces.push_back(std::move(east));
    faces.push_back(std::move(south));
    faces.push_back(std::move(west));
    faces.push_back(std::move(north));
    faces.push_back({ bottom, bottom + 1, bottom + 3, bottom + 2 });
    faces.insert(faces.end(), top_faces.begin(), top_faces.end());
    return faces;
}

std::vector<glm::vec3> MeshEdge_shapes::circle(int sections, float y, float radius) {
    require_sections(sections);
    std::vector<glm::vec3> vertices;
    vertices.reserve(sections);
    const float delta = 2.0f * pi / static_cast<float>(sections);
    for (int i = 0; i < sections; ++i) {
        const float angle = static_cast<float>(i) * delta;
        vertices.emplace_back(radius * std::cos(angle), y, radius * std::sin(angle));
    }
    return vertices;
}

we_t MeshEdge_shapes::build_cylinder(int sections) {
    return MeshEdge_we::build(make_faces(cylinder_faces(sections)), cylinder_vertices(sections));
}

we_t MeshEdge_shapes::build_cone(int sections) {
    return MeshEdge_we::build(make_faces(cone_faces(sections)), cone_vertices(sections));
}

we_t MeshEdge_shapes::build_sphere(int sections, int slices) {
    return MeshEdge_we::build(make_faces(sphere_faces(sections, slices)),
                           sphere_vertices(sections, slices));
}

we_t MeshEdge_shapes::build_torus(int sections, int slices) {
    return MeshEdge_we::build(make_faces(torus_faces(sections, slices)),
                           torus_vertices(sections, slices));
}

we_t MeshEdge_shapes::build_grid(int size) {
    return MeshEdge_we::build(make_faces(grid_faces(size)), grid_vertices(size));
}