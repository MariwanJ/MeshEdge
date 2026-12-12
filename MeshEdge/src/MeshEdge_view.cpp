// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_view.h"
#include "MeshEdge_sel.h"
#include "MeshEdge_vertex.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

constexpr float epsilon = 1.0e-6f;

static std::vector<int> ordered_face_vertices(int face_id, const we_t& we) {
    const face_t& face = we.fs.at(face_id);
    std::vector<int> vertices;
    std::set<int> visited_edges;
    int edge_id = face.edge;

    for (;;) {
        if (!visited_edges.insert(edge_id).second) {
            if (edge_id == face.edge) return vertices;
            throw std::logic_error("face traversal entered a non-starting cycle");
        }

        const edge_t& edge = we.es.at(edge_id);
        if (edge.lf == face_id) {
            vertices.push_back(edge.ve);
            edge_id = edge.ltsu;
        }
        else if (edge.rf == face_id) {
            vertices.push_back(edge.vs);
            edge_id = edge.rtsu;
        }
        else {
            throw std::logic_error("face traversal reached an unrelated edge");
        }
        if (edge_id == face.edge) return vertices;
    }
}

static glm::vec3 face_normal(int face_id, const we_t& we) {
    const std::vector<int> vertices = ordered_face_vertices(face_id, we);
    if (vertices.size() < 3) throw std::invalid_argument("face has fewer than three vertices");

    glm::vec3 normal(0.0f);
    for (size_t i = 0; i < vertices.size(); ++i) {
        const glm::vec3& current = we.vs.at(vertices[i]).pos;
        const glm::vec3& next = we.vs.at(vertices[(i + 1) % vertices.size()]).pos;
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }

    const float length = glm::length(normal);
    if (length <= epsilon) throw std::invalid_argument("face normal is degenerate");
    return normal / length;
}

glm::vec3 normalized_or_zero(const glm::vec3& value) {
    const float length = glm::length(value);
    return length <= epsilon ? glm::vec3(0.0f) : value / length;
}

st_t MeshEdge_view::default_view(const st_t& state) {
    st_t view = state;
    view.origo = glm::vec3(0.0f);
    view.camera.azimuth = -45.0;
    view.camera.elevation = 25.0;
    view.distance = CAMERA_DIST;
    view.pan_x = 0.0f;
    view.pan_y = 0.0f;
    return view;
}

glm::mat4 MeshEdge_view::projection(const st_t& state, int width, int height) {
    return perspective(state, width, height);
}

glm::mat4 MeshEdge_view::perspective(const st_t& state, int width, int height) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("viewport dimensions must be positive");
    }

    const float aspect = static_cast<float>(width) / static_cast<float>(height);
    if (state.opts.ortho) {
        constexpr float size = 4.0f;
        return glm::ortho(-size * aspect, size * aspect, -size, size, 0.25f, 1000.0f);
    }
    return glm::perspective(glm::radians(45.0f), aspect, 0.25f, 1000.0f);
}

glm::mat4 MeshEdge_view::model_transformations(const st_t& state, int width, int height) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("viewport dimensions must be positive");
    }

    const float scale = std::sqrt(
        (static_cast<float>(width) * static_cast<float>(height)) / (640.0f * 480.0f));
    const float distance = static_cast<float>(state.distance) * scale;
    glm::mat4 transform(1.0f);
    transform = glm::translate(transform, glm::vec3(state.pan_x, state.pan_y, 0.0f));
    transform = glm::translate(transform, glm::vec3(0.0f, 0.0f, -distance));
    transform = glm::rotate(transform, glm::radians(static_cast<float>(state.camera.elevation)),
                            glm::vec3(1.0f, 0.0f, 0.0f));
    transform = glm::rotate(transform, glm::radians(static_cast<float>(state.camera.azimuth)),
                            glm::vec3(0.0f, 1.0f, 0.0f));
    return glm::translate(transform, state.origo);
}

st_t MeshEdge_view::aim(const st_t& state) {
    if (state.sel.empty()) return state;

    const std::vector<glm::vec3> centers = MeshEdge_sel::centers(state);
    if (centers.empty()) return state;
    glm::vec3 average(0.0f);
    for (const glm::vec3& center : centers) average += center;
    average /= static_cast<float>(centers.size());

    st_t view = state;
    view.origo = -average;
    view.pan_x = 0.0f;
    view.pan_y = 0.0f;
    return view;
}

st_t MeshEdge_view::along(view_axis_t axis, const st_t& state) {
    st_t view = state;
    switch (axis) {
    case view_axis_t::x:
        view.camera.azimuth = -90.0;
        view.camera.elevation = 0.0;
        break;
    case view_axis_t::y:
        view.camera.azimuth = 0.0;
        view.camera.elevation = 90.0;
        break;
    case view_axis_t::z:
        view.camera.azimuth = 0.0;
        view.camera.elevation = 0.0;
        break;
    case view_axis_t::negative_x:
        view.camera.azimuth = 90.0;
        view.camera.elevation = 0.0;
        break;
    case view_axis_t::negative_y:
        view.camera.azimuth = 0.0;
        view.camera.elevation = -90.0;
        break;
    case view_axis_t::negative_z:
        view.camera.azimuth = 180.0;
        view.camera.elevation = 0.0;
        break;
    }
    return view;
}

st_t MeshEdge_view::align_to_selection(const st_t& state) {
    if (state.selmode != "vertex" && state.selmode != "face") return state;

    glm::vec3 normal(0.0f);
    size_t normal_count = 0;
    for (const selection_item_t& selection : state.sel) {
        const auto shape = state.shapes.find(selection.first);
        if (shape == state.shapes.end()) throw std::out_of_range("selected shape does not exist");
        for (int item_id : selection.second) {
            normal += state.selmode == "vertex"
                ? MeshEdge_vertex::normal(item_id, shape->second.sh)
                : face_normal(item_id, shape->second.sh);
            ++normal_count;
        }
    }

    if (normal_count == 0) return state;
    normal = normalized_or_zero(normal);
    if (glm::dot(normal, normal) <= epsilon) return state;
    return align_to_selection(normal, state);
}

st_t MeshEdge_view::align_to_selection(const glm::vec3& normal, const st_t& state) {
    const glm::vec3 n = normalized_or_zero(normal);
    if (glm::dot(n, n) <= epsilon) return state;

    const float azimuth_component = glm::dot(normalized_or_zero(glm::vec3(n.x, 0.0f, n.z)),
                                             glm::vec3(0.0f, 0.0f, 1.0f));
    const float azimuth_angle = to_degrees(arccos(azimuth_component));
    const float azimuth = n.x < 0.0f ? azimuth_angle : -azimuth_angle;

    glm::vec3 elevation_vector;
    if (n.z > n.x) {
        elevation_vector = glm::cross(
            normalized_or_zero(glm::vec3(0.0f, n.y, n.z)),
            glm::vec3(0.0f, 0.0f, 1.0f));
    }
    else {
        elevation_vector = glm::cross(
            normalized_or_zero(glm::vec3(n.x, n.y, 0.0f)),
            glm::vec3(1.0f, 0.0f, 0.0f));
    }
    const float elevation_angle = to_degrees(arcsin(glm::length(elevation_vector)));

    st_t view = state;
    view.camera.azimuth = azimuth;
    view.camera.elevation = n.y < 0.0f ? -elevation_angle : elevation_angle;
    return view;
}

float MeshEdge_view::arccos(float value) {
    const float clamped = std::clamp(value, -1.0f, 1.0f);
    return std::atan2(std::sqrt(std::max(0.0f, 1.0f - clamped * clamped)), clamped);
}

float MeshEdge_view::arcsin(float value) {
    const float clamped = std::clamp(value, -1.0f, 1.0f);
    return std::atan2(clamped, std::sqrt(std::max(0.0f, 1.0f - clamped * clamped)));
}

float MeshEdge_view::to_degrees(float angle) {
    return glm::degrees(angle);
}