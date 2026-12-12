// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_align.h"

#include "MeshEdge_face.h"
#include "MeshEdge_sel.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
    std::set<int> selected_vertices(const selection_item_t& selection,
                                    const st_t& state, const we_t& mesh) {
        std::set<int> vertices;
        if (state.selmode == "body") {
            for (const auto& [vertex_id, vertex] : mesh.vs) {
                (void)vertex;
                vertices.insert(vertex_id);
            }
        }
        else if (state.selmode == "vertex") {
            for (int vertex_id : selection.second) {
                if (mesh.vs.count(vertex_id)) vertices.insert(vertex_id);
            }
        }
        else if (state.selmode == "edge") {
            for (int edge_id : selection.second) {
                const auto edge = mesh.es.find(edge_id);
                if (edge == mesh.es.end()) continue;
                vertices.insert(edge->second.vs);
                vertices.insert(edge->second.ve);
            }
        }
        else if (state.selmode == "face") {
            for (int face_id : selection.second) {
                if (!mesh.fs.count(face_id)) continue;
                const std::set<int> face_vertices = MeshEdge_vertex::face_vertices(face_id, mesh);
                vertices.insert(face_vertices.begin(), face_vertices.end());
            }
        }
        else {
            throw std::invalid_argument("unknown selection mode: " + state.selmode);
        }
        return vertices;
    }

    std::vector<glm::vec3> selection_bounding_box(const st_t& state) {
        glm::vec3 minimum(std::numeric_limits<float>::max());
        glm::vec3 maximum(std::numeric_limits<float>::lowest());
        bool has_vertices = false;

        for (const selection_item_t& selection : state.sel) {
            const auto shape = state.shapes.find(selection.first);
            if (shape == state.shapes.end()) {
                throw std::out_of_range("selected shape does not exist");
            }
            const std::set<int> vertices =
                selected_vertices(selection, state, shape->second.sh);
            if (vertices.empty()) continue;

            const std::vector<glm::vec3> bounds =
                MeshEdge_vertex::bounding_box(vertices, shape->second.sh);
            minimum = glm::min(minimum, bounds[0]);
            maximum = glm::max(maximum, bounds[1]);
            has_vertices = true;
        }

        return has_vertices ? std::vector<glm::vec3>{ minimum, maximum }
        : std::vector<glm::vec3>{};
    }

    std::vector<std::pair<int, glm::vec3>> selection_centers(const st_t& state) {
        std::vector<std::pair<int, glm::vec3>> centers;
        for (const selection_item_t& selection : state.sel) {
            const auto shape = state.shapes.find(selection.first);
            if (shape == state.shapes.end()) {
                throw std::out_of_range("selected shape does not exist");
            }
            const std::set<int> vertices =
                selected_vertices(selection, state, shape->second.sh);
            if (vertices.empty()) continue;

            const std::vector<glm::vec3> bounds =
                MeshEdge_vertex::bounding_box(vertices, shape->second.sh);
            centers.emplace_back(selection.first, (bounds[0] + bounds[1]) * 0.5f);
        }
        return centers;
    }

    glm::vec3 filter_coordinates(const glm::vec3& vector, const std::string& axis) {
        if (axis == "all") return vector;
        if (axis == "x") return { vector.x, 0.0f, 0.0f };
        if (axis == "y") return { 0.0f, vector.y, 0.0f };
        if (axis == "z") return { 0.0f, 0.0f, vector.z };
        if (axis == "radial_x") return { 0.0f, vector.y, vector.z };
        if (axis == "radial_y") return { vector.x, 0.0f, vector.z };
        if (axis == "radial_z") return { vector.x, vector.y, 0.0f };
        throw std::invalid_argument("unknown alignment axis: " + axis);
    }

    st_t translate_shapes(const st_t& state,
                          const std::vector<std::pair<int, glm::vec3>>& centers,
                          const glm::vec3& target, const std::string& axis) {
        st_t translated = state;
        for (const auto& [shape_id, current_center] : centers) {
            const glm::vec3 offset =
                filter_coordinates(target - current_center, axis);
            if (offset == glm::vec3(0.0f)) continue;

            const auto shape = translated.shapes.find(shape_id);
            if (shape == translated.shapes.end()) {
                throw std::out_of_range("selected shape does not exist");
            }
            mat_t matrix;
            matrix.m = glm::translate(glm::mat4(1.0f), offset);
            we_t mesh = shape->second.sh;
            shape->second.sh = MeshEdge_we::transform_vs(matrix, mesh);
        }
        return translated;
    }

    st_t transform_selected_shapes(const st_t& state, mat_t& matrix) {
        st_t transformed = state;
        for (const selection_item_t& selection : state.sel) {
            const auto shape = transformed.shapes.find(selection.first);
            if (shape == transformed.shapes.end()) {
                throw std::out_of_range("selected shape does not exist");
            }
            we_t mesh = shape->second.sh;
            shape->second.sh = MeshEdge_we::transform_vs(matrix, mesh);
        }
        return transformed;
    }

    void validate_saved_bounding_box(const st_t& state) {
        if (state.bb.size() != 2) {
            throw std::invalid_argument("saved bounding box must contain minimum and maximum corners");
        }
    }

    glm::vec3 scale_factors(const std::string& axis,
                            const std::vector<glm::vec3>& source,
                            const std::vector<glm::vec3>& destination,
                            bool proportional) {
        const glm::vec3 source_size = source[1] - source[0];
        const glm::vec3 destination_size = destination[1] - destination[0];
        const glm::vec3 mask = filter_coordinates(glm::vec3(1.0f), axis);
        std::vector<float> factors;
        factors.reserve(3);
        glm::vec3 scale(1.0f);

        for (int component = 0; component < 3; ++component) {
            if (mask[component] == 0.0f) continue;
            if (source_size[component] == 0.0f) continue;

            const double factor = static_cast<double>(destination_size[component]) /
                static_cast<double>(source_size[component]);
            if (!std::isfinite(factor) ||
                factor > static_cast<double>(std::numeric_limits<float>::max())) {
                throw std::overflow_error("bounding-box scale is not finite");
            }
            factors.push_back(static_cast<float>(factor));
            scale[component] = static_cast<float>(factor);
        }

        if (proportional) {
            const float factor = factors.empty()
                ? 1.0f
                : *std::max_element(factors.begin(), factors.end());
            return glm::vec3(factor);
        }

        return scale;
    }

    st_t scale_selection_to_box(const std::string& axis, const st_t& state,
                                bool proportional) {
        if (state.bb.empty()) return state;
        validate_saved_bounding_box(state);
        const std::vector<glm::vec3> source = selection_bounding_box(state);
        if (source.empty()) return state;

        const glm::vec3 factors =
            scale_factors(axis, source, state.bb, proportional);
        mat_t matrix;
        matrix.m = glm::scale(glm::mat4(1.0f), factors);
        return transform_selected_shapes(state, matrix);
    }
}

st_t MeshEdge_align::align(const std::string& axis, const st_t& state) {
    const std::vector<std::pair<int, glm::vec3>> centers = selection_centers(state);
    if (centers.empty()) throw std::invalid_argument("align requires a selection");

    glm::vec3 common_center(0.0f);
    for (const auto& entry : centers) common_center += entry.second;
    common_center /= static_cast<float>(centers.size());
    return translate_shapes(state, centers, common_center, axis);
}

st_t MeshEdge_align::center(const std::string& axis, const st_t& state) {
    std::vector<std::pair<int, glm::vec3>> centers = selection_centers(state);
    if (centers.empty()) throw std::invalid_argument("center requires a selection");

    glm::vec3 common_center(0.0f);
    for (const auto& entry : centers) common_center += entry.second;
    common_center /= static_cast<float>(centers.size());
    for (auto& entry : centers) entry.second = common_center;
    return translate_shapes(state, centers, glm::vec3(0.0f), axis);
}

st_t MeshEdge_align::copy_bb(const st_t& state) {
    st_t copied = state;
    copied.bb = selection_bounding_box(state);
    return copied;
}

st_t MeshEdge_align::scale_to_bb(const std::string& axis, const st_t& state) {
    return scale_selection_to_box(axis, state, false);
}

st_t MeshEdge_align::scale_to_bb_prop(const std::string& axis, const st_t& state) {
    return scale_selection_to_box(axis, state, true);
}

st_t MeshEdge_align::move_to_bb(const std::string& axis, const st_t& state) {
    if (state.bb.empty()) return state;
    validate_saved_bounding_box(state);
    const std::vector<glm::vec3> source = selection_bounding_box(state);
    if (source.empty()) return state;

    const glm::vec3 source_center = (source[0] + source[1]) * 0.5f;
    const glm::vec3 destination_center = (state.bb[0] + state.bb[1]) * 0.5f;
    const glm::vec3 offset =
        filter_coordinates(destination_center - source_center, axis);
    if (offset == glm::vec3(0.0f)) return state;

    mat_t matrix;
    matrix.m = glm::translate(glm::mat4(1.0f), offset);
    return transform_selected_shapes(state, matrix);
}