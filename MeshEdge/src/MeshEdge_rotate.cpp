// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_rotate.h"

#include "MeshEdge_edge.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_face_cmd.h"
#include <cmath>
#include <limits>
#include <stdexcept>

face_loop_t MeshEdge_rotate::ordered_face_loop(int face_id, const we_t& we) {
    const face_t& face = we.fs.at(face_id);
    face_loop_t loop;
    std::set<int> visited_edges;
    int edge_id = face.edge;

    for (;;) {
        if (!visited_edges.insert(edge_id).second) {
            if (edge_id == face.edge) return loop;
            throw std::logic_error("face traversal entered a non-starting cycle");
        }

        const edge_t& edge = we.es.at(edge_id);
        if (edge.lf == face_id) {
            loop.vertices.push_back(edge.ve);
            edge_id = edge.ltsu;
        }
        else if (edge.rf == face_id) {
            loop.vertices.push_back(edge.vs);
            edge_id = edge.rtsu;
        }
        else {
            throw std::logic_error("face traversal reached an unrelated edge");
        }
        if (edge_id == face.edge) return loop;
    }
}

glm::vec3 MeshEdge_rotate::normalized(const glm::vec3& vector, const char* message) {
    const float length = glm::length(vector);
    if (!std::isfinite(length) || length <= std::numeric_limits<float>::epsilon()) {
        throw std::invalid_argument(message);
    }
    return vector / length;
}

static glm::vec3 face_normal(int face_id, const we_t& we) {
    const std::vector<int>& vertices = MeshEdge_face_cmd::ordered_face_loop(face_id, we).vertices;
    if (vertices.size() < 3) {
        throw std::invalid_argument("cannot rotate around a degenerate face normal");
    }

    glm::vec3 normal(0.0f);
    for (size_t i = 0; i < vertices.size(); ++i) {
        const glm::vec3& current = we.vs.at(vertices[i]).pos;
        const glm::vec3& next = we.vs.at(vertices[(i + 1) % vertices.size()]).pos;
        normal.x += (current.y - next.y) * (current.z + next.z);
        normal.y += (current.z - next.z) * (current.x + next.x);
        normal.z += (current.x - next.x) * (current.y + next.y);
    }
    return MeshEdge_rotate::normalized(normal, "cannot rotate around an undefined face normal");
}

glm::vec3 normal_for_edges(const std::set<int>& edge_ids, const we_t& we) {
    glm::vec3 sum(0.0f);
    for (int edge_id : edge_ids) {
        const edge_t& edge = we.es.at(edge_id);
        sum += face_normal(edge.lf, we) + face_normal(edge.rf, we);
    }
    return MeshEdge_rotate::normalized(sum, "selected edge normals cancel out");
}

glm::vec3 normal_for_faces(const std::set<int>& face_ids, const we_t& we) {
    glm::vec3 sum(0.0f);
    for (int face_id : face_ids) sum += face_normal(face_id, we);
    return MeshEdge_rotate::normalized(sum, "selected face normals cancel out");
}

std::set<int> MeshEdge_rotate::selected_vertices(const std::string& mode, const std::set<int>& selection, const we_t& we) {
    if (mode == "vertex") return selection;
    if (mode == "edge") return MeshEdge_edge::to_vertices(selection, we);
    if (mode == "face") {
        std::set<int> vertices;
        for (int face_id : selection) {
            const std::set<int> face = MeshEdge_vertex::face_vertices(face_id, we);
            vertices.insert(face.begin(), face.end());
        }
        return vertices;
    }
    if (mode == "body") {
        std::set<int> vertices;
        for (const auto& [vertex_id, vertex] : we.vs) vertices.insert(vertex_id);
        return vertices;
    }
    throw std::invalid_argument("rotation requires vertex, edge, face, or body selection");
}

glm::vec3 MeshEdge_rotate::rotation_axis(const std::string& type) {
    if (type == "x") return { 1.0f, 0.0f, 0.0f };
    if (type == "y") return { 0.0f, 1.0f, 0.0f };
    if (type == "z") return { 0.0f, 0.0f, 1.0f };
    if (type == "normal") return glm::vec3(0.0f);
    throw std::invalid_argument("rotation direction must be normal, x, y, or z");
}

rotate_setup_t MeshEdge_rotate::setup(const std::string& type, const st_t& state) {
    if (state.selmode != "vertex" && state.selmode != "edge" &&
        state.selmode != "face" && state.selmode != "body") {
        throw std::invalid_argument("rotation requires vertex, edge, face, or body selection");
    }
    const glm::vec3 fixed_axis = MeshEdge_rotate::rotation_axis(type);
    if (type == "normal" && state.selmode != "edge" && state.selmode != "face") {
        throw std::invalid_argument("normal rotation requires edge or face selection");
    }

    rotate_setup_t setup;
    setup.shapes.reserve(state.sel.size());
    for (const selection_item_t& selection : state.sel) {
        const shape_t& shape = state.shapes.at(selection.first);
        const std::set<int> vertices = MeshEdge_rotate::selected_vertices(state.selmode, selection.second, shape.sh);
        if (vertices.empty()) continue;

        glm::vec3 axis = fixed_axis;
        if (type == "normal") {
            axis = state.selmode == "edge"
                ? normal_for_edges(selection.second, shape.sh)
                : normal_for_faces(selection.second, shape.sh);
        }

        rotate_shape_setup_t shape_setup;
        shape_setup.shape_id = selection.first;
        shape_setup.targets.push_back({
            MeshEdge_vertex::center(vertices, shape.sh), axis,
            std::vector<int>(vertices.begin(), vertices.end())
                                      });
        setup.shapes.push_back(std::move(shape_setup));
    }
    return setup;
}

glm::vec3 MeshEdge_rotate::rotate_point(const glm::vec3& point, const glm::vec3& center, const glm::vec3& axis, double angle_degrees) {
    if (!std::isfinite(angle_degrees)) {
        throw std::invalid_argument("rotation angle must be finite");
    }
    if (angle_degrees == 0.0) return point;
    glm::vec3 unit_axis = MeshEdge_rotate::normalized(axis, "rotation axis must be nonzero");
    const glm::mat4 rotation =
        glm::rotate(glm::mat4(1.0f), glm::radians(static_cast<float>(angle_degrees)), unit_axis);
    const glm::vec4 transformed = rotation * glm::vec4(point - center, 1.0f);
    return center + glm::vec3(transformed);
}

st_t MeshEdge_rotate::apply_delta(const rotate_setup_t& setup, double delta,
                               const st_t& original_state) {
    if (!std::isfinite(delta)) {
        throw std::invalid_argument("rotation drag delta must be finite");
    }
    const double angle_degrees = 15.0 * delta;
    if (!std::isfinite(angle_degrees) ||
        !std::isfinite(static_cast<float>(angle_degrees))) {
        throw std::out_of_range("rotation drag delta is outside the supported range");
    }

    st_t updated = original_state;
    for (const rotate_shape_setup_t& shape_setup : setup.shapes) {
        const shape_t& original_shape = original_state.shapes.at(shape_setup.shape_id);
        shape_t& updated_shape = updated.shapes.at(shape_setup.shape_id);
        for (const rotate_target_t& target : shape_setup.targets) {
            for (int vertex_id : target.vertices) {
                updated_shape.sh.vs.at(vertex_id).pos =
                    rotate_point(original_shape.sh.vs.at(vertex_id).pos,
                                 target.center, target.axis, angle_degrees);
            }
        }
    }
    updated.saved = false;
    return updated;
}

st_t MeshEdge_rotate::commit(const st_t& preview_state) {
    st_t committed = preview_state;
    committed.drag = "undefined";
    return committed;
}