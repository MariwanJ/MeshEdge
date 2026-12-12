// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_scale.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

constexpr double huge_drag = 1.0e200;

namespace MeshEdge_scale {
    struct inset_candidate_t {
        int vertex = 0;
        glm::vec3 vector = glm::vec3(0.0f);
        float distance = 0.0f;
    };

    face_loop_t ordered_face_loop(int face_id, const we_t& we) {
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
            loop.edges.push_back(edge_id);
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

    glm::vec3 normalized_or_zero(const glm::vec3& vector) {
        const float length = glm::length(vector);
        return length > std::numeric_limits<float>::epsilon()
            ? vector / length
            : glm::vec3(0.0f);
    }

    glm::vec3 bounds_center(const std::set<int>& vertices, const we_t& we) {
        if (vertices.empty()) {
            throw std::invalid_argument("cannot scale an empty vertex set");
        }
        glm::vec3 minimum(std::numeric_limits<float>::max());
        glm::vec3 maximum(std::numeric_limits<float>::lowest());
        for (int vertex_id : vertices) {
            const glm::vec3& position = we.vs.at(vertex_id).pos;
            minimum = glm::min(minimum, position);
            maximum = glm::max(maximum, position);
        }
        return (minimum + maximum) * 0.5f;
    }

    glm::vec3 mesh_bounds_center(const we_t& we) {
        std::set<int> vertices;
        for (const auto& entry : we.vs) vertices.insert(entry.first);
        return bounds_center(vertices, we);
    }

    glm::vec3 scale_axis_mask(const std::string& type) {
        if (type == "uniform") return glm::vec3(1.0f);
        if (type == "x") return { 1.0f, 0.0f, 0.0f };
        if (type == "y") return { 0.0f, 1.0f, 0.0f };
        if (type == "z") return { 0.0f, 0.0f, 1.0f };
        if (type == "radial_x") return { 0.0f, 1.0f, 1.0f };
        if (type == "radial_y") return { 1.0f, 0.0f, 1.0f };
        if (type == "radial_z") return { 1.0f, 1.0f, 0.0f };
        throw std::invalid_argument("unsupported scale type: " + type);
    }

    std::set<int> vertices_on_edges(const std::set<int>& edge_ids, const we_t& we) {
        std::set<int> vertices;
        for (int edge_id : edge_ids) {
            const edge_t& edge = we.es.at(edge_id);
            vertices.insert(edge.vs);
            vertices.insert(edge.ve);
        }
        return vertices;
    }

    std::set<int> vertices_on_faces(const std::set<int>& face_ids, const we_t& we) {
        std::set<int> vertices;
        for (int face_id : face_ids) {
            const face_loop_t loop = ordered_face_loop(face_id, we);
            vertices.insert(loop.vertices.begin(), loop.vertices.end());
        }
        return vertices;
    }

    glm::vec3 face_normal(int face_id, const we_t& we) {
        const face_loop_t loop = ordered_face_loop(face_id, we);
        if (loop.vertices.size() < 3) {
            throw std::invalid_argument("cannot calculate the normal of a degenerate face");
        }

        glm::vec3 normal(0.0f);
        for (size_t i = 0; i < loop.vertices.size(); ++i) {
            const glm::vec3& current = we.vs.at(loop.vertices[i]).pos;
            const glm::vec3& next = we.vs.at(loop.vertices[(i + 1) % loop.vertices.size()]).pos;
            normal.x += (current.y - next.y) * (current.z + next.z);
            normal.y += (current.z - next.z) * (current.x + next.x);
            normal.z += (current.x - next.x) * (current.y + next.y);
        }

        normal = normalized_or_zero(normal);
        if (glm::length(normal) == 0.0f) {
            throw std::invalid_argument("cannot calculate an undefined face normal");
        }
        return normal;
    }

    scale_shape_setup_t& shape_setup(scale_setup_t& setup, int shape_id) {
        const auto found = std::find_if(setup.shapes.begin(), setup.shapes.end(),
                                        [shape_id](const scale_shape_setup_t& shape) { return shape.shape_id == shape_id; });
        if (found != setup.shapes.end()) return *found;
        setup.shapes.push_back(scale_shape_setup_t{});
        setup.shapes.back().shape_id = shape_id;
        return setup.shapes.back();
    }

    std::vector<move_target_t> inset_targets(const std::set<int>& face_ids, const we_t& we) {
        if (face_ids.empty()) return {};

        std::vector<inset_candidate_t> candidates;
        float minimum_distance = std::numeric_limits<float>::max();
        for (int face_id : face_ids) {
            const face_loop_t loop = ordered_face_loop(face_id, we);
            if (loop.vertices.size() < 3) {
                throw std::invalid_argument("cannot inset a degenerate face");
            }
            glm::vec3 center(0.0f);
            for (int vertex_id : loop.vertices) center += we.vs.at(vertex_id).pos;
            center /= static_cast<float>(loop.vertices.size());

            for (int edge_id : loop.edges) {
                const edge_t& edge = we.es.at(edge_id);
                const glm::vec3& start = we.vs.at(edge.vs).pos;
                const glm::vec3 direction = we.vs.at(edge.ve).pos - start;
                const float edge_length_squared = glm::dot(direction, direction);
                if (edge_length_squared <= std::numeric_limits<float>::epsilon()) {
                    throw std::invalid_argument("cannot inset a face with a zero-length edge");
                }

                const float along = glm::dot(direction, center - start) / edge_length_squared;
                const glm::vec3 offset = center - (start + direction * along);
                const float distance = glm::length(offset);
                minimum_distance = std::min(minimum_distance, distance);
                candidates.push_back({ edge.vs, offset, distance });
                candidates.push_back({ edge.ve, offset, distance });
            }
        }

        std::map<int, std::vector<glm::vec3>> vectors_by_vertex;
        for (const inset_candidate_t& candidate : candidates) {
            const glm::vec3 vector = candidate.distance > minimum_distance &&
                candidate.distance > std::numeric_limits<float>::epsilon()
                ? candidate.vector * (minimum_distance / candidate.distance)
                : candidate.vector;
            vectors_by_vertex[candidate.vertex].push_back(vector);
        }

        std::vector<move_target_t> targets;
        targets.reserve(vectors_by_vertex.size());
        for (const auto& [vertex_id, vectors] : vectors_by_vertex) {
            glm::vec3 vector = vectors.front();
            for (size_t i = 1; i < vectors.size(); ++i) {
                const glm::vec3& next = vectors[i];
                const float current_length = glm::length(vector);
                const float next_length = glm::length(next);
                if (current_length <= std::numeric_limits<float>::epsilon() ||
                    next_length <= std::numeric_limits<float>::epsilon()) {
                    vector = (vector + next) * 0.5f;
                    continue;
                }
                const float dot = glm::dot(vector, next) / (current_length * next_length);
                const float denominator = 1.0f + dot;
                if (std::abs(denominator) <= std::numeric_limits<float>::epsilon()) {
                    throw std::domain_error("inset vectors cancel and cannot be averaged");
                }
                vector = (vector + next) / denominator;
            }
            targets.push_back({ vector,{ vertex_id } });
        }
        return targets;
    }

    glm::vec3 average_bevel_normals(const std::vector<glm::vec3>& normals) {
        if (normals.empty()) {
            throw std::invalid_argument("cannot average an empty bevel-normal set");
        }
        glm::vec3 sum = normals.front();
        for (size_t i = 1; i < normals.size(); ++i) {
            const glm::vec3& normal = normals[i];
            const glm::vec3 adjusted = normal + normalized_or_zero(sum);
            const float denominator = glm::dot(normal, adjusted);
            if (std::abs(denominator) <= std::numeric_limits<float>::epsilon()) {
                throw std::domain_error("bevel normals cannot be averaged");
            }
            sum = normal / denominator + sum;
        }
        return sum;
    }

    void add_inset_targets(scale_setup_t& setup, const st_t& state) {
        for (const selection_item_t& selection : state.sel) {
            if (selection.second.empty()) continue;
            const shape_t& shape = state.shapes.at(selection.first);
            std::vector<move_target_t> targets = inset_targets(selection.second, shape.sh);
            if (!targets.empty()) {
                scale_shape_setup_t& item = shape_setup(setup, selection.first);
                item.targets.insert(item.targets.end(), targets.begin(), targets.end());
            }
        }
    }

    scale_setup_t MeshEdge_scale::setup(const std::string& type, const st_t& state) {
        const glm::vec3 axis_mask = scale_axis_mask(type);
        if (state.selmode != "vertex" && state.selmode != "edge" &&
            state.selmode != "face" && state.selmode != "body") {
            throw std::invalid_argument("scale requires vertex, edge, face, or body selection mode");
        }

        scale_setup_t setup;
        setup.type = type;
        for (const selection_item_t& selection : state.sel) {
            const shape_t& shape = state.shapes.at(selection.first);
            scale_shape_setup_t item;
            item.shape_id = selection.first;
            item.axis_mask = axis_mask;

            if (state.selmode == "body") {
                item.transform_shape = true;
                item.center = mesh_bounds_center(shape.sh);
            }
            else {
                std::set<int> vertices;
                if (state.selmode == "vertex") {
                    vertices = selection.second;
                }
                else if (state.selmode == "edge") {
                    vertices = vertices_on_edges(selection.second, shape.sh);
                }
                else {
                    vertices = vertices_on_faces(selection.second, shape.sh);
                }
                item.targets = scale_vertices(type, vertices, shape.sh);
            }
            if (item.transform_shape || !item.targets.empty()) {
                setup.shapes.push_back(std::move(item));
            }
        }
        return setup;
    }

    scale_setup_t MeshEdge_scale::bevel_face(const bevel_face_selection_t& move_edges,
                                          const st_t& state) {
        scale_setup_t setup;
        setup.type = "bevel";
        setup.minimum = 0.0;
        setup.maximum = 1.0;
        add_inset_targets(setup, state);

        for (const auto& [shape_id, faces] : move_edges) {
            const shape_t& shape = state.shapes.at(shape_id);
            std::map<int, std::set<int>> faces_by_vertex;
            for (const auto& [face_id, edge_ids] : faces) {
                for (int edge_id : edge_ids) {
                    const edge_t& edge = shape.sh.es.at(edge_id);
                    faces_by_vertex[edge.vs].insert(face_id);
                    faces_by_vertex[edge.ve].insert(face_id);
                }
            }

            scale_shape_setup_t& item = shape_setup(setup, shape_id);
            for (const auto& [vertex_id, face_ids] : faces_by_vertex) {
                std::vector<glm::vec3> normals;
                normals.reserve(face_ids.size());
                for (int face_id : face_ids) normals.push_back(-face_normal(face_id, shape.sh));
                item.targets.push_back({ average_bevel_normals(normals),{ vertex_id } });
            }
        }
        return setup;
    }

    scale_setup_t MeshEdge_scale::inset(const st_t& state) {
        scale_setup_t setup;
        setup.type = "inset";
        setup.minimum = -huge_drag;
        setup.maximum = 1.0;
        add_inset_targets(setup, state);
        return setup;
    }

    std::vector<move_target_t> MeshEdge_scale::scale_vertices(const std::string& type,
                                                           const std::set<int>& vertices,
                                                           const we_t& we) {
        const glm::vec3 axis_mask = scale_axis_mask(type);
        if (vertices.empty()) return {};

        const glm::vec3 center = bounds_center(vertices, we);
        std::vector<move_target_t> targets;
        targets.reserve(vertices.size());
        for (int vertex_id : vertices) {
            const glm::vec3 offset = we.vs.at(vertex_id).pos - center;
            targets.push_back({ axis_mask * offset,{ vertex_id } });
        }
        return targets;
    }

    st_t MeshEdge_scale::apply_delta(const scale_setup_t& setup, double delta,
                                  const st_t& original_state) {
        if (!std::isfinite(delta)) {
            throw std::invalid_argument("scale drag delta must be finite");
        }
        if (!std::isfinite(setup.minimum) || !std::isfinite(setup.maximum) ||
            setup.minimum > setup.maximum) {
            throw std::invalid_argument("scale drag has invalid constraints");
        }

        const double constrained_delta = std::clamp(delta, setup.minimum, setup.maximum);
        const float amount = static_cast<float>(constrained_delta);
        if (!std::isfinite(amount)) {
            throw std::out_of_range("scale drag delta is outside the supported range");
        }

        st_t updated = original_state;
        for (const scale_shape_setup_t& shape_setup : setup.shapes) {
            const shape_t& original_shape = original_state.shapes.at(shape_setup.shape_id);
            shape_t& updated_shape = updated.shapes.at(shape_setup.shape_id);

            if (shape_setup.transform_shape) {
                const glm::vec3 factors =
                    shape_setup.base_scale + shape_setup.axis_mask * amount;
                if (!std::isfinite(factors.x) || !std::isfinite(factors.y) ||
                    !std::isfinite(factors.z)) {
                    throw std::out_of_range("scale factors are outside the supported range");
                }
                const glm::mat4 transform =
                    glm::translate(glm::mat4(1.0f), shape_setup.center) *
                    glm::scale(glm::mat4(1.0f), factors) *
                    glm::translate(glm::mat4(1.0f), -shape_setup.center);
                updated_shape.matrix = transform;
                continue;
            }

            std::map<int, glm::vec3> displacement_by_vertex;
            for (const move_target_t& target : shape_setup.targets) {
                for (int vertex_id : target.vertices) {
                    displacement_by_vertex[vertex_id] += target.vector;
                }
            }
            for (const auto& [vertex_id, displacement] : displacement_by_vertex) {
                updated_shape.sh.vs.at(vertex_id).pos =
                    original_shape.sh.vs.at(vertex_id).pos + displacement * amount;
            }
        }
        updated.saved = false;
        return updated;
    }

    st_t MeshEdge_scale::commit(const st_t& preview_state) {
        st_t committed = preview_state;
        for (auto& [shape_id, shape] : committed.shapes) {
            (void)shape_id;
            for (auto& [vertex_id, vertex] : shape.sh.vs) {
                (void)vertex_id;
                const glm::vec4 transformed = shape.matrix * glm::vec4(vertex.pos, 1.0f);
                vertex.pos = glm::vec3(transformed);
            }
            shape.matrix = glm::mat4(1.0f);
        }
        committed.drag = "undefined";
        return committed;
    }
}