// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_move.h"
#include "MeshEdge_vertex.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace MeshEdge_move {
    struct edge_normal_info_t {
        glm::vec3 normal;
        glm::vec3 origin;
        glm::vec3 direction;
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

    glm::vec3 face_normal(int face_id, const we_t& we) {
        const std::vector<int>& vertices = ordered_face_loop(face_id, we).vertices;
        if (vertices.size() < 3) throw std::invalid_argument("cannot move along a degenerate face normal");

        glm::vec3 normal(0.0f);
        for (size_t i = 0; i < vertices.size(); ++i) {
            const glm::vec3& current = we.vs.at(vertices[i]).pos;
            const glm::vec3& next = we.vs.at(vertices[(i + 1) % vertices.size()]).pos;
            normal.x += (current.y - next.y) * (current.z + next.z);
            normal.y += (current.z - next.z) * (current.x + next.x);
            normal.z += (current.x - next.x) * (current.y + next.y);
        }

        normal = normalized_or_zero(normal);
        if (glm::length(normal) == 0.0f) {
            throw std::invalid_argument("cannot move along an undefined face normal");
        }
        return normal;
    }

    glm::vec3 average_edge_normals(const std::vector<edge_normal_info_t>& infos) {
        if (infos.empty()) throw std::invalid_argument("cannot average an empty edge-normal set");
        if (infos.size() == 1) return infos.front().normal;

        const edge_normal_info_t& first = infos[0];
        const edge_normal_info_t& second = infos[1];
        const glm::vec3 first_origin = first.origin + first.normal;
        const glm::vec3 second_origin = first.origin + second.normal;
        const glm::vec3 difference = first_origin - second_origin;
        const float a = glm::dot(first.direction, first.direction);
        const float b = -glm::dot(first.direction, second.direction);
        const float c = glm::dot(second.direction, second.direction);
        const float d = glm::dot(first.direction, difference);
        const float determinant = a * c - b * b;

        if (determinant * determinant >= 1.0e-9f * std::abs(a * b) &&
            std::abs(determinant) > std::numeric_limits<float>::epsilon()) {
            const float e = -glm::dot(second.direction, difference);
            const float distance = (b * e - c * d) / determinant;
            const glm::vec3 intersection = first_origin + first.direction * distance;
            return intersection - first.origin;
        }

        return average_edge_normals(
            std::vector<edge_normal_info_t>(infos.begin() + 1, infos.end()));
    }

    glm::vec3 average_face_normals(int vertex_id, const std::vector<glm::vec3>& normals,
                                   const we_t& we) {
        if (normals.empty()) throw std::invalid_argument("cannot average an empty face-normal set");
        if (normals.size() == 1) return normals.front();

        if (normals.size() == 2) {
            const glm::vec3 normal = normalized_or_zero(normals[0] + normals[1]);
            const float denominator = glm::dot(normal, normals[0]);
            if (std::abs(denominator) <= std::numeric_limits<float>::epsilon()) {
                throw std::domain_error("adjacent face normals cannot define a stable move direction");
            }
            return normal / denominator;
        }

        const glm::vec3& a = normals[0];
        const glm::vec3& b = normals[1];
        const glm::vec3& c = normals[2];
        const glm::vec3& position = we.vs.at(vertex_id).pos;
        const float determinant = glm::dot(a, glm::cross(b, c));
        if (std::abs(determinant) < 1.0e-4f) {
            std::vector<glm::vec3> reduced;
            reduced.reserve(normals.size() - 1);
            if (glm::length(a - b) < 1.0e-4f) {
                reduced.push_back(a);
                reduced.insert(reduced.end(), normals.begin() + 2, normals.end());
            }
            else if (glm::length(a - c) < 1.0e-4f) {
                reduced.push_back(a);
                reduced.push_back(b);
                reduced.insert(reduced.end(), normals.begin() + 3, normals.end());
            }
            else {
                reduced.insert(reduced.end(), normals.begin() + 1, normals.end());
            }
            return average_face_normals(vertex_id, reduced, we);
        }

        const float rhs_a = glm::dot(a, position + a);
        const float rhs_b = glm::dot(b, position + b);
        const float rhs_c = glm::dot(c, position + c);
        const glm::vec3 intersection =
            (rhs_a * glm::cross(b, c) +
             rhs_b * glm::cross(c, a) +
             rhs_c * glm::cross(a, b)) / determinant;
        return intersection - position;
    }

    glm::vec3 axis_for(move_type_t type, const std::string& name) {
        if (type == move_type_t::normal || type == move_type_t::free ||
            type == move_type_t::intrude) {
            return glm::vec3(0.0f);
        }
        if (name == "x") return { 1.0f, 0.0f, 0.0f };
        if (name == "y") return { 0.0f, 1.0f, 0.0f };
        if (name == "z") return { 0.0f, 0.0f, 1.0f };
        throw std::invalid_argument("move direction must be x, y, z, free, normal, or intrude");
    }

    move_type_t parse_type(const std::string& type) {
        if (type == "x" || type == "y" || type == "z") return move_type_t::axis;
        if (type == "normal") return move_type_t::normal;
        if (type == "free") return move_type_t::free;
        if (type == "intrude") return move_type_t::intrude;
        throw std::invalid_argument("unsupported move direction: " + type);
    }

    std::set<int> face_vertices(const std::set<int>& faces, const we_t& we) {
        std::set<int> vertices;
        for (int face_id : faces) {
            const face_loop_t loop = ordered_face_loop(face_id, we);
            vertices.insert(loop.vertices.begin(), loop.vertices.end());
        }
        return vertices;
    }

    move_setup_t MeshEdge_move::setup(const std::string& type_name, const st_t& state) {
        move_setup_t setup;
        setup.type = parse_type(type_name);
        setup.axis = axis_for(setup.type, type_name);

        if (setup.type == move_type_t::free) {
            setup.constraint.kind = move_constraint_kind_t::view_dependent;
        }
        else if (setup.type == move_type_t::intrude) {
            setup.constraint.kind = move_constraint_kind_t::range;
            setup.constraint.minimum = 0.025;
            setup.constraint.maximum = 1.0e200;
        }

        if (state.selmode != "vertex" && state.selmode != "edge" &&
            state.selmode != "face" && state.selmode != "body") {
            throw std::invalid_argument("move requires vertex, edge, face, or body selection mode");
        }
        if (state.selmode == "body" &&
            (setup.type == move_type_t::normal || setup.type == move_type_t::intrude)) {
            throw std::invalid_argument("body movement requires an axis or free direction");
        }

        for (const selection_item_t& selection : state.sel) {
            const int shape_id = selection.first;
            const shape_t& shape = state.shapes.at(shape_id);
            shape_move_targets_t shape_targets;
            shape_targets.shape_id = shape_id;

            if (state.selmode == "body") {
                shape_targets.transform_shape = true;
            }
            else if (state.selmode == "vertex") {
                shape_targets.targets = vertices_to_vertices(
                    selection.second, shape.sh, setup.type, setup.axis);
            }
            else if (state.selmode == "edge") {
                shape_targets.targets = edges_to_vertices(
                    selection.second, shape.sh, setup.type, setup.axis);
            }
            else {
                shape_targets.targets = faces_to_vertices(
                    selection.second, shape.sh, setup.type, setup.axis);
            }
            setup.shapes.push_back(std::move(shape_targets));
        }
        return setup;
    }

    std::vector<move_target_t> MeshEdge_move::vertices_to_vertices(
        const std::set<int>& vertices, const we_t& we, move_type_t type, const glm::vec3& axis) {
        if (vertices.empty()) return {};

        if (type != move_type_t::normal) return { move_target_t{ axis, vertices } };

        std::vector<move_target_t> targets;
        targets.reserve(vertices.size());
        for (int vertex_id : vertices) {
            targets.push_back({ MeshEdge_vertex::normal(vertex_id, we),{ vertex_id } });
        }
        return targets;
    }

    std::vector<move_target_t> MeshEdge_move::edges_to_vertices(
        const std::set<int>& edge_ids, const we_t& we, move_type_t type, const glm::vec3& axis) {
        if (edge_ids.empty()) return {};

        if (type != move_type_t::normal) {
            std::set<int> vertices;
            for (int edge_id : edge_ids) {
                const edge_t& edge = we.es.at(edge_id);
                vertices.insert(edge.vs);
                vertices.insert(edge.ve);
            }
            return { move_target_t{ axis, std::move(vertices) } };
        }

        std::map<int, std::vector<edge_normal_info_t>> vertex_infos;
        for (int edge_id : edge_ids) {
            const edge_t& edge = we.es.at(edge_id);
            const glm::vec3& start = we.vs.at(edge.vs).pos;
            const glm::vec3& end = we.vs.at(edge.ve).pos;
            const glm::vec3 direction = normalized_or_zero(end - start);
            const glm::vec3 normal = normalized_or_zero(
                face_normal(edge.lf, we) + face_normal(edge.rf, we));

            vertex_infos[edge.vs].push_back({ normal, start, direction });
            vertex_infos[edge.ve].push_back({ normal, end, -direction });
        }

        std::vector<move_target_t> targets;
        targets.reserve(vertex_infos.size());
        for (const auto& [vertex_id, infos] : vertex_infos) {
            targets.push_back({ average_edge_normals(infos),{ vertex_id } });
        }
        return targets;
    }

    std::vector<move_target_t> MeshEdge_move::faces_to_vertices(
        const std::set<int>& face_ids, const we_t& we, move_type_t type, const glm::vec3& axis) {
        if (face_ids.empty()) return {};

        if (type != move_type_t::normal) {
            return { move_target_t{ axis, face_vertices(face_ids, we) } };
        }

        std::map<int, std::vector<glm::vec3>> vertex_normals;
        for (int face_id : face_ids) {
            const glm::vec3 normal = face_normal(face_id, we);
            for (int vertex_id : ordered_face_loop(face_id, we).vertices) {
                vertex_normals[vertex_id].push_back(normal);
            }
        }

        std::vector<move_target_t> targets;
        targets.reserve(vertex_normals.size());
        for (const auto& [vertex_id, normals] : vertex_normals) {
            targets.push_back({ average_face_normals(vertex_id, normals, we),{ vertex_id } });
        }
        return targets;
    }
}