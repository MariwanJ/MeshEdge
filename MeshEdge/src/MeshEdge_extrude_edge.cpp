// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_extrude_edge.h"

#include "MeshEdge_edge.h"
#include "MeshEdge_extrude_face.h"
#include "MeshEdge_face_cmd.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_vertex_cmd.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <map>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>
#include "MeshEdge.h"
constexpr float extrude_distance = 0.2f;
using graph_node_t = std::pair<int, int>;

namespace MeshEdge_extrude_edge {
    std::vector<int> vertex_star(int vertex, const we_t& we) {
        return MeshEdge_vertex::fold(
            [](int edge_id, int, const edge_t&, std::vector<int> edges) {
                edges.push_back(edge_id);
                return edges;
            }, std::vector<int>{}, vertex, we);
    }

    glm::vec3 face_normal(int face_id, const we_t& we) {
        const std::vector<int> vertices =
            MeshEdge_face_cmd::ordered_face_vertices(face_id, we);
        if (vertices.size() < 3) {
            throw std::invalid_argument("edge extrusion encountered a degenerate face");
        }

        glm::vec3 normal(0.0f);
        for (size_t i = 0; i < vertices.size(); ++i) {
            const glm::vec3& current = we.vs.at(vertices[i]).pos;
            const glm::vec3& next = we.vs.at(vertices[(i + 1) % vertices.size()]).pos;
            normal += glm::cross(current, next);
        }
        const float length = glm::length(normal);
        if (length <= 1.0e-8f) {
            throw std::invalid_argument("edge extrusion encountered a face with no normal");
        }
        return normal / length;
    }

    glm::vec3 new_vertex_position(int a, int b, int c, const glm::vec3& normal,
                                  const we_t& we) {
        const glm::vec3 a_pos = we.vs.at(a).pos;
        const glm::vec3 b_pos = we.vs.at(b).pos;
        const glm::vec3 c_pos = we.vs.at(c).pos;
        const glm::vec3 delta_a = a_pos - b_pos;
        const glm::vec3 delta_b = c_pos - b_pos;
        const float length_a = glm::length(delta_a);
        const float length_b = glm::length(delta_b);
        const glm::vec3 vec_a =
            length_a > 1.0e-8f ? delta_a / length_a : glm::vec3(0.0f);
        const glm::vec3 vec_b =
            length_b > 1.0e-8f ? delta_b / length_b : glm::vec3(0.0f);
        const glm::vec3 sum = vec_a + vec_b;
        const float sum_length = glm::length(sum);
        if (sum_length < 1.0e-6f) {
            return b_pos + glm::cross(vec_a, normal) * extrude_distance;
        }

        const glm::vec3 direction = sum / sum_length;
        const float sine = glm::length(glm::cross(vec_a, direction));
        if (sine < 1.0e-6f) {
            return b_pos + glm::cross(vec_a, normal) * extrude_distance;
        }
        return b_pos + direction * (extrude_distance / sine);
    }

    edge_t edge_between_vertices(int vertex_a, int vertex_b, int edge_a, int edge_b,
                                 const we_t& we) {
        for (int edge_id : { edge_a, edge_b }) {
            const auto found = we.es.find(edge_id);
            if (found == we.es.end()) continue;
            const edge_t& edge = found->second;
            if ((edge.vs == vertex_a && edge.ve == vertex_b) ||
                (edge.vs == vertex_b && edge.ve == vertex_a)) {
                return edge;
            }
        }
        throw std::logic_error("edge cut did not create an edge beside its selected vertex");
    }

    int face_between_vertices(int vertex_a, int vertex_b, int default_face,
                              const we_t& we) {
        const auto faces = MeshEdge_vertex::per_face(
            std::set<int>{ vertex_a, vertex_b }, we);
        std::set<int> common_faces;
        for (const auto& [face, vertices] : faces) {
            if (vertices.count(vertex_a) && vertices.count(vertex_b)) {
                common_faces.insert(face);
            }
        }
        if (common_faces.size() == 1) return *common_faces.begin();
        if (common_faces.count(default_face)) return default_face;
        throw std::logic_error("extrusion path vertices do not share the expected face");
    }

    we_t connect_inner(int current, const std::vector<int>& path,
                       const glm::vec3& normal, int default_face, we_t mesh) {
        size_t index = 0;
        while (path.size() - index >= 4) {
            const int a = path[index];
            const int b = path[index + 1];
            const int c = path[index + 2];
            const int face = face_between_vertices(current, b, default_face, mesh);
            auto [connected, new_face] =
                MeshEdge_vertex::force_connect(current, b, face, mesh);
            const int new_edge = connected.fs.at(new_face).edge;
            const glm::vec3 position = new_vertex_position(a, b, c, normal, connected);
            auto cut = MeshEdge_edge::fast_cut(new_edge, position, connected);
            mesh = std::move(cut.first);
            current = cut.second;
            ++index;
        }

        if (path.size() - index == 3) ++index;
        if (path.size() - index < 2) {
            throw std::logic_error("extrusion boundary path is incomplete");
        }
        const int last = path.back();
        const int face = face_between_vertices(current, last, default_face, mesh);
        return MeshEdge_vertex::force_connect(current, last, face, mesh).first;
    }

    we_t connect_graph(edge_graph_t& graph, int first_new_id, we_t mesh) {
        std::set<int> closed_faces;
        for (const std::vector<graph_node_t>& component : graph.components()) {
            std::set<int> vertices;
            std::vector<graph_node_t> new_vertices;
            for (const graph_node_t& node : component) {
                vertices.insert(node.first);
                if (node.first >= first_new_id) new_vertices.push_back(node);
            }
            if (vertices.size() == 1) continue;

            if (new_vertices.empty()) {
                closed_faces.insert(component.front().second);
                continue;
            }
            if (new_vertices.size() != 2) {
                throw std::logic_error("edge extrusion boundary has an unexpected number of endpoints");
            }

            std::vector<graph_node_t> path =
                graph.path(new_vertices[0], new_vertices[1]);
            if (path.empty()) path = graph.path(new_vertices[1], new_vertices[0]);
            if (path.size() < 2) {
                throw std::logic_error("edge extrusion could not trace a boundary path");
            }

            const int first_vertex = path.front().first;
            const int face = path.front().second;
            std::vector<int> remaining;
            remaining.reserve(path.size() - 1);
            for (size_t i = 1; i < path.size(); ++i) {
                remaining.push_back(path[i].first);
            }
            const glm::vec3 normal = face_normal(face, mesh);
            mesh = connect_inner(first_vertex, remaining, normal, face,
                                 std::move(mesh));
        }

        if (closed_faces.empty()) return mesh;

        mesh = MeshEdge_extrude_face::faces(closed_faces, mesh);
        for (int face_id : closed_faces) {
            if (!mesh.fs.count(face_id)) continue;
            const std::vector<int> vertices =
                MeshEdge_face_cmd::ordered_face_vertices(face_id, mesh);
            if (vertices.size() < 3) continue;
            const glm::vec3 normal = face_normal(face_id, mesh);
            const we_t original_mesh = mesh;
            for (size_t i = 0; i < vertices.size(); ++i) {
                const int previous = vertices[(i + vertices.size() - 1) % vertices.size()];
                const int current = vertices[i];
                const int next = vertices[(i + 1) % vertices.size()];
                mesh.vs.at(current).pos =
                    new_vertex_position(previous, current, next, normal, original_mesh);
            }
        }
        return mesh;
    }

    std::pair<we_t, std::set<int>> extrude_edges(const std::set<int>& selected,
                                                 const we_t& source) {
        if (selected.empty()) return { source,{} };
        edge_graph_t graph;
        std::set<int> original_vertices;
        for (int edge_id : selected) {
            const edge_t& edge = source.es.at(edge_id);
            graph.add_edge(edge);
            original_vertices.insert(edge.vs);
            original_vertices.insert(edge.ve);
        }

        const int first_new_id = source.next_id;
        we_t mesh = source;
        for (int vertex : original_vertices) {
            const glm::vec3 center = mesh.vs.at(vertex).pos;
            const std::vector<int> star = vertex_star(vertex, mesh);
            for (int edge_id : star) {
                if (selected.count(edge_id)) continue;
                const auto existing = mesh.es.find(edge_id);
                if (existing == mesh.es.end()) continue;

                auto cut = MeshEdge_edge::fast_cut(edge_id, mesh);
                mesh = std::move(cut.first);
                const int new_vertex = cut.second;
                const edge_t segment =
                    edge_between_vertices(vertex, new_vertex, edge_id, new_vertex, mesh);
                graph.add_edge(segment);

                const glm::vec3 direction = mesh.vs.at(new_vertex).pos - center;
                const float length = glm::length(direction);
                if (length >= extrude_distance) {
                    mesh.vs.at(new_vertex).pos =
                        center + direction * (extrude_distance / length);
                }
            }
        }

        mesh = connect_graph(graph, first_new_id, std::move(mesh));
        return { std::move(mesh), std::move(original_vertices) };
    }

    st_t extrude(const std::string& direction,
                 const st_t& state) {
        (void)direction;
        if (state.selmode != "edge") {
            throw std::invalid_argument("edge extrusion requires edge selection mode");
        }

        st_t extruded = state;
        for (const selection_item_t& selection : state.sel) {
            if (selection.second.empty()) continue;
            shape_t& shape = extruded.shapes.at(selection.first);
            shape.sh = extrude_edges(selection.second, shape.sh).first;
        }
        extruded.saved = false;
        return extruded;
    }

    std::pair<st_t, edge_bevel_setup_t> bevel_setup(const st_t& state) {
        if (state.selmode != "edge") {
            throw std::invalid_argument("edge bevel requires edge selection mode");
        }

        st_t prepared = state;
        std::vector<bevel_shape_data_t> data;
        for (const selection_item_t& selection : state.sel) {
            if (selection.second.empty()) continue;
            const we_t& original = state.shapes.at(selection.first).sh;
            auto [extruded, original_vertices] =
                extrude_edges(selection.second, original);

            std::set<int> selected_faces;
            for (int edge_id : selection.second) {
                const edge_t& edge = extruded.es.at(edge_id);
                selected_faces.insert(edge.lf);
                selected_faces.insert(edge.rf);
            }
            we_t dissolved = MeshEdge_edge::dissolve_edges(selection.second, extruded);
            prepared.shapes.at(selection.first).sh = dissolved;
            data.push_back({ selection.first, std::move(original_vertices),
                             std::move(selected_faces), std::move(dissolved) });
        }

        st_t collapse_state = prepared;
        collapse_state.selmode = "vertex";
        collapse_state.sel.clear();
        for (const bevel_shape_data_t& shape_data : data) {
            if (!shape_data.original_vertices.empty()) {
                collapse_state.sel.emplace_back(shape_data.shape_id,
                                                shape_data.original_vertices);
            }
        }
        st_t collapsed = MeshEdge_vertex_cmd::collapse(collapse_state);
        collapsed.selmode = "face";
        collapsed.sel.clear();

        edge_bevel_setup_t setup;
        for (const bevel_shape_data_t& shape_data : data) {
            we_t& result_mesh = collapsed.shapes.at(shape_data.shape_id).sh;
            std::set<int> valid_faces;
            for (int face_id : shape_data.selected_faces) {
                if (result_mesh.fs.count(face_id)) valid_faces.insert(face_id);
            }
            if (!valid_faces.empty()) {
                collapsed.sel.emplace_back(shape_data.shape_id, std::move(valid_faces));
            }

            edge_bevel_shape_setup_t shape_setup;
            shape_setup.shape_id = shape_data.shape_id;
            std::map<int, std::vector<glm::vec3>> direction_candidates;
            for (int vertex : shape_data.original_vertices) {
                if (!shape_data.dissolved_mesh.vs.count(vertex)) continue;
                const glm::vec3 center =
                    shape_data.dissolved_mesh.vs.at(vertex).pos;
                for (int edge_id : vertex_star(vertex, shape_data.dissolved_mesh)) {
                    const edge_t& edge = shape_data.dissolved_mesh.es.at(edge_id);
                    const int neighbor = MeshEdge_vertex::other(vertex, edge);
                    if (!result_mesh.vs.count(neighbor)) continue;

                    const glm::vec3 direction =
                        (shape_data.dissolved_mesh.vs.at(neighbor).pos - center) /
                        extrude_distance;
                    std::vector<glm::vec3>& candidates =
                        direction_candidates[neighbor];
                    const bool duplicate = std::any_of(
                        candidates.begin(), candidates.end(),
                        [&direction](const glm::vec3& candidate) {
                            return candidate.x == direction.x &&
                                candidate.y == direction.y &&
                                candidate.z == direction.z;
                        });
                    if (!duplicate) candidates.push_back(direction);
                    result_mesh.vs.at(neighbor).pos = center;
                }
            }
            for (const auto& [vertex, candidates] : direction_candidates) {
                glm::vec3 direction(0.0f);
                for (const glm::vec3& candidate : candidates) direction += candidate;
                shape_setup.directions.emplace(vertex, direction);
            }
            if (!shape_setup.directions.empty()) {
                setup.shapes.push_back(std::move(shape_setup));
            }
        }

        collapsed.saved = false;
        return { std::move(collapsed), std::move(setup) };
    }

    st_t apply_bevel_delta(const edge_bevel_setup_t& setup,
                           double delta,
                           const st_t& original_state) {
        if (!std::isfinite(delta)) {
            throw std::invalid_argument("edge bevel distance must be finite");
        }
        const float amount = static_cast<float>(std::max(0.0, delta));
        st_t beveled = original_state;
        for (const edge_bevel_shape_setup_t& shape_setup : setup.shapes) {
            shape_t& shape = beveled.shapes.at(shape_setup.shape_id);
            const shape_t& original = original_state.shapes.at(shape_setup.shape_id);
            for (const auto& [vertex, direction] : shape_setup.directions) {
                shape.sh.vs.at(vertex).pos =
                    original.sh.vs.at(vertex).pos + direction * amount;
            }
        }
        beveled.saved = false;
        return beveled;
    }
}