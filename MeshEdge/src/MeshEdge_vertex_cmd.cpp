// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_vertex_cmd.h"

#include "MeshEdge_edge.h"
#include "MeshEdge_face_cmd.h"
#include "MeshEdge_move.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

constexpr float extrude_distance = 0.2f;
namespace MeshEdge_vertex_cmd {
    glm::vec3 normalize_or_zero(const glm::vec3& vector) {
        const float length = glm::length(vector);
        return length > std::numeric_limits<float>::epsilon()
            ? vector / length
            : glm::vec3(0.0f);
    }

    glm::vec3 plane_normal(const glm::vec3& plane) {
        const float abs_x = std::abs(plane.x);
        const float abs_y = std::abs(plane.y);
        const float abs_z = std::abs(plane.z);
        if (abs_x >= abs_y && abs_x >= abs_z) return { plane.x >= 0.0f ? 1.0f : -1.0f, 0.0f, 0.0f };
        if (abs_y >= abs_z) return { 0.0f, plane.y >= 0.0f ? 1.0f : -1.0f, 0.0f };
        return { 0.0f, 0.0f, plane.z >= 0.0f ? 1.0f : -1.0f };
    }

    we_t extrude_vertices(const std::set<int>& vertices, we_t& source) {
        we_t updated = source;
        for (int vertex_id : vertices) {
            if (!updated.vs.count(vertex_id)) continue;
            const glm::vec3 center = updated.vs.at(vertex_id).pos;
            const std::vector<std::pair<int, int>> incident = MeshEdge_vertex::fold(
                [](int edge_id, int face_id, const edge_t&,
                   std::vector<std::pair<int, int>> edges) {
                       edges.emplace_back(edge_id, face_id);
                       return edges;
                }, std::vector<std::pair<int, int>>{}, vertex_id, updated);
            std::map<int, std::pair<int, int>> cuts;

            for (const auto& [edge_id, face_id] : incident) {
                const edge_t edge = updated.es.at(edge_id);
                const int other_vertex = MeshEdge_vertex::other(vertex_id, edge);

                const glm::vec3 neighbor = updated.vs.at(other_vertex).pos;
                const glm::vec3 direction = normalize_or_zero(neighbor - center);
                const float neighbor_distance = glm::length(neighbor - center);
                const float distance = neighbor_distance < extrude_distance + 0.25f
                    ? neighbor_distance * 0.5f
                    : extrude_distance;
                const glm::vec3 position = center + direction * distance;
                auto result = MeshEdge_edge::fast_cut(edge_id, position, updated);
                updated = std::move(result.first);
                cuts.emplace(result.second, std::make_pair(face_id, edge_id));
            }

            std::map<int, std::set<int>> face_vertices;
            for (const auto& [new_vertex, face_edge] : cuts) {
                face_vertices[face_edge.first].insert(new_vertex);
            }
            for (const auto& [face, new_vertices] : face_vertices) {
                updated = MeshEdge_vertex::connect(face, new_vertices, updated);
            }
        }
        return updated;
    }

    std::vector<vertex_star_entry_t> vertex_star(int vertex, const we_t& mesh) {
        std::vector<vertex_star_entry_t> star = MeshEdge_vertex::fold(
            [vertex](int edge_id, int face_id, const edge_t& edge,
                     std::vector<vertex_star_entry_t> entries) {
                         entries.push_back({ edge_id, face_id, edge,
                                             MeshEdge_vertex::other(vertex, edge) });
                         return entries;
            }, std::vector<vertex_star_entry_t>{}, vertex, mesh);
        std::reverse(star.begin(), star.end());
        return star;
    }

    glm::vec3 MeshEdge_vertex_cmd::normalized_cross(const glm::vec3& first, const glm::vec3& second) {
        const glm::vec3 cross = glm::cross(first, second);
        const float length = glm::length(cross);
        return length > std::numeric_limits<float>::epsilon()
            ? cross / length
            : glm::vec3(0.0f);
    }

    bool same_or_opposite(const glm::vec3& first, const glm::vec3& second) {
        return glm::length(first - second) < 1.0e-5f ||
            glm::length(first + second) < 1.0e-5f;
    }

    std::vector<int> incident_faces(int vertex, const we_t& mesh) {
        const std::set<int> faces = MeshEdge_vertex::fold(
            [](int, int face_id, const edge_t&, std::set<int> result) {
                result.insert(face_id);
                return result;
            }, std::set<int>{}, vertex, mesh);
        return { faces.begin(), faces.end() };
    }

    we_t collapse_vertex(int vertex, const we_t& source,
                         std::set<int>& selected_faces, const st_t& state,
                         int shape_id) {
        const auto vertex_it = source.vs.find(vertex);
        if (vertex_it == source.vs.end()) return source;

        const edge_t& incident = source.es.at(vertex_it->second.edge);
        const bool winged =
            (incident.vs == vertex && incident.ltsu == incident.rtpr) ||
            (incident.ve == vertex && incident.rtsu == incident.ltpr);
        if (winged) return MeshEdge_vertex::dissolve(vertex, source);

        const std::vector<vertex_star_entry_t> star = vertex_star(vertex, source);
        if (star.empty()) return source;

        std::vector<int> edge_ids;
        std::vector<int> neighbors;
        edge_ids.reserve(star.size());
        neighbors.reserve(star.size());
        for (const vertex_star_entry_t& entry : star) {
            edge_ids.push_back(entry.edge_id);
            neighbors.push_back(entry.neighbor);
        }

        we_t connected = source;
        if (neighbors.size() >= 3) {
            std::vector<std::pair<float, int>> closest;
            closest.reserve(neighbors.size());
            const glm::vec3 removed_position = source.vs.at(vertex).pos;
            for (int neighbor : neighbors) {
                closest.emplace_back(
                    glm::distance(removed_position, source.vs.at(neighbor).pos),
                    neighbor);
            }
            std::sort(closest.begin(), closest.end());
            std::vector<int> ordered_neighbors;
            ordered_neighbors.reserve(closest.size());
            for (const auto& [distance, neighbor] : closest) {
                (void)distance;
                ordered_neighbors.push_back(neighbor);
            }

            const glm::vec3 plane_origin =
                source.vs.at(ordered_neighbors[0]).pos;
            const glm::vec3 plane_first =
                source.vs.at(ordered_neighbors[1]).pos - plane_origin;
            const glm::vec3 plane_second =
                source.vs.at(ordered_neighbors[2]).pos - plane_origin;
            const glm::vec3 reference_normal =
                normalized_cross(plane_first, plane_second);
            std::vector<int> coplanar{
                ordered_neighbors[0], ordered_neighbors[1], ordered_neighbors[2]
            };
            bool all_coplanar = true;
            for (size_t i = 3; i < ordered_neighbors.size(); ++i) {
                const glm::vec3 candidate =
                    source.vs.at(ordered_neighbors[i]).pos - plane_origin;
                const glm::vec3 candidate_normal =
                    normalized_cross(plane_first, candidate);
                if (same_or_opposite(reference_normal, candidate_normal)) {
                    coplanar.push_back(ordered_neighbors[i]);
                }
                else {
                    all_coplanar = false;
                }
            }

            if (!all_coplanar) {
                for (size_t i = 0; i < coplanar.size(); ++i) {
                    const int first_vertex = coplanar[i];
                    const int second_vertex =
                        coplanar[(i + 1) % coplanar.size()];
                    const std::map<int, std::set<int>> face_vertices =
                        MeshEdge_vertex::per_face(
                            std::set<int>{ first_vertex, second_vertex }, connected);
                    for (const auto& [face_id, vertices] : face_vertices) {
                        connected = MeshEdge_vertex::connect(
                            face_id, vertices, connected);
                    }
                }
            }
        }

        for (int face_id : incident_faces(vertex, connected)) {
            selected_faces.insert(face_id);
        }

        st_t edge_state = state;
        edge_state.selmode = "edge";
        edge_state.sel = { selection_item_t{
            shape_id, std::set<int>(edge_ids.begin(), edge_ids.end()) } };
        edge_state.shapes.at(shape_id).sh = std::move(connected);
        edge_state = MeshEdge_edge::dissolve(edge_state);
        return edge_state.shapes.at(shape_id).sh;
    }

    st_t flatten(const glm::vec3& plane_normal_input, const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("flatten requires vertex selection mode");
        }

        st_t updated = state;
        const glm::vec3 normal = plane_normal(plane_normal_input);
        for (const selection_item_t& selection : state.sel) {
            if (selection.second.size() < 2) continue;
            shape_t& shape = updated.shapes.at(selection.first);
            const glm::vec3 center = MeshEdge_vertex::center(selection.second, shape.sh);
            for (int vertex_id : selection.second) {
                glm::vec3& position = shape.sh.vs.at(vertex_id).pos;
                const glm::vec3 to_center = center - position;
                position += normal * glm::dot(to_center, normal);
            }
        }
        updated.saved = false;
        return updated;
    }

    st_t extrude(const std::string& direction, const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("vertex extrude requires vertex selection mode");
        }

        st_t extruded = state;
        std::vector<selection_item_t> extruded_selection;
        for (const selection_item_t& item : state.sel) {
            shape_t& shape = extruded.shapes.at(item.first);
            std::set<int> old_vertices;
            for (const auto& [vertex_id, vertex] : shape.sh.vs) {
                (void)vertex;
                old_vertices.insert(vertex_id);
            }
            shape.sh = extrude_vertices(item.second, shape.sh);
            std::set<int> extruded_vertices;
            for (const auto& [vertex_id, vertex] : shape.sh.vs) {
                (void)vertex;
                if (old_vertices.count(vertex_id) == 0) extruded_vertices.insert(vertex_id);
            }
            if (!extruded_vertices.empty()) {
                extruded_selection.emplace_back(item.first, std::move(extruded_vertices));
            }
        }
        extruded.sel = std::move(extruded_selection);
        extruded.selmode = "vertex";
        extruded.drag = direction;
        return extruded;
    }

    std::pair<st_t, bevel_setup_t> bevel_setup(const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("bevel requires vertex selection mode");
        }

        st_t beveled = state;
        beveled.selmode = "face";
        beveled.sel.clear();
        bevel_setup_t setup;
        setup.maximum_distance = std::numeric_limits<double>::max();

        for (const selection_item_t& selection : state.sel) {
            const we_t& original_mesh = state.shapes.at(selection.first).sh;
            we_t& mesh = beveled.shapes.at(selection.first).sh;
            std::set<int> selected_faces;
            bevel_shape_setup_t shape_setup;
            shape_setup.shape_id = selection.first;

            for (int vertex_id : selection.second) {
                if (!mesh.vs.count(vertex_id)) continue;
                const std::vector<vertex_star_entry_t> star =
                    vertex_star(vertex_id, mesh);
                if (star.size() < 3) continue;

                const glm::vec3 original_position = mesh.vs.at(vertex_id).pos;
                bool adjacent_selection = false;
                for (const vertex_star_entry_t& entry : vertex_star(vertex_id, original_mesh)) {
                    if (selection.second.count(entry.neighbor)) {
                        adjacent_selection = true;
                        break;
                    }
                }

                const int inner_face_id = mesh.next_id++;
                auto [ids, allocated_mesh] =
                    MeshEdge_we::new_wrap_range(static_cast<int>(star.size()), 2, mesh);
                mesh = std::move(allocated_mesh);
                std::vector<int> edge_ids = ids;

                const vtx_t original_vertex = mesh.vs.at(vertex_id);
                mesh.vs.erase(vertex_id);
                std::vector<int> ids_for_vertices = ids;
                for (size_t i = 0; i < star.size(); ++i) {
                    const int new_vertex_id = MeshEdge_we::id(0, ids_for_vertices);
                    vtx_t new_vertex = original_vertex;
                    new_vertex.edge = new_vertex_id + 1;
                    mesh.vs.emplace(new_vertex_id, std::move(new_vertex));
                    ids_for_vertices = MeshEdge_we::bump_id(ids_for_vertices);
                }

                for (const vertex_star_entry_t& entry : star) {
                    const int previous_vertex = MeshEdge_we::id(0, ids);
                    const int previous_edge = MeshEdge_we::id(1, ids);
                    const int first_vertex = MeshEdge_we::id(2, ids);
                    const int inner_edge = MeshEdge_we::id(3, ids);
                    const int second_vertex = MeshEdge_we::id(4, ids);
                    const int next_edge = MeshEdge_we::id(5, ids);

                    const edge_t& original_edge = mesh.es.at(entry.edge_id);
                    edge_t updated_edge = original_edge;
                    edge_t bevel_edge = original_edge;
                    glm::vec3 direction =
                        mesh.vs.at(entry.neighbor).pos - original_position;

                    if (original_edge.vs == vertex_id &&
                        original_edge.rf == entry.face_id) {
                        updated_edge.vs = first_vertex;
                        updated_edge.rtpr = inner_edge;
                        updated_edge.ltsu = previous_edge;
                        bevel_edge.vs = second_vertex;
                        bevel_edge.ve = first_vertex;
                        bevel_edge.lf = inner_face_id;
                        bevel_edge.rtsu = entry.edge_id;
                        bevel_edge.ltpr = previous_edge;
                        bevel_edge.ltsu = next_edge;
                    }
                    else if (original_edge.vs == vertex_id) {
                        updated_edge.vs = first_vertex;
                        updated_edge.rtpr = inner_edge;
                        updated_edge.ltsu = next_edge;
                        bevel_edge.vs = previous_vertex;
                        bevel_edge.ve = first_vertex;
                        bevel_edge.lf = inner_face_id;
                        bevel_edge.rtsu = entry.edge_id;
                        bevel_edge.ltpr = next_edge;
                        bevel_edge.ltsu = previous_edge;
                    }
                    else if (original_edge.ve == vertex_id &&
                             original_edge.lf == entry.face_id) {
                        updated_edge.ve = first_vertex;
                        updated_edge.ltpr = inner_edge;
                        updated_edge.rtsu = previous_edge;
                        bevel_edge.vs = first_vertex;
                        bevel_edge.ve = second_vertex;
                        bevel_edge.rf = inner_face_id;
                        bevel_edge.ltsu = entry.edge_id;
                        bevel_edge.rtpr = previous_edge;
                        bevel_edge.rtsu = next_edge;
                    }
                    else if (original_edge.ve == vertex_id) {
                        updated_edge.ve = first_vertex;
                        updated_edge.ltpr = inner_edge;
                        updated_edge.rtsu = next_edge;
                        bevel_edge.vs = first_vertex;
                        bevel_edge.ve = previous_vertex;
                        bevel_edge.rf = inner_face_id;
                        bevel_edge.ltsu = entry.edge_id;
                        bevel_edge.rtpr = next_edge;
                        bevel_edge.rtsu = previous_edge;
                    }
                    else {
                        throw std::logic_error("vertex bevel encountered an unrelated edge");
                    }

                    if (adjacent_selection) direction *= 0.5f;
                    const float length = glm::length(direction);
                    setup.maximum_distance =
                        std::min(setup.maximum_distance, static_cast<double>(length));
                    shape_setup.targets.push_back({
                        first_vertex,
                        length > std::numeric_limits<float>::epsilon()
                            ? direction / length
                            : glm::vec3(0.0f)
                                                  });
                    mesh.es.at(entry.edge_id) = std::move(updated_edge);
                    mesh.es.emplace(inner_edge, std::move(bevel_edge));
                    ids = MeshEdge_we::bump_id(ids);
                }

                face_t inner_face{};
                inner_face.edge = MeshEdge_we::id(1, edge_ids);
                mesh.fs.emplace(inner_face_id, inner_face);
                selected_faces.insert(inner_face_id);
            }

            if (!selected_faces.empty()) {
                beveled.sel.emplace_back(selection.first, std::move(selected_faces));
            }
            if (!shape_setup.targets.empty()) {
                setup.shapes.push_back(std::move(shape_setup));
            }
        }

        if (setup.maximum_distance == std::numeric_limits<double>::max()) {
            setup.maximum_distance = 0.0;
        }
        beveled.saved = false;
        return { std::move(beveled), std::move(setup) };
    }

    st_t apply_bevel_delta(const bevel_setup_t& setup, double delta,
                           const st_t& original_state) {
        if (!std::isfinite(delta)) {
            throw std::invalid_argument("bevel drag delta must be finite");
        }

        const double amount = std::clamp(delta, 0.0, setup.maximum_distance);
        st_t beveled = original_state;
        for (const bevel_shape_setup_t& shape_setup : setup.shapes) {
            shape_t& shape = beveled.shapes.at(shape_setup.shape_id);
            const shape_t& original = original_state.shapes.at(shape_setup.shape_id);
            for (const bevel_target_t& target : shape_setup.targets) {
                shape.sh.vs.at(target.vertex_id).pos =
                    original.sh.vs.at(target.vertex_id).pos +
                    target.direction * static_cast<float>(amount);
            }
        }
        beveled.saved = false;
        return beveled;
    }

    st_t connect(const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("vertex connect requires vertex selection mode");
        }

        st_t connected = state;
        for (const selection_item_t& selection : state.sel) {
            shape_t& shape = connected.shapes.at(selection.first);
            const std::map<int, std::set<int>> per_face =
                MeshEdge_vertex::per_face(selection.second, shape.sh);
            for (const auto& [face, vertices] : per_face) {
                if (vertices.size() >= 2) {
                    shape.sh = MeshEdge_vertex::connect(face, vertices, shape.sh);
                }
            }
        }
        connected.saved = false;
        return connected;
    }

    st_t collapse(const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("collapse requires vertex selection mode");
        }

        st_t collapsed = state;
        collapsed.selmode = "face";
        collapsed.sel.clear();

        for (const selection_item_t& selection : state.sel) {
            we_t mesh = state.shapes.at(selection.first).sh;
            std::set<int> selected_faces;
            for (int vertex_id : selection.second) {
                mesh = collapse_vertex(vertex_id, mesh, selected_faces,
                                       collapsed, selection.first);
                collapsed.shapes.at(selection.first).sh = mesh;
            }

            std::set<int> valid_faces;
            for (int face_id : selected_faces) {
                if (mesh.fs.count(face_id)) valid_faces.insert(face_id);
            }
            if (!valid_faces.empty()) {
                collapsed.sel.emplace_back(selection.first, std::move(valid_faces));
            }
            collapsed.shapes.at(selection.first).sh = std::move(mesh);
        }

        collapsed.saved = false;
        return collapsed;
    }

    tighten_setup_t tighten_setup(const st_t& state) {
        if (state.selmode != "vertex") {
            throw std::invalid_argument("tighten requires vertex selection mode");
        }

        tighten_setup_t setup;
        for (const selection_item_t& selection : state.sel) {
            const shape_t& shape = state.shapes.at(selection.first);
            tighten_shape_setup_t shape_setup;
            shape_setup.shape_id = selection.first;
            for (int vertex_id : selection.second) {
                const glm::vec3 position = MeshEdge_vertex::pos(vertex_id, shape.sh);
                std::set<int> neighbors;
                for (const auto& [edge_id, edge] : shape.sh.es) {
                    if (edge.vs == vertex_id) neighbors.insert(edge.ve);
                    else if (edge.ve == vertex_id) neighbors.insert(edge.vs);
                }
                if (neighbors.empty()) continue;
                glm::vec3 center(0.0f);
                for (int neighbor : neighbors) center += MeshEdge_vertex::pos(neighbor, shape.sh);
                center /= static_cast<float>(neighbors.size());
                shape_setup.targets.push_back({ center - position,{ vertex_id } });
            }
            if (!shape_setup.targets.empty()) setup.shapes.push_back(std::move(shape_setup));
        }
        return setup;
    }

    st_t tighten(const st_t& state) {
        if (state.selmode != "vertex") return state;
        st_t tightened = state;
        const tighten_setup_t setup = tighten_setup(state);
        return apply_tighten_delta(setup, 1.0, state);
    }

    st_t apply_tighten_delta(const tighten_setup_t& setup,
                             double delta,
                             const st_t& original_state) {
        if (!std::isfinite(delta)) {
            throw std::invalid_argument("tighten delta must be finite");
        }

        st_t updated = original_state;
        for (const tighten_shape_setup_t& shape_setup : setup.shapes) {
            shape_t& shape = updated.shapes.at(shape_setup.shape_id);
            const shape_t& original = original_state.shapes.at(shape_setup.shape_id);
            for (const move_target_t& target : shape_setup.targets) {
                for (int vertex_id : target.vertices) {
                    shape.sh.vs.at(vertex_id).pos =
                        original.sh.vs.at(vertex_id).pos +
                        target.vector * static_cast<float>(delta);
                }
            }
        }
        updated.saved = false;
        return updated;
    }
}