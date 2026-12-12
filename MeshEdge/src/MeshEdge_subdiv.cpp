// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#include "MeshEdge.h"
#include "MeshEdge_subdiv.h"
#include "MeshEdge_we.h"
#include <algorithm>
#include <stdexcept>

namespace {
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

    int next_item_id(const we_t& we) {
        int next_id = we.next_id;
        if (!we.vs.empty()) next_id = std::max(next_id, we.vs.rbegin()->first + 1);
        if (!we.es.empty()) next_id = std::max(next_id, we.es.rbegin()->first + 1);
        if (!we.fs.empty()) next_id = std::max(next_id, we.fs.rbegin()->first + 1);
        return next_id;
    }

    we_t rebuild_mesh(const we_t& source, const std::vector<face_input_t>& input_faces,
                      const std::map<int, glm::vec3>& positions,
                      const std::vector<edge_name_t>& hard_edges, int next_id) {
        if (input_faces.empty()) {
            we_t empty;
            empty.first_id = source.first_id;
            empty.next_id = next_id;
            return empty;
        }

        faces_t faces_for_build;
        std::vector<int> requested_face_ids;
        std::set<int> used_vertices;
        for (const face_input_t& face : input_faces) {
            faces_for_build.emplace_back(face.material, face.vertices);
            requested_face_ids.push_back(face.id);
            used_vertices.insert(face.vertices.begin(), face.vertices.end());
        }

        std::vector<glm::vec3> ordered_positions;
        ordered_positions.reserve(used_vertices.size());
        for (int vertex_id : used_vertices) {
            const auto position = positions.find(vertex_id);
            ordered_positions.push_back(position == positions.end()
                                        ? source.vs.at(vertex_id).pos
                                        : position->second);
        }

        we_t result = MeshEdge_we::build(faces_for_build, ordered_positions, hard_edges);
        std::map<int, int> face_id_map;
        for (size_t i = 0; i < requested_face_ids.size(); ++i) {
            face_id_map.emplace(static_cast<int>(i), requested_face_ids[i]);
        }

        std::map<int, face_t> remapped_faces;
        for (const auto& [face_id, face] : result.fs) {
            remapped_faces.emplace(face_id_map.at(face_id), face);
        }
        for (auto& [edge_id, edge] : result.es) {
            edge.lf = face_id_map.at(edge.lf);
            edge.rf = face_id_map.at(edge.rf);
        }
        result.fs = std::move(remapped_faces);
        result.first_id = source.first_id;
        result.next_id = next_id;
        return result;
    }
}

we_t MeshEdge_subdiv::smooth(const we_t& source) {
    std::set<int> faces;
    std::set<int> vertices;
    std::set<int> edges;
    for (const auto& [face_id, face] : source.fs) faces.insert(face_id);
    for (const auto& [vertex_id, vertex] : source.vs) vertices.insert(vertex_id);
    for (const auto& [edge_id, edge] : source.es) edges.insert(edge_id);
    return smooth(faces, faces, vertices, edges, source.he, source);
}

we_t MeshEdge_subdiv::smooth(const std::set<int>& all_faces,
                          const std::set<int>& faces,
                          const std::set<int>& vertices,
                          const std::set<int>& edges,
                          const std::set<int>& hard_edges,
                          const we_t& source) {
    for (int face_id : all_faces) {
        if (source.fs.find(face_id) == source.fs.end()) {
            throw std::out_of_range("subdivision face does not exist");
        }
    }
    for (int face_id : faces) {
        if (source.fs.find(face_id) == source.fs.end()) {
            throw std::out_of_range("subdivision face does not exist");
        }
    }
    for (int vertex_id : vertices) {
        if (source.vs.find(vertex_id) == source.vs.end()) {
            throw std::out_of_range("subdivision vertex does not exist");
        }
    }
    for (int edge_id : edges) {
        if (source.es.find(edge_id) == source.es.end()) {
            throw std::out_of_range("subdivision edge does not exist");
        }
    }
    for (int edge_id : hard_edges) {
        if (source.es.find(edge_id) == source.es.end()) {
            throw std::out_of_range("hard subdivision edge does not exist");
        }
    }

    std::map<int, glm::vec3> face_points;
    for (int face_id : all_faces) {
        const std::vector<int>& face_vertices = ordered_face_loop(face_id, source).vertices;
        if (face_vertices.empty()) throw std::invalid_argument("cannot smooth an empty face");
        glm::vec3 center(0.0f);
        for (int vertex_id : face_vertices) center += source.vs.at(vertex_id).pos;
        face_points.emplace(face_id, center / static_cast<float>(face_vertices.size()));
    }

    int next_id = next_item_id(source);
    std::map<int, int> edge_point_ids;
    std::map<int, glm::vec3> new_positions;
    for (int edge_id : edges) {
        const edge_t& edge = source.es.at(edge_id);
        const glm::vec3& start = source.vs.at(edge.vs).pos;
        const glm::vec3& end = source.vs.at(edge.ve).pos;
        glm::vec3 point;
        if (hard_edges.count(edge_id) != 0) {
            point = (start + end) * 0.5f;
        }
        else {
            point = (start + end + face_points.at(edge.lf) + face_points.at(edge.rf)) * 0.25f;
        }
        edge_point_ids.emplace(edge_id, next_id);
        new_positions.emplace(next_id, point);
        ++next_id;
    }

    std::map<int, int> face_point_ids;
    for (int face_id : faces) {
        face_point_ids.emplace(face_id, next_id);
        new_positions.emplace(next_id, face_points.at(face_id));
        ++next_id;
    }

    std::map<int, std::set<int>> vertex_edges;
    std::map<int, std::set<int>> vertex_faces;
    for (const auto& [face_id, face] : source.fs) {
        const face_loop_t loop = ordered_face_loop(face_id, source);
        for (int vertex_id : loop.vertices) vertex_faces[vertex_id].insert(face_id);
        for (int edge_id : loop.edges) {
            const edge_t& edge = source.es.at(edge_id);
            vertex_edges[edge.vs].insert(edge_id);
            vertex_edges[edge.ve].insert(edge_id);
        }
    }

    for (int vertex_id : vertices) {
        const glm::vec3 original = source.vs.at(vertex_id).pos;
        const std::set<int>& incident_edges = vertex_edges[vertex_id];
        if (incident_edges.empty()) continue;

        std::vector<glm::vec3> hard_neighbors;
        glm::vec3 point_sum(0.0f);
        for (int edge_id : incident_edges) {
            const edge_t& edge = source.es.at(edge_id);
            const int other_vertex = edge.vs == vertex_id ? edge.ve : edge.vs;
            point_sum += source.vs.at(other_vertex).pos;
            if (hard_edges.count(edge_id) != 0) {
                hard_neighbors.push_back(source.vs.at(other_vertex).pos);
            }
        }
        const auto incident_faces = vertex_faces.find(vertex_id);
        if (incident_faces != vertex_faces.end()) {
            for (int face_id : incident_faces->second) {
                const auto point = face_points.find(face_id);
                if (point != face_points.end()) point_sum += point->second;
            }
        }

        glm::vec3 smoothed = original;
        if (hard_neighbors.size() == 2) {
            smoothed = (original * 6.0f + hard_neighbors[0] + hard_neighbors[1]) / 8.0f;
        }
        else if (hard_neighbors.size() < 2) {
            const float degree = static_cast<float>(incident_edges.size());
            smoothed = point_sum / (degree * degree) +
                original * ((degree - 2.0f) / degree);
        }
        new_positions[vertex_id] = smoothed;
    }

    std::vector<face_input_t> input_faces;
    for (const auto& [face_id, face] : source.fs) {
        const face_loop_t loop = ordered_face_loop(face_id, source);
        if (faces.count(face_id) == 0) {
            std::vector<int> split_loop;
            for (size_t i = 0; i < loop.vertices.size(); ++i) {
                split_loop.push_back(loop.vertices[i]);
                const auto edge_point = edge_point_ids.find(loop.edges[i]);
                if (edge_point != edge_point_ids.end()) split_loop.push_back(edge_point->second);
            }
            input_faces.push_back({ face_id, face.mat, std::move(split_loop) });
            continue;
        }

        for (size_t i = 0; i < loop.vertices.size(); ++i) {
            const int new_face_id = next_id++;
            const int previous_edge = loop.edges[(i + loop.edges.size() - 1) % loop.edges.size()];
            const int next_edge = loop.edges[i];
            input_faces.push_back({ new_face_id, face.mat,
                { loop.vertices[i], edge_point_ids.at(next_edge), face_point_ids.at(face_id),
                  edge_point_ids.at(previous_edge) } });
        }
    }

    std::vector<edge_name_t> resulting_hard_edges;
    for (int edge_id : hard_edges) {
        const edge_t& edge = source.es.at(edge_id);
        const auto point = edge_point_ids.find(edge_id);
        if (point == edge_point_ids.end()) {
            resulting_hard_edges.emplace_back(edge.vs, edge.ve);
        }
        else {
            resulting_hard_edges.emplace_back(edge.vs, point->second);
            resulting_hard_edges.emplace_back(point->second, edge.ve);
        }
    }

    return rebuild_mesh(source, input_faces, new_positions, resulting_hard_edges, next_id);
}