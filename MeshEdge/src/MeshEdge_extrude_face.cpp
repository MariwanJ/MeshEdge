// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_extrude_face.h"
#include "MeshEdge_we.h"
#include <algorithm>
#include <stdexcept>
#include "MeshEdge.h"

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

static int next_item_id(const we_t& we) {
    int next_id = we.next_id;
    if (!we.vs.empty()) next_id = std::max(next_id, we.vs.rbegin()->first + 1);
    if (!we.es.empty()) next_id = std::max(next_id, we.es.rbegin()->first + 1);
    if (!we.fs.empty()) next_id = std::max(next_id, we.fs.rbegin()->first + 1);
    return next_id;
}

we_t rebuild_mesh(const we_t& source, const std::vector<face_input_t>& input_faces,
                  const std::map<int, glm::vec3>& added_positions, int next_id) {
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

    std::vector<glm::vec3> positions;
    positions.reserve(used_vertices.size());
    for (int vertex_id : used_vertices) {
        const auto added = added_positions.find(vertex_id);
        positions.push_back(added == added_positions.end()
                            ? source.vs.at(vertex_id).pos
                            : added->second);
    }

    std::vector<edge_name_t> hard_edges;
    for (int edge_id : source.he) {
        const edge_t& edge = source.es.at(edge_id);
        hard_edges.emplace_back(edge.vs, edge.ve);
    }

    we_t result = MeshEdge_we::build(faces_for_build, positions, hard_edges);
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

std::pair<we_t, std::set<int>> extrude_mesh(const std::set<int>& faces,
                                            const we_t& source) {
    if (faces.empty()) return { source,{} };
    for (int face_id : faces) {
        if (source.fs.find(face_id) == source.fs.end()) {
            throw std::out_of_range("selected face does not exist");
        }
    }

    std::map<int, std::set<int>> edge_faces;
    for (const auto& [face_id, face] : source.fs) {
        for (int edge_id : ordered_face_loop(face_id, source).edges) {
            edge_faces[edge_id].insert(face_id);
        }
    }

    std::set<int> boundary_edges;
    std::map<int, int> selected_face_by_edge;
    for (int face_id : faces) {
        for (int edge_id : ordered_face_loop(face_id, source).edges) {
            const std::set<int>& adjacent = edge_faces.at(edge_id);
            if (std::any_of(adjacent.begin(), adjacent.end(),
                            [&faces](int adjacent_face) { return faces.count(adjacent_face) == 0; })) {
                boundary_edges.insert(edge_id);
                selected_face_by_edge.emplace(edge_id, face_id);
            }
        }
    }

    int next_id = next_item_id(source);
    std::map<int, int> duplicate_vertices;
    for (int face_id : faces) {
        for (int vertex_id : ordered_face_loop(face_id, source).vertices) {
            if (duplicate_vertices.find(vertex_id) == duplicate_vertices.end()) {
                duplicate_vertices.emplace(vertex_id, next_id++);
            }
        }
    }

    std::vector<face_input_t> input_faces;
    for (const auto& [face_id, face] : source.fs) {
        const face_loop_t loop = ordered_face_loop(face_id, source);
        if (faces.count(face_id) == 0) {
            input_faces.push_back({ face_id, face.mat, loop.vertices });
        }
        else {
            std::vector<int> cap;
            cap.reserve(loop.vertices.size());
            for (int vertex_id : loop.vertices) {
                cap.push_back(duplicate_vertices.at(vertex_id));
            }
            input_faces.push_back({ face_id, face.mat, std::move(cap) });
        }
    }

    for (int edge_id : boundary_edges) {
        const edge_t& edge = source.es.at(edge_id);
        const int selected_face = selected_face_by_edge.at(edge_id);
        const int start = edge.lf == selected_face ? edge.ve : edge.vs;
        const int end = edge.lf == selected_face ? edge.vs : edge.ve;
        input_faces.push_back({ next_id++, source.fs.at(selected_face).mat,
            { start, end, duplicate_vertices.at(end), duplicate_vertices.at(start) } });
    }

    std::map<int, glm::vec3> added_positions;
    for (const auto& [original, duplicate] : duplicate_vertices) {
        added_positions.emplace(duplicate, source.vs.at(original).pos);
    }

    we_t result = rebuild_mesh(source, input_faces, added_positions, next_id);
    return { std::move(result), faces };
}

we_t MeshEdge_extrude_face::faces(const std::set<int>& faces, const we_t& source) {
    we_t result = source;
    for (int face_id : faces) {
        result = extrude_mesh({ face_id }, result).first;
    }
    return result;
}

std::pair<we_t, std::set<int>> MeshEdge_extrude_face::region(
    const std::set<int>& faces, const we_t& source) {
    if (faces.size() <= 1) {
        throw std::invalid_argument("region extrusion requires more than one face");
    }
    return extrude_mesh(faces, source);
}