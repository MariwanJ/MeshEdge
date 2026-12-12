// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_face_cmd.h"
#include "MeshEdge_edge.h"
#include "MeshEdge_sel.h"
#include "MeshEdge_subdiv.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"
#include <algorithm>
#include <limits>
#include <sstream>
#include <stdexcept>

static glm::vec3 face_normal(int face_id, const we_t& we);
static void orient_mirror_faces(
    std::vector<face_input_t>& faces, const std::set<int>& fixed_faces);

face_loop_t MeshEdge_face_cmd::ordered_face_loop(int face_id, const we_t& we) {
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

std::vector<int> MeshEdge_face_cmd::ordered_face_vertices(int face_id, const we_t& we) {
    return MeshEdge_face_cmd::ordered_face_loop(face_id, we).vertices;
}

we_t rebuild_mesh(const we_t& source, const std::vector<face_input_t>& input_faces,
                  const std::map<int, glm::vec3>& added_positions, int next_id,
                  const std::vector<edge_name_t>* hard_edges_override = nullptr) {
    if (input_faces.empty()) {
        we_t empty;
        empty.first_id = source.first_id;
        empty.next_id = next_id;
        return empty;
    }

    faces_t faces_for_build;
    std::vector<int> built_face_ids;
    std::set<int> used_vertices;
    faces_for_build.reserve(input_faces.size());
    built_face_ids.reserve(input_faces.size());
    for (const face_input_t& face : input_faces) {
        faces_for_build.emplace_back(face.material, face.vertices);
        built_face_ids.push_back(face.id);
        used_vertices.insert(face.vertices.begin(), face.vertices.end());
    }

    std::vector<glm::vec3> positions;
    positions.reserve(used_vertices.size());
    for (int vertex_id : used_vertices) {
        const auto added = added_positions.find(vertex_id);
        if (added != added_positions.end()) {
            positions.push_back(added->second);
        }
        else {
            positions.push_back(source.vs.at(vertex_id).pos);
        }
    }

    std::vector<edge_name_t> hard_edges;
    if (hard_edges_override != nullptr) {
        hard_edges = *hard_edges_override;
    }
    else {
        for (int edge_id : source.he) {
            const edge_t& edge = source.es.at(edge_id);
            hard_edges.emplace_back(edge.vs, edge.ve);
        }
    }
    const auto bad_edges = MeshEdge_we::build_edges(faces_for_build).second;
    if (!bad_edges.empty()) {
        std::ostringstream message;
        message << "face operation produced open or non-manifold topology at "
            << bad_edges.size() << " edge(s)";
        for (const bad_edge_t& bad : bad_edges) {
            message << " (" << bad.name.first << ',' << bad.name.second
                << ':' << bad.halves.size() << ')';
            for (const auto& [side, half] : bad.halves) {
                message << '[' << side << '/' << half.face << ']';
            }
        }
        throw std::invalid_argument(message.str());
    }
    we_t result = MeshEdge_we::build(faces_for_build, positions, hard_edges);

    std::map<int, int> face_id_map;
    for (size_t i = 0; i < built_face_ids.size(); ++i) {
        face_id_map.emplace(static_cast<int>(i), built_face_ids[i]);
    }
    std::map<int, face_t> remapped_faces;
    for (const auto& [face_id, face] : result.fs) {
        const auto mapped = face_id_map.find(face_id);
        if (mapped == face_id_map.end()) {
            throw std::logic_error("mesh rebuild created an unexpected face");
        }
        remapped_faces.emplace(mapped->second, face);
    }
    for (auto& [edge_id, edge] : result.es) {
        const auto left = face_id_map.find(edge.lf);
        const auto right = face_id_map.find(edge.rf);
        if (left == face_id_map.end() || right == face_id_map.end()) {
            throw std::logic_error("mesh rebuild created an unexpected face reference");
        }
        edge.lf = left->second;
        edge.rf = right->second;
    }
    result.fs = std::move(remapped_faces);
    result.first_id = source.first_id;
    result.next_id = next_id;
    return result;
}

static int next_item_id(const we_t& we) {
    int next_id = we.next_id;
    if (!we.vs.empty()) next_id = std::max(next_id, we.vs.rbegin()->first + 1);
    if (!we.es.empty()) next_id = std::max(next_id, we.es.rbegin()->first + 1);
    if (!we.fs.empty()) next_id = std::max(next_id, we.fs.rbegin()->first + 1);
    return next_id;
}

static void replace_edge_reference(we_t& we, int edge_id, int replacement,
                                   int removed) {
    edge_t& edge = we.es.at(edge_id);
    if (edge.ltsu == removed) edge.ltsu = replacement;
    else if (edge.ltpr == removed) edge.ltpr = replacement;
    else if (edge.rtsu == removed) edge.rtsu = replacement;
    else if (edge.rtpr == removed) edge.rtpr = replacement;
    else throw std::logic_error("adjacent edge does not reference the removed edge");
}

static void patch_face_reference(we_t& we, int face_id, int replacement,
                                 int removed) {
    const auto face = we.fs.find(face_id);
    if (face != we.fs.end() && face->second.edge == removed) {
        face->second.edge = replacement;
    }
}

static we_t collapse_face_mesh(int face_id, const we_t& source) {
    if (!source.fs.count(face_id)) return source;

    const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
    const std::set<int> boundary_vertices(loop.vertices.begin(), loop.vertices.end());
    if (boundary_vertices.size() < 3) return source;

    glm::vec3 center(0.0f);
    for (int vertex : boundary_vertices) center += source.vs.at(vertex).pos;
    center /= static_cast<float>(boundary_vertices.size());

    we_t id_source = source;
    auto [new_vertex, allocated] = MeshEdge_we::new_id(id_source);
    we_t result = std::move(allocated);
    for (int edge_id : loop.edges) {
        const edge_t edge = result.es.at(edge_id);
        int adjacent_face;
        int replacement;
        if (edge.lf == face_id) {
            adjacent_face = edge.rf;
            replacement = edge.rtpr;
            replace_edge_reference(result, edge.rtpr, edge.rtsu, edge_id);
            replace_edge_reference(result, edge.rtsu, edge.rtpr, edge_id);
        }
        else if (edge.rf == face_id) {
            adjacent_face = edge.lf;
            replacement = edge.ltpr;
            replace_edge_reference(result, edge.ltpr, edge.ltsu, edge_id);
            replace_edge_reference(result, edge.ltsu, edge.ltpr, edge_id);
        }
        else {
            throw std::logic_error("face loop edge does not reference its face");
        }
        patch_face_reference(result, adjacent_face, replacement, edge_id);
        result.es.erase(edge_id);
        result.he.erase(edge_id);
    }

    result.fs.erase(face_id);
    for (int vertex : boundary_vertices) result.vs.erase(vertex);

    int incident_edge = -1;
    for (int vertex : loop.vertices) {
        const std::vector<int> original_star = MeshEdge_vertex::fold(
            [](int edge_id, int, const edge_t&, std::vector<int> edges) {
                edges.push_back(edge_id);
                return edges;
            }, std::vector<int>{}, vertex, source);
        for (int edge_id : original_star) {
            const auto edge = result.es.find(edge_id);
            if (edge == result.es.end()) continue;
            if (edge->second.vs == vertex) {
                edge->second.vs = new_vertex;
                incident_edge = edge_id;
            }
            else if (edge->second.ve == vertex) {
                edge->second.ve = new_vertex;
                incident_edge = edge_id;
            }
        }
    }
    if (incident_edge < 0) return source;
    result.vs.emplace(new_vertex, vtx_t{ incident_edge, center });

    const std::set<int> adjacent_faces = MeshEdge_vertex::fold(
        [](int, int adjacent_face, const edge_t&, std::set<int> faces) {
            faces.insert(adjacent_face);
            return faces;
        }, std::set<int>{}, new_vertex, result);
    for (int adjacent_face : adjacent_faces) {
        const auto face = result.fs.find(adjacent_face);
        if (face == result.fs.end()) continue;
        const int edge_id = face->second.edge;
        const auto edge = result.es.find(edge_id);
        if (edge == result.es.end()) {
            throw std::logic_error("face collapse left a face without an incident edge");
        }
        const bool left_degenerate = edge->second.ltpr == edge->second.ltsu;
        const bool right_degenerate = edge->second.rtpr == edge->second.rtsu;
        if (left_degenerate && right_degenerate) return source;
        if (left_degenerate || right_degenerate) {
            we_t normalized =
                MeshEdge_edge::dissolve_edges(std::set<int>{ edge_id }, result);
            if (normalized.es.size() >= result.es.size()) return source;
            result = std::move(normalized);
        }
    }

    return result.es.empty() ? source : result;
}

std::pair<we_t, std::map<int, int>> MeshEdge_face_cmd::merge_for_bridge(const shape_t& shape_a, const shape_t& shape_b) {
    const we_t& a = shape_a.sh;
    const we_t& b = shape_b.sh;
    we_t merged = a;
    int next_id = next_item_id(a);
    std::map<int, int> vertex_ids;
    std::map<int, int> edge_ids;
    std::map<int, int> face_ids;

    for (const auto& [id, vertex] : b.vs) vertex_ids.emplace(id, next_id++);
    for (const auto& [id, edge] : b.es) edge_ids.emplace(id, next_id++);
    for (const auto& [id, face] : b.fs) face_ids.emplace(id, next_id++);

    const glm::mat4 transform = glm::inverse(shape_a.matrix) * shape_b.matrix;
    for (const auto& [id, vertex] : b.vs) {
        vtx_t copy = vertex;
        copy.edge = edge_ids.at(vertex.edge);
        copy.pos = glm::vec3(transform * glm::vec4(vertex.pos, 1.0f));
        merged.vs.emplace(vertex_ids.at(id), copy);
    }
    for (const auto& [id, edge] : b.es) {
        edge_t copy = edge;
        copy.vs = vertex_ids.at(edge.vs);
        copy.ve = vertex_ids.at(edge.ve);
        copy.lf = face_ids.at(edge.lf);
        copy.rf = face_ids.at(edge.rf);
        copy.ltpr = edge_ids.at(edge.ltpr);
        copy.ltsu = edge_ids.at(edge.ltsu);
        copy.rtpr = edge_ids.at(edge.rtpr);
        copy.rtsu = edge_ids.at(edge.rtsu);
        merged.es.emplace(edge_ids.at(id), copy);
    }
    for (const auto& [id, face] : b.fs) {
        face_t copy = face;
        copy.edge = edge_ids.at(face.edge);
        merged.fs.emplace(face_ids.at(id), copy);
    }
    for (int edge_id : b.he) merged.he.insert(edge_ids.at(edge_id));
    merged.next_id = next_id;
    return { std::move(merged), std::move(face_ids) };
}

std::vector<std::vector<int>> MeshEdge_face_cmd::boundary_loops(const std::set<int>& faces, const we_t& we) {
    std::map<int, std::set<int>> edge_faces;
    for (const auto& [face_id, face] : we.fs) {
        for (int edge_id : MeshEdge_face_cmd::ordered_face_loop(face_id, we).edges) {
            edge_faces[edge_id].insert(face_id);
        }
    }

    std::multimap<int, int> directed_boundary;
    for (int face_id : faces) {
        for (int edge_id : MeshEdge_face_cmd::ordered_face_loop(face_id, we).edges) {
            const std::set<int>& adjacent = edge_faces.at(edge_id);
            if (!std::any_of(adjacent.begin(), adjacent.end(),
                             [&faces](int adjacent_face) { return faces.count(adjacent_face) == 0; })) {
                continue;
            }

            const edge_t& edge = we.es.at(edge_id);
            const int start = edge.lf == face_id ? edge.ve : edge.vs;
            const int end = edge.lf == face_id ? edge.vs : edge.ve;
            directed_boundary.emplace(end, start);
        }
    }

    std::map<int, size_t> out_degree;
    std::map<int, size_t> in_degree;
    for (const auto& [start, end] : directed_boundary) {
        ++out_degree[start];
        ++in_degree[end];
    }
    for (const auto& [vertex, degree] : out_degree) {
        if (degree != 1 || in_degree[vertex] != 1) {
            throw std::logic_error("selected face boundary is branched");
        }
    }

    std::vector<std::vector<int>> loops;
    while (!directed_boundary.empty()) {
        const int start = directed_boundary.begin()->first;
        int current = start;
        std::vector<int> loop;
        std::set<int> visited_vertices;
        do {
            if (!visited_vertices.insert(current).second) {
                throw std::logic_error("selected face boundary contains a non-simple loop");
            }
            loop.push_back(current);
            const auto next = directed_boundary.find(current);
            if (next == directed_boundary.end()) {
                throw std::logic_error("selected face boundary is open");
            }
            current = next->second;
            directed_boundary.erase(next);
        } while (current != start);
        loops.push_back(std::move(loop));
    }
    return loops;
}

std::vector<face_input_t> MeshEdge_face_cmd::retained_faces(const std::set<int>& selected, const we_t& we) {
    std::vector<face_input_t> input;
    for (const auto& [face_id, face] : we.fs) {
        if (selected.count(face_id) == 0) {
            input.push_back({ face_id, face.mat, ordered_face_vertices(face_id, we) });
        }
    }
    return input;
}

std::pair<we_t, std::set<int>> dissolve_region_mesh(const std::set<int>& faces, const we_t& source) {
    if (faces.empty()) return { source,{} };
    if (faces.size() == 1) return { source, faces };

    std::vector<face_input_t> input = MeshEdge_face_cmd::retained_faces(faces, source);
    int next_id = next_item_id(source);
    std::set<int> selected_hole_faces;
    for (std::vector<int> loop : MeshEdge_face_cmd::boundary_loops(faces, source)) {
        std::reverse(loop.begin(), loop.end());
        const int hole_face = next_id++;
        input.push_back({ hole_face, MAT_HOLE, loop });
        selected_hole_faces.insert(hole_face);
    }
    return { rebuild_mesh(source, input,{}, next_id), std::move(selected_hole_faces) };
}

std::pair<we_t, std::set<int>> extract_region_mesh(const std::set<int>& faces, const we_t& source) {
    std::vector<face_input_t> input;
    for (int face_id : faces) {
        const face_t& face = source.fs.at(face_id);
        input.push_back({ face_id, face.mat, MeshEdge_face_cmd::ordered_face_vertices(face_id, source) });
    }

    int next_id = next_item_id(source);
    for (const std::vector<int>& loop : MeshEdge_face_cmd::boundary_loops(faces, source)) {
        input.push_back({ next_id++, MAT_HOLE, loop });
    }
    return { rebuild_mesh(source, input,{}, next_id), faces };
}

we_t mirror_face_mesh(int selected_face, const we_t& original,
                      const we_t& accumulator) {
    if (!original.fs.count(selected_face) || !accumulator.fs.count(selected_face)) {
        throw std::out_of_range("selected mirror face does not exist");
    }

    const std::vector<int> selected_vertices =
        MeshEdge_face_cmd::ordered_face_vertices(selected_face, original);
    const std::set<int> welded_vertices(selected_vertices.begin(), selected_vertices.end());
    const glm::vec3 normal = face_normal(selected_face, original);
    glm::vec3 center(0.0f);
    for (int vertex_id : selected_vertices) center += original.vs.at(vertex_id).pos;
    center /= static_cast<float>(selected_vertices.size());

    std::vector<int> vertex_ids;
    std::vector<int> face_ids;
    rootset_t roots;
    for (const auto& [vertex_id, vertex] : original.vs) {
        (void)vertex;
        vertex_ids.push_back(vertex_id);
    }
    for (const auto& [face_id, face] : original.fs) {
        (void)face;
        face_ids.push_back(face_id);
    }
    roots.push_back({ ROOT_VERTEX,vertex_ids,false });
    roots.push_back({ ROOT_FACE,face_ids,false });

    we_t original_copy = original;
    auto duplicated = MeshEdge_we::renumber(
        original_copy, next_item_id(accumulator), roots);
    const rootset_t& duplicate_roots = duplicated.second;
    std::map<int, int> mirrored_vertex_ids;
    std::map<int, int> mirrored_face_ids;
    for (size_t i = 0; i < vertex_ids.size(); ++i) {
        mirrored_vertex_ids.emplace(vertex_ids[i], duplicate_roots[0].ids[i]);
    }
    for (size_t i = 0; i < face_ids.size(); ++i) {
        mirrored_face_ids.emplace(face_ids[i], duplicate_roots[1].ids[i]);
    }

    std::map<int, glm::vec3> mirrored_positions;
    for (int vertex_id : vertex_ids) {
        if (welded_vertices.count(vertex_id) == 0) {
            const glm::vec3& position = original.vs.at(vertex_id).pos;
            const glm::vec3 to_center = center - position;
            mirrored_positions.emplace(
                mirrored_vertex_ids.at(vertex_id),
                position + normal * glm::dot(to_center, normal) * 2.0f);
        }
    }

    std::vector<face_input_t> input;
    for (const auto& [face_id, face] : accumulator.fs) {
        if (face_id != selected_face) {
            input.push_back({ face_id, face.mat,
                MeshEdge_face_cmd::ordered_face_vertices(face_id, accumulator) });
        }
    }
    for (int face_id : face_ids) {
        if (face_id == selected_face) continue;
        std::vector<int> vertices =
            MeshEdge_face_cmd::ordered_face_vertices(face_id, original);
        std::reverse(vertices.begin(), vertices.end());
        for (int& vertex_id : vertices) {
            if (welded_vertices.count(vertex_id) != 0) continue;
            vertex_id = mirrored_vertex_ids.at(vertex_id);
        }
        input.push_back({ mirrored_face_ids.at(face_id),
            original.fs.at(face_id).mat, std::move(vertices) });
    }

    std::vector<edge_name_t> hard_edges;
    for (int edge_id : accumulator.he) {
        const edge_t& edge = accumulator.es.at(edge_id);
        hard_edges.emplace_back(edge.vs, edge.ve);
    }
    for (int edge_id : original.he) {
        const edge_t& edge = original.es.at(edge_id);
        const int start = welded_vertices.count(edge.vs) != 0
            ? edge.vs : mirrored_vertex_ids.at(edge.vs);
        const int end = welded_vertices.count(edge.ve) != 0
            ? edge.ve : mirrored_vertex_ids.at(edge.ve);
        if (start != end) hard_edges.emplace_back(start, end);
    }

    std::set<int> fixed_faces;
    for (const auto& [face_id, face] : accumulator.fs) {
        (void)face;
        if (face_id != selected_face) fixed_faces.insert(face_id);
    }
    orient_mirror_faces(input, fixed_faces);
    return rebuild_mesh(accumulator, input, mirrored_positions,
                        duplicated.first.next_id, &hard_edges);
}

std::pair<we_t, std::set<int>> extrude_region_mesh(const std::set<int>& faces, const we_t& source) {
    if (faces.empty()) return { source,{} };
    for (int face_id : faces) {
        if (source.fs.find(face_id) == source.fs.end()) {
            throw std::out_of_range("selected face does not exist");
        }
    }

    std::set<int> boundary_edges;
    std::map<int, std::set<int>> edge_faces;
    for (const auto& [face_id, face] : source.fs) {
        const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
        for (int edge_id : loop.edges) edge_faces[edge_id].insert(face_id);
    }
    for (int face_id : faces) {
        const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
        for (int edge_id : loop.edges) {
            const std::set<int>& adjacent = edge_faces.at(edge_id);
            if (std::any_of(adjacent.begin(), adjacent.end(),
                            [&faces](int adjacent_face) { return faces.count(adjacent_face) == 0; })) {
                boundary_edges.insert(edge_id);
            }
        }
    }

    int next_id = next_item_id(source);
    std::map<int, int> duplicate_vertices;
    for (int face_id : faces) {
        for (int vertex_id : MeshEdge_face_cmd::ordered_face_vertices(face_id, source)) {
            if (duplicate_vertices.count(vertex_id) == 0) {
                duplicate_vertices.emplace(vertex_id, next_id++);
            }
        }
    }

    std::vector<face_input_t> input_faces;
    std::set<int> selected_vertices;
    for (const auto& [face_id, face] : source.fs) {
        const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
        if (faces.count(face_id) == 0) {
            input_faces.push_back({ face_id, face.mat, loop.vertices });
        }
        else {
            std::vector<int> cap;
            cap.reserve(loop.vertices.size());
            for (int vertex_id : loop.vertices) {
                const int duplicate = duplicate_vertices.at(vertex_id);
                cap.push_back(duplicate);
                selected_vertices.insert(duplicate);
            }
            input_faces.push_back({ face_id, face.mat, std::move(cap) });
        }
    }

    for (int edge_id : boundary_edges) {
        const edge_t& edge = source.es.at(edge_id);
        int selected_face = -1;
        for (int face_id : edge_faces.at(edge_id)) {
            if (faces.count(face_id) != 0) {
                selected_face = face_id;
                break;
            }
        }
        if (selected_face < 0) throw std::logic_error("boundary edge has no selected face");

        const int start = edge.lf == selected_face ? edge.ve : edge.vs;
        const int end = edge.lf == selected_face ? edge.vs : edge.ve;
        const int side_face = next_id++;
        input_faces.push_back({ side_face, source.fs.at(selected_face).mat,
            { start, end, duplicate_vertices.at(end), duplicate_vertices.at(start) } });
    }

    std::map<int, glm::vec3> added_positions;
    for (const auto& [original, duplicate] : duplicate_vertices) {
        added_positions.emplace(duplicate, source.vs.at(original).pos);
    }
    we_t result = rebuild_mesh(source, input_faces, added_positions, next_id);
    return { std::move(result), std::move(selected_vertices) };
}

st_t MeshEdge_face_cmd::extrude_selection(const st_t& state, bool by_region, const std::string& drag) {
    if (state.selmode != "face") {
        throw std::invalid_argument("face extrusion requires face selection mode");
    }

    st_t extruded = state;
    for (const selection_item_t& selection : state.sel) {
        auto shape = extruded.shapes.find(selection.first);
        if (shape == extruded.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }

        we_t mesh = shape->second.sh;
        if (by_region) {
            const std::vector<std::vector<int>> regions =
                MeshEdge_sel::find_face_regions(selection.second, mesh);
            for (const std::vector<int>& region : regions) {
                const std::set<int> region_faces(region.begin(), region.end());
                mesh = extrude_region_mesh(region_faces, mesh).first;
            }
        }
        else {
            for (int face_id : selection.second) {
                mesh = extrude_region_mesh(std::set<int>{ face_id }, mesh).first;
            }
        }
        shape->second.sh = std::move(mesh);
    }
    extruded.drag = drag;
    return extruded;
}

std::pair<we_t, std::set<int>> MeshEdge_face_cmd::dissolve_selected_faces(
    const std::set<int>& faces, const we_t& source) {
    we_t mesh = source;
    std::set<int> selected_result;
    const std::vector<std::vector<int>> regions = MeshEdge_sel::find_face_regions(faces, source);
    for (const std::vector<int>& region : regions) {
        const std::set<int> region_faces(region.begin(), region.end());
        auto dissolved = dissolve_region_mesh(region_faces, mesh);
        mesh = std::move(dissolved.first);
        selected_result.insert(dissolved.second.begin(), dissolved.second.end());
    }
    return { std::move(mesh), std::move(selected_result) };
}

int next_shape_id(const st_t& state) {
    int id = state.onext;
    while (state.shapes.count(id) != 0) ++id;
    return id;
}

static we_t smooth_connect_single(int face_id, int vertex_id,
                                  const we_t& source) {
    const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
    const auto position = std::find(loop.vertices.begin(), loop.vertices.end(),
                                    vertex_id);
    if (position == loop.vertices.end()) {
        throw std::logic_error("smooth vertex is not on its selected face");
    }

    const size_t index = static_cast<size_t>(position - loop.vertices.begin());
    const size_t count = loop.vertices.size();
    if (count % 2 == 0) {
        const int opposite = loop.vertices[(index + count / 2) % count];
        return MeshEdge_vertex::force_connect(vertex_id, opposite, face_id, source).first;
    }

    const size_t edge_end = (index + count / 2 + 1) % count;
    const int edge_id = loop.edges[edge_end];
    const edge_t& edge = source.es.at(edge_id);
    const glm::vec3 midpoint =
        (source.vs.at(edge.vs).pos + source.vs.at(edge.ve).pos) * 0.5f;
    we_t mesh = source;
    auto cut = MeshEdge_edge::fast_cut(edge_id, midpoint, mesh);
    return MeshEdge_vertex::force_connect(vertex_id, cut.second, face_id,
                                       cut.first).first;
}

std::pair<we_t, std::set<int>> MeshEdge_face_cmd::smooth_mesh(const std::set<int>& selected_faces, const we_t& source) {
    if (selected_faces.empty()) return { source,{} };

    std::set<int> vertices;
    std::set<int> edges;
    std::map<int, size_t> selected_adjacencies;
    for (int face_id : selected_faces) {
        const face_loop_t loop = MeshEdge_face_cmd::ordered_face_loop(face_id, source);
        if (loop.vertices.size() < 3) throw std::invalid_argument("cannot smooth a degenerate face");
        vertices.insert(loop.vertices.begin(), loop.vertices.end());
        for (int edge_id : loop.edges) {
            edges.insert(edge_id);
            ++selected_adjacencies[edge_id];
        }
    }

    std::set<int> hard_edges = source.he;
    for (const auto& [edge_id, adjacency_count] : selected_adjacencies) {
        if (adjacency_count != 2) hard_edges.insert(edge_id);
    }

    we_t result = MeshEdge_subdiv::smooth(
        selected_faces, selected_faces, vertices, edges, hard_edges, source);
    std::set<int> selected_result;
    for (const auto& [face_id, face] : result.fs) {
        if (source.fs.count(face_id) == 0) selected_result.insert(face_id);
    }

    std::set<int> new_vertices;
    for (const auto& [vertex_id, vertex] : result.vs) {
        (void)vertex;
        if (source.vs.count(vertex_id) == 0) new_vertices.insert(vertex_id);
    }
    const std::map<int, std::set<int>> vertices_by_face =
        MeshEdge_vertex::per_face(new_vertices, result);
    for (int face_id : selected_result) {
        const auto face_vertices = vertices_by_face.find(face_id);
        if (face_vertices == vertices_by_face.end() || face_vertices->second.empty()) {
            continue;
        }
        if (face_vertices->second.size() == 1) {
            result = smooth_connect_single(
                face_id, *face_vertices->second.begin(), result);
        }
        else {
            result = MeshEdge_vertex::connect(face_id, face_vertices->second, result);
        }
    }
    return { std::move(result), std::move(selected_result) };
}

static glm::vec3 face_normal(int face_id, const we_t& we) {
    const std::vector<int> vertices = MeshEdge_face_cmd::ordered_face_vertices(face_id, we);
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
    if (length <= std::numeric_limits<float>::epsilon()) {
        throw std::invalid_argument("face normal is degenerate");
    }
    return normal / length;
}

static void orient_mirror_faces(
    std::vector<face_input_t>& faces, const std::set<int>& fixed_faces) {
    struct edge_use_t {
        int face_id;
        bool forward;
    };
    std::map<edge_name_t, std::vector<edge_use_t>> edge_uses;
    for (const face_input_t& face : faces) {
        for (size_t i = 0; i < face.vertices.size(); ++i) {
            const int start = face.vertices[i];
            const int end = face.vertices[(i + 1) % face.vertices.size()];
            edge_uses[{ std::min(start, end), std::max(start, end) }].push_back(
                { face.id,start < end });
        }
    }

    std::map<int, std::vector<std::pair<int, bool>>> constraints;
    for (const auto& [edge, uses] : edge_uses) {
        (void)edge;
        if (uses.size() != 2) {
            throw std::invalid_argument("mirrored face topology is not manifold");
        }
        const bool flip_required = uses[0].forward == uses[1].forward;
        constraints[uses[0].face_id].emplace_back(uses[1].face_id, flip_required);
        constraints[uses[1].face_id].emplace_back(uses[0].face_id, flip_required);
    }

    std::map<int, bool> flipped;
    for (int face_id : fixed_faces) {
        flipped.emplace(face_id, false);
    }
    const auto propagate = [&constraints, &flipped](int start_face) {
        std::vector<int> pending{ start_face };
        for (size_t i = 0; i < pending.size(); ++i) {
            const int face_id = pending[i];
            for (const auto& [adjacent_face, flip_required] : constraints.at(face_id)) {
                const bool expected = flipped.at(face_id) != flip_required;
                const auto existing = flipped.find(adjacent_face);
                if (existing == flipped.end()) {
                    flipped.emplace(adjacent_face, expected);
                    pending.push_back(adjacent_face);
                }
                else if (existing->second != expected) {
                    throw std::invalid_argument("mirrored face winding is inconsistent");
                }
            }
        }
        };

    for (int face_id : fixed_faces) propagate(face_id);
    for (const face_input_t& face : faces) {
        if (flipped.count(face.id) == 0) {
            flipped.emplace(face.id, false);
            propagate(face.id);
        }
    }

    for (face_input_t& face : faces) {
        if (flipped.at(face.id)) {
            std::reverse(face.vertices.begin(), face.vertices.end());
        }
    }
}

st_t MeshEdge_face_cmd::select_material(int material, const st_t& state) {
    st_t selected = state;
    selected.selmode = "face";
    selected.sel.clear();

    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> faces;
        for (const auto& [face_id, face] : shape.sh.fs) {
            if (face.mat == material) faces.insert(face_id);
        }
        if (!faces.empty()) selected.sel.emplace_back(shape_id, std::move(faces));
    }
    return selected;
}

st_t MeshEdge_face_cmd::set_material(int material, const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("set_material requires face selection mode");
    }

    st_t updated = state;
    for (const selection_item_t& selection : updated.sel) {
        auto shape = updated.shapes.find(selection.first);
        if (shape == updated.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        for (int face_id : selection.second) {
            shape->second.sh.fs.at(face_id).mat = material;
        }
    }
    return updated;
}

st_t MeshEdge_face_cmd::extrude(const std::string& type, const st_t& state) {
    return MeshEdge_face_cmd::extrude_selection(state, false, type);
}

st_t MeshEdge_face_cmd::extrude_region(const std::string& type, const st_t& state) {
    return MeshEdge_face_cmd::extrude_selection(state, true, type);
}

st_t MeshEdge_face_cmd::inset(const st_t& state) {
    return MeshEdge_face_cmd::extrude_selection(state, false, "inset");
}

st_t MeshEdge_face_cmd::collapse(const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("face collapse requires face selection mode");
    }

    st_t collapsed = state;
    collapsed.selmode = "vertex";
    collapsed.sel.clear();
    for (const selection_item_t& selection : state.sel) {
        const we_t& original = state.shapes.at(selection.first).sh;
        we_t mesh = original;
        for (int face_id : selection.second) {
            mesh = collapse_face_mesh(face_id, mesh);
        }

        std::set<int> new_vertices;
        for (const auto& [vertex_id, vertex] : mesh.vs) {
            (void)vertex;
            if (!original.vs.count(vertex_id)) new_vertices.insert(vertex_id);
        }
        collapsed.shapes.at(selection.first).sh = std::move(mesh);
        if (!new_vertices.empty()) {
            collapsed.sel.emplace_back(selection.first, std::move(new_vertices));
        }
    }
    collapsed.saved = false;
    return collapsed;
}

st_t MeshEdge_face_cmd::bevel_faces(const st_t& state) {
    return MeshEdge_face_cmd::extrude_selection(state, true, "bevel_face");
}

st_t MeshEdge_face_cmd::intrude(const st_t& state) {
    const st_t dissolved = dissolve(state);
    st_t intruded = dissolved;
    std::vector<selection_item_t> selection;

    for (const selection_item_t& item : dissolved.sel) {
        const we_t& original = dissolved.shapes.at(item.first).sh;
        const std::vector<int> selected_faces(item.second.begin(), item.second.end());
        rootset_t roots;
        for (int face_id : selected_faces) {
            roots.push_back({ ROOT_FACE,{ face_id },false });
        }

        we_t original_copy = original;
        auto duplicated = MeshEdge_we::renumber(
            original_copy, next_item_id(original), roots);
        const rootset_t& duplicate_roots = duplicated.second;
        we_t duplicate = MeshEdge_we::invert_normals(duplicated.first);
        original_copy = original;
        we_t merged = MeshEdge_we::merge(original_copy, duplicate);

        st_t working = dissolved;
        working.shapes.at(item.first).sh = std::move(merged);
        for (size_t i = 0; i < selected_faces.size(); ++i) {
            const int original_face = selected_faces[i];
            const int duplicate_face = duplicate_roots.at(i).ids.at(0);
            working.sel = { selection_item_t(
                item.first,{ original_face,duplicate_face }) };
            working = MeshEdge_face_cmd::bridge(working);
        }

        const we_t& result_mesh = working.shapes.at(item.first).sh;
        std::set<int> new_faces;
        for (const auto& [face_id, face] : result_mesh.fs) {
            (void)face;
            if (original.fs.count(face_id) == 0) new_faces.insert(face_id);
        }
        intruded.shapes.at(item.first).sh = result_mesh;
        if (!new_faces.empty()) {
            selection.emplace_back(item.first, std::move(new_faces));
        }
    }

    intruded.sel = std::move(selection);
    intruded.drag = "intrude";
    return intruded;
}

st_t MeshEdge_face_cmd::mirror(const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("mirror requires face selection mode");
    }

    st_t mirrored = state;
    for (const selection_item_t& item : state.sel) {
        auto shape = mirrored.shapes.find(item.first);
        if (shape == mirrored.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        for (int face_id : item.second) {
            shape->second.sh =
                mirror_face_mesh(face_id, state.shapes.at(item.first).sh,
                                 shape->second.sh);
        }
    }
    mirrored.sel.clear();
    return mirrored;
}

st_t MeshEdge_face_cmd::smooth(const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("smooth requires face selection mode");
    }

    st_t smoothed = state;
    std::vector<selection_item_t> selection;
    for (const selection_item_t& item : state.sel) {
        auto shape = smoothed.shapes.find(item.first);
        if (shape == smoothed.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        auto result = smooth_mesh(item.second, shape->second.sh);
        shape->second.sh = std::move(result.first);
        if (!result.second.empty()) selection.emplace_back(item.first, std::move(result.second));
    }
    smoothed.sel = std::move(selection);
    return smoothed;
}

st_t MeshEdge_face_cmd::dissolve(const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("dissolve requires face selection mode");
    }

    st_t dissolved = state;
    std::vector<selection_item_t> selection;
    for (const selection_item_t& item : state.sel) {
        auto shape = dissolved.shapes.find(item.first);
        if (shape == dissolved.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        auto result = MeshEdge_face_cmd::dissolve_selected_faces(item.second, shape->second.sh);
        shape->second.sh = std::move(result.first);
        if (!result.second.empty()) selection.emplace_back(item.first, std::move(result.second));
    }
    dissolved.sel = std::move(selection);
    return dissolved;
}

st_t MeshEdge_face_cmd::extract_region(const std::string& type, const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("extract_region requires face selection mode");
    }

    st_t extracted = state;
    std::vector<selection_item_t> selection;
    for (const selection_item_t& item : state.sel) {
        const auto original = state.shapes.find(item.first);
        if (original == state.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }

        auto extracted_mesh = extract_region_mesh(item.second, original->second.sh);
        const int shape_id = next_shape_id(extracted);
        Shape extracted_shape = original->second;
        extracted_shape.id = shape_id;
        extracted_shape.name = original->second.name + "_extract";
        extracted_shape.sh = std::move(extracted_mesh.first);
        extracted.shapes.emplace(shape_id, std::move(extracted_shape));
        selection.emplace_back(shape_id, std::move(extracted_mesh.second));
        extracted.onext = shape_id + 1;
    }
    extracted.sel = std::move(selection);
    extracted.drag = type;
    return extracted;
}

st_t MeshEdge_face_cmd::bridge(const st_t& state) {
    if (state.selmode != "face") {
        throw std::invalid_argument("bridge requires face selection mode");
    }

    int shape_a_id;
    int shape_b_id;
    int face_a;
    int face_b;
    we_t source;
    bool merge_shapes = false;
    std::map<int, int> remapped_faces;
    if (state.sel.size() == 1 && state.sel.front().second.size() == 2) {
        shape_a_id = shape_b_id = state.sel.front().first;
        auto shape = state.shapes.find(shape_a_id);
        if (shape == state.shapes.end()) throw std::out_of_range("selected shape does not exist");
        source = shape->second.sh;
        auto selected = state.sel.front().second.begin();
        face_a = *selected++;
        face_b = *selected;
    }
    else if (state.sel.size() == 2 &&
             state.sel[0].second.size() == 1 && state.sel[1].second.size() == 1 &&
             state.sel[0].first != state.sel[1].first) {
        shape_a_id = state.sel[0].first;
        shape_b_id = state.sel[1].first;
        const auto shape_a = state.shapes.find(shape_a_id);
        const auto shape_b = state.shapes.find(shape_b_id);
        if (shape_a == state.shapes.end() || shape_b == state.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        auto merged = MeshEdge_face_cmd::merge_for_bridge(shape_a->second, shape_b->second);
        source = std::move(merged.first);
        remapped_faces = std::move(merged.second);
        face_a = *state.sel[0].second.begin();
        face_b = remapped_faces.at(*state.sel[1].second.begin());
        merge_shapes = true;
    }
    else {
        throw std::invalid_argument("bridge requires exactly two selected faces");
    }

    if (are_neighbors(face_a, face_b, source)) {
        throw std::invalid_argument("bridge faces must not be neighbors");
    }

    const std::vector<int> vertices_a = MeshEdge_face_cmd::ordered_face_vertices(face_a, source);
    const std::vector<int> vertices_b = MeshEdge_face_cmd::ordered_face_vertices(face_b, source);
    if (vertices_a.size() != vertices_b.size()) {
        throw std::invalid_argument("bridge faces must have the same number of vertices");
    }
    if (vertices_a.size() < 3) throw std::invalid_argument("bridge faces are degenerate");

    if (glm::dot(face_normal(face_a, source), face_normal(face_b, source)) > 0.99f) {
        throw std::invalid_argument("bridge faces must not point in the same direction");
    }

    std::vector<int> reversed_b(vertices_b.rbegin(), vertices_b.rend());
    size_t best_offset = 0;
    float best_distance = std::numeric_limits<float>::max();
    for (size_t offset = 0; offset < reversed_b.size(); ++offset) {
        float distance = 0.0f;
        for (size_t i = 0; i < vertices_a.size(); ++i) {
            const glm::vec3 delta =
                source.vs.at(vertices_a[i]).pos -
                source.vs.at(reversed_b[(i + offset) % reversed_b.size()]).pos;
            distance += glm::dot(delta, delta);
        }
        if (distance < best_distance) {
            best_distance = distance;
            best_offset = offset;
        }
    }

    std::vector<int> aligned_b;
    aligned_b.reserve(reversed_b.size());
    for (size_t i = 0; i < reversed_b.size(); ++i) {
        aligned_b.push_back(reversed_b[(i + best_offset) % reversed_b.size()]);
    }

    const int first_new_face = next_item_id(source);
    std::vector<face_input_t> input;
    for (const auto& [face_id, face] : source.fs) {
        if (face_id != face_a && face_id != face_b) {
            input.push_back({ face_id, face.mat, MeshEdge_face_cmd::ordered_face_vertices(face_id, source) });
        }
    }
    for (size_t i = 0; i < vertices_a.size(); ++i) {
        const size_t next = (i + 1) % vertices_a.size();
        const int face_id = first_new_face + static_cast<int>(i);
        input.push_back({ face_id, MAT_DEFAULT,
            { vertices_a[i], vertices_a[next], aligned_b[next], aligned_b[i] } });
    }

    st_t bridged = state;
    bridged.shapes.at(shape_a_id).sh =
        rebuild_mesh(source, input, {}, first_new_face + static_cast<int>(vertices_a.size()));
    if (merge_shapes) bridged.shapes.erase(shape_b_id);
    bridged.sel.clear();
    return bridged;
}

st_t MeshEdge_face_cmd::flatten(const st_t& state, const glm::vec3& plane_normal) {
    if (state.selmode != "face") {
        throw std::invalid_argument("flatten requires face selection mode");
    }
    if (state.sel.empty()) return state;

    st_t flattened = state;
    for (const selection_item_t& selection : state.sel) {
        auto shape = flattened.shapes.find(selection.first);
        if (shape == flattened.shapes.end()) {
            throw std::out_of_range("selected shape does not exist");
        }
        we_t& we = shape->second.sh;

        const std::vector<std::vector<int>> regions =
            MeshEdge_sel::find_face_regions(selection.second, we);
        for (const std::vector<int>& region : regions) {
            std::set<int> vertices;
            glm::vec3 normal(0.0f);
            for (int face_id : region) {
                const std::vector<int> face_vs =
                    MeshEdge_face_cmd::ordered_face_vertices(face_id, we);
                vertices.insert(face_vs.begin(), face_vs.end());
                if (glm::dot(plane_normal, plane_normal) <=
                    std::numeric_limits<float>::epsilon()) {
                    normal += face_normal(face_id, we);
                }
            }
            if (vertices.empty()) continue;

            if (glm::dot(plane_normal, plane_normal) >
                std::numeric_limits<float>::epsilon()) {
                normal = glm::normalize(plane_normal);
            }
            else {
                const float length = glm::length(normal);
                if (length <= std::numeric_limits<float>::epsilon()) {
                    throw std::invalid_argument(
                        "selected faces do not define a flattening plane");
                }
                normal /= length;
            }

            const glm::vec3 center = MeshEdge_vertex::center(vertices, we);
            for (int vertex_id : vertices) {
                vtx_t& vertex = we.vs.at(vertex_id);
                const glm::vec3 to_center = center - vertex.pos;
                vertex.pos += normal * glm::dot(to_center, normal);
            }
        }
    }
    return flattened;
}

bool MeshEdge_face_cmd::are_neighbors(int face_a, int face_b, const we_t& we) {
    if (face_a == face_b) return true;
    if (we.fs.find(face_b) == we.fs.end()) {
        throw std::out_of_range("neighbor face does not exist");
    }
    const face_t& face = we.fs.at(face_a);
    int edge_id = face.edge;
    std::set<int> visited_edges;

    for (;;) {
        if (!visited_edges.insert(edge_id).second) {
            throw std::logic_error("face adjacency traversal entered a non-starting cycle");
        }
        const edge_t& edge = we.es.at(edge_id);
        if (edge.lf == face_b || edge.rf == face_b) return true;
        if (edge.lf != face_a && edge.rf != face_a) {
            throw std::logic_error("face adjacency traversal reached an unrelated edge");
        }
        edge_id = edge.lf == face_a ? edge.ltsu : edge.rtsu;
        if (edge_id == face.edge) break;
    }
    return false;
}