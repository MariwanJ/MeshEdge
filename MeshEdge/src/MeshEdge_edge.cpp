// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_edge.h"

#include "MeshEdge_face_cmd.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <stdexcept>
#include <tuple>

static face_loop_t face_loop(int face_id, const we_t& we) {
    const face_t& face = we.fs.at(face_id);
    face_loop_t loop;
    std::set<int> visited;
    int edge_id = face.edge;

    for (;;) {
        if (!visited.insert(edge_id).second) {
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

void replace_edge_reference(we_t& we, int edge_id, int replacement, int removed) {
    edge_t& edge = we.es.at(edge_id);
    if (edge.ltsu == removed) edge.ltsu = replacement;
    else if (edge.ltpr == removed) edge.ltpr = replacement;
    else if (edge.rtsu == removed) edge.rtsu = replacement;
    else if (edge.rtpr == removed) edge.rtpr = replacement;
    else throw std::logic_error("adjacent edge does not reference the removed edge");
}

void patch_half_edge(we_t& we, int edge_id, int vertex, int face_a, int edge_a,
                     int face_b, int edge_b, int original_vertex) {
    edge_t& edge = we.es.at(edge_id);
    if (edge.vs == original_vertex && edge.lf == face_a && edge.rf == face_b) {
        edge.vs = vertex;
        edge.ltsu = edge_a;
        edge.rtpr = edge_b;
    }
    else if (edge.vs == original_vertex && edge.lf == face_b && edge.rf == face_a) {
        edge.vs = vertex;
        edge.ltsu = edge_b;
        edge.rtpr = edge_a;
    }
    else if (edge.ve == original_vertex && edge.lf == face_a && edge.rf == face_b) {
        edge.ve = vertex;
        edge.ltpr = edge_a;
        edge.rtsu = edge_b;
    }
    else if (edge.ve == original_vertex && edge.lf == face_b && edge.rf == face_a) {
        edge.ve = vertex;
        edge.ltpr = edge_b;
        edge.rtsu = edge_a;
    }
    else {
        throw std::logic_error("edge cannot be patched for the requested vertex merge");
    }
}

half_edge_info_t half_edge(const std::string& direction, const edge_t& edge) {
    if (direction == "backward") {
        return { edge.vs, edge.ve, edge.lf, edge.rf, edge.ltsu, edge.rtpr };
    }
    if (direction == "forward") {
        return { edge.ve, edge.vs, edge.rf, edge.lf, edge.rtsu, edge.ltpr };
    }
    throw std::invalid_argument("edge direction must be backward or forward");
}

std::string reverse_direction(const std::string& direction) {
    if (direction == "backward") return "forward";
    if (direction == "forward") return "backward";
    throw std::invalid_argument("edge direction must be backward or forward");
}

int stable_neighbor(const edge_t& edge, const std::set<int>& deleted) {
    std::vector<int> neighbors;
    for (int candidate : { edge.ltpr, edge.ltsu, edge.rtpr, edge.rtsu }) {
        if (!deleted.count(candidate)) neighbors.push_back(candidate);
    }
    if (neighbors.size() != 1) {
        throw std::logic_error("edge deletion requires exactly one stable neighbor");
    }
    return neighbors.front();
}

void update_face_reference(we_t& we, int face_id, int replacement, int removed) {
    auto face = we.fs.find(face_id);
    if (face != we.fs.end() && face->second.edge == removed) {
        face->second.edge = replacement;
    }
}

std::optional<we_t> dissolve_edge(int edge_id, const we_t& source, size_t depth);

std::optional<we_t> delete_two_edge_face(const std::string& direction, int edge_a,
                                         const edge_t& record_a, int edge_b,
                                         const we_t& source) {
    const half_edge_info_t keep = half_edge(reverse_direction(direction), record_a);
    const std::set<int> deleted_edges = { edge_a, edge_b };
    const edge_t& record_b = source.es.at(edge_b);
    const int neighbor_a = stable_neighbor(record_a, deleted_edges);
    const int neighbor_b = stable_neighbor(record_b, deleted_edges);

    we_t result = source;
    replace_edge_reference(result, neighbor_a, neighbor_b, edge_a);
    replace_edge_reference(result, neighbor_b, neighbor_a, edge_b);
    result.es.erase(edge_a);
    result.es.erase(edge_b);
    result.he.erase(edge_a);
    result.he.erase(edge_b);
    result.vs.erase(keep.end_vertex);
    result.vs.at(keep.start_vertex).edge = neighbor_a;

    const edge_t& near_edge = result.es.at(neighbor_a);
    const std::set<int> keep_faces = { near_edge.lf, near_edge.rf };
    const std::set<int> removed_faces = { keep.left_face, keep.right_face };
    std::vector<int> faces_to_remove;
    std::vector<int> common_faces;
    std::set_difference(removed_faces.begin(), removed_faces.end(),
                        keep_faces.begin(), keep_faces.end(),
                        std::back_inserter(faces_to_remove));
    std::set_intersection(keep_faces.begin(), keep_faces.end(),
                          removed_faces.begin(), removed_faces.end(),
                          std::back_inserter(common_faces));
    if (faces_to_remove.size() != 1 || common_faces.size() != 1) {
        return std::nullopt;
    }

    const int removed_face = faces_to_remove.front();
    const int kept_face = common_faces.front();
    result.fs.erase(removed_face);
    update_face_reference(result, kept_face, neighbor_a, edge_a);
    update_face_reference(result, kept_face, neighbor_b, edge_b);
    return result;
}

std::optional<we_t> merge_two_edge_vertex(const std::string& direction, int edge_id,
                                          const edge_t& record, int other_edge,
                                          const we_t& source, size_t depth) {
    const edge_t& adjacent = source.es.at(other_edge);
    if ((adjacent.vs == record.vs && adjacent.ve == record.ve) ||
        (adjacent.vs == record.ve && adjacent.ve == record.vs)) {
        return delete_two_edge_face(direction, edge_id, record, other_edge, source);
    }

    const half_edge_info_t merge = half_edge(reverse_direction(direction), record);
    we_t result = source;
    replace_edge_reference(result, merge.left_neighbor, other_edge, edge_id);
    replace_edge_reference(result, merge.right_neighbor, other_edge, edge_id);
    patch_half_edge(result, other_edge, merge.start_vertex, merge.left_face,
                    merge.left_neighbor, merge.right_face, merge.right_neighbor,
                    merge.end_vertex);
    result.es.erase(edge_id);
    result.he.erase(edge_id);
    result.vs.erase(merge.end_vertex);
    result.vs.at(merge.start_vertex).edge = other_edge;
    update_face_reference(result, merge.left_face, other_edge, edge_id);
    update_face_reference(result, merge.right_face, other_edge, edge_id);

    const edge_t& kept_edge = result.es.at(other_edge);
    if (kept_edge.ltpr == kept_edge.ltsu || kept_edge.rtpr == kept_edge.rtsu) {
        const int face_id = kept_edge.ltpr == kept_edge.ltsu ? kept_edge.lf : kept_edge.rf;
        const int degenerate_edge = result.fs.at(face_id).edge;
        const std::optional<we_t> normalized = dissolve_edge(degenerate_edge, result, depth + 1);
        if (normalized) return normalized;
    }
    return result;
}

std::optional<we_t> dissolve_edge(int edge_id, const we_t& source, size_t depth) {
    if (depth > source.es.size()) {
        throw std::logic_error("edge dissolution did not converge");
    }
    const auto found = source.es.find(edge_id);
    if (found == source.es.end()) return source;
    const edge_t edge = found->second;

    if (edge.ltpr == edge.ltsu && edge.ltsu == edge.rtpr &&
        edge.rtpr == edge.rtsu) {
        return we_t{};
    }
    if (edge.rtpr == edge.ltsu) {
        return merge_two_edge_vertex("backward", edge_id, edge, edge.ltsu, source, depth);
    }
    if (edge.rtsu == edge.ltpr) {
        return merge_two_edge_vertex("forward", edge_id, edge, edge.rtsu, source, depth);
    }

    const bool remove_left = edge.ltpr == edge.ltsu;
    const int face_remove = remove_left ? edge.lf : edge.rf;
    const int face_keep = remove_left ? edge.rf : edge.lf;
    if (face_remove == face_keep || !source.fs.count(face_remove) ||
        !source.fs.count(face_keep)) {
        return std::nullopt;
    }
    const face_loop_t removed_loop = face_loop(face_remove, source);
    we_t result = source;

    for (int boundary_edge_id : removed_loop.edges) {
        if (boundary_edge_id == edge_id) continue;
        edge_t& boundary = result.es.at(boundary_edge_id);
        if ((boundary.lf == face_remove && boundary.rf == face_keep) ||
            (boundary.rf == face_remove && boundary.lf == face_keep)) {
            return std::nullopt;
        }
        if (boundary.lf == face_remove) boundary.lf = face_keep;
        else if (boundary.rf == face_remove) boundary.rf = face_keep;
        else throw std::logic_error("removed face boundary has inconsistent face references");
    }

    replace_edge_reference(result, edge.ltpr, edge.rtsu, edge_id);
    replace_edge_reference(result, edge.ltsu, edge.rtpr, edge_id);
    replace_edge_reference(result, edge.rtpr, edge.ltsu, edge_id);
    replace_edge_reference(result, edge.rtsu, edge.ltpr, edge_id);
    result.es.erase(edge_id);
    result.he.erase(edge_id);
    result.fs.erase(face_remove);
    result.fs.at(face_keep).edge = edge.ltpr;
    result.vs = MeshEdge_vertex::patch_vertex(edge.vs, edge.rtpr, result.vs);
    result.vs = MeshEdge_vertex::patch_vertex(edge.ve, edge.rtsu, result.vs);

    const edge_t& kept_edge = result.es.at(result.fs.at(face_keep).edge);
    int degenerate_edge = -1;
    if (kept_edge.lf == face_keep && kept_edge.ltpr == kept_edge.ltsu) {
        degenerate_edge = result.fs.at(face_keep).edge;
    }
    else if (kept_edge.rf == face_keep && kept_edge.rtpr == kept_edge.rtsu) {
        degenerate_edge = result.fs.at(face_keep).edge;
    }
    if (degenerate_edge >= 0) {
        const std::optional<we_t> normalized = dissolve_edge(degenerate_edge, result, depth + 1);
        if (normalized) return normalized;
    }
    return result;
}

we_t dissolve_edges(const std::set<int>& edge_ids, const we_t& source) {
    we_t current = source;
    for (size_t pass = 0; pass <= edge_ids.size(); ++pass) {
        bool changed = false;
        for (int edge_id : edge_ids) {
            if (!current.es.count(edge_id)) continue;
            const size_t old_edge_count = current.es.size();
            const std::optional<we_t> updated = dissolve_edge(edge_id, current, 0);
            if (updated && updated->es.size() < old_edge_count) {
                current = *updated;
                changed = true;
            }
        }
        if (!changed) break;
    }
    return current;
}

we_t MeshEdge_edge::dissolve_edges(const std::set<int>& edge_ids,
                                const we_t& source) {
    return ::dissolve_edges(edge_ids, source);
}

we_t MeshEdge_edge::collapse_edge(int edge_id, const we_t& source) {
    const auto found = source.es.find(edge_id);
    if (found == source.es.end()) return source;

    const edge_t edge = found->second;
    const int keep_vertex = edge.vs;
    const int remove_vertex = edge.ve;
    if (keep_vertex == remove_vertex) return source;

    const int parallel_edges = MeshEdge_vertex::fold(
        [keep_vertex, remove_vertex](int, int, const edge_t& incident, int count) {
            return count + (MeshEdge_vertex::other(keep_vertex, incident) == remove_vertex);
        }, 0, keep_vertex, source);
    if (parallel_edges != 1) return source;

    const std::vector<int> incident_edges = MeshEdge_vertex::fold(
        [](int incident_id, int, const edge_t&, std::vector<int> ids) {
            ids.push_back(incident_id);
            return ids;
        }, std::vector<int>{}, remove_vertex, source);

    we_t result = source;
    vtx_t& kept_vertex = result.vs.at(keep_vertex);
    kept_vertex.edge = edge.rtpr;
    kept_vertex.pos =
        (source.vs.at(keep_vertex).pos + source.vs.at(remove_vertex).pos) * 0.5f;

    replace_edge_reference(result, edge.ltpr, edge.ltsu, edge_id);
    replace_edge_reference(result, edge.ltsu, edge.ltpr, edge_id);
    replace_edge_reference(result, edge.rtpr, edge.rtsu, edge_id);
    replace_edge_reference(result, edge.rtsu, edge.rtpr, edge_id);
    update_face_reference(result, edge.lf, edge.ltpr, edge_id);
    update_face_reference(result, edge.rf, edge.rtpr, edge_id);
    result.es.erase(edge_id);
    result.he.erase(edge_id);
    result.vs.erase(remove_vertex);

    for (int incident_id : incident_edges) {
        auto incident = result.es.find(incident_id);
        if (incident == result.es.end()) continue;
        if (incident->second.vs == remove_vertex) {
            incident->second.vs = keep_vertex;
        }
        if (incident->second.ve == remove_vertex) {
            incident->second.ve = keep_vertex;
        }
    }

    for (int face_id : { edge.lf, edge.rf }) {
        const auto face = result.fs.find(face_id);
        if (face == result.fs.end()) continue;
        const int boundary_edge_id = face->second.edge;
        const auto boundary = result.es.find(boundary_edge_id);
        if (boundary == result.es.end()) {
            throw std::logic_error("collapsed edge left a face without a boundary edge");
        }

        const bool left_degenerate =
            boundary->second.ltpr == boundary->second.ltsu;
        const bool right_degenerate =
            boundary->second.rtpr == boundary->second.rtsu;
        if (left_degenerate && right_degenerate) return source;
        if (left_degenerate || right_degenerate) {
            const std::optional<we_t> normalized =
                dissolve_edge(boundary_edge_id, result, 0);
            if (!normalized) return source;
            result = *normalized;
        }
    }
    return result;
}

std::optional<int> next_edge_at_vertex(int from_edge, int vertex, int face,
                                       int candidate, we_t& we) {
    const edge_t& edge = we.es.at(candidate);
    if (edge.vs == vertex && edge.rf == face && edge.rtpr == from_edge) return edge.ltsu;
    if (edge.vs == vertex && edge.lf == face && edge.ltsu == from_edge) return edge.rtpr;
    if (edge.ve == vertex && edge.rf == face && edge.rtsu == from_edge) return edge.ltpr;
    if (edge.ve == vertex && edge.lf == face && edge.ltpr == from_edge) return edge.rtsu;
    return std::nullopt;
}

std::optional<int> loop_continuation(int edge_id, int vertex, const edge_t& edge, we_t& we) {
    const int left_candidate = edge.vs == vertex ? edge.ltsu : edge.ltpr;
    const int right_candidate = edge.vs == vertex ? edge.rtpr : edge.rtsu;
    if (left_candidate == right_candidate) return left_candidate;

    const std::optional<int> left =
        next_edge_at_vertex(edge_id, vertex, edge.lf, left_candidate, we);
    const std::optional<int> right =
        next_edge_at_vertex(edge_id, vertex, edge.rf, right_candidate, we);
    if (left && right && *left == *right) return left;
    return std::nullopt;
}

std::set<int> MeshEdge_edge::to_vertices(const std::set<int>& edges, const we_t& we) {
    std::set<int> vertices;
    for (int edge_id : edges) {
        const edge_t& edge = we.es.at(edge_id);
        vertices.insert(edge.vs);
        vertices.insert(edge.ve);
    }
    return vertices;
}

st_t MeshEdge_edge::convert_selection(st_t& state) {
    if (state.selmode != "body" && state.selmode != "face" &&
        state.selmode != "edge" && state.selmode != "vertex") {
        throw std::invalid_argument("edge conversion requires body, face, edge, or vertex selection");
    }
    st_t converted = state;
    converted.selmode = "edge";
    converted.sel.clear();

    for (const selection_item_t& selection : state.sel) {
        const we_t& we = state.shapes.at(selection.first).sh;
        std::set<int> edges;
        if (state.selmode == "body") {
            for (const auto& [edge_id, edge] : we.es) edges.insert(edge_id);
        }
        else if (state.selmode == "face") {
            for (const auto& [edge_id, edge] : we.es) {
                if (selection.second.count(edge.lf) || selection.second.count(edge.rf)) {
                    edges.insert(edge_id);
                }
            }
        }
        else if (state.selmode == "edge") {
            edges = selection.second;
            for (int edge_id : selection.second) {
                const edge_t& edge = we.es.at(edge_id);
                for (int adjacent : { edge.ltpr, edge.ltsu, edge.rtpr, edge.rtsu }) {
                    edges.insert(adjacent);
                }
            }
        }
        else {
            for (const auto& [edge_id, edge] : we.es) {
                if (selection.second.count(edge.vs) || selection.second.count(edge.ve)) {
                    edges.insert(edge_id);
                }
            }
        }
        if (!edges.empty()) converted.sel.emplace_back(selection.first, std::move(edges));
    }
    return converted;
}

st_t MeshEdge_edge::select_more(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge select-more requires edge selection mode");
    }
    st_t selected = state;
    for (selection_item_t& selection : selected.sel) {
        we_t& we = selected.shapes.at(selection.first).sh;
        std::set<int> vertices = to_vertices(selection.second, we);
        for (const auto& [edge_id, edge] : we.es) {
            if (vertices.count(edge.vs) || vertices.count(edge.ve)) {
                selection.second.insert(edge_id);
            }
        }
    }
    return selected;
}

st_t MeshEdge_edge::select_less(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge select-less requires edge selection mode");
    }
    st_t selected = state;
    for (selection_item_t& selection : selected.sel) {
        const we_t& we = selected.shapes.at(selection.first).sh;
        const std::set<int> original = selection.second;
        std::set<int> interior;
        for (int edge_id : original) {
            const edge_t& edge = we.es.at(edge_id);
            if (original.count(edge.ltpr) && original.count(edge.ltsu) &&
                original.count(edge.rtpr) && original.count(edge.rtsu)) {
                interior.insert(edge_id);
            }
        }
        selection.second = std::move(interior);
    }
    selected.sel.erase(std::remove_if(selected.sel.begin(), selected.sel.end(),
                                      [](const selection_item_t& item) { return item.second.empty(); }), selected.sel.end());
    return selected;
}

std::set<int> MeshEdge_edge::select_loop(std::set<int>& edges, we_t& we) {
    std::set<int> result = edges;
    std::deque<int> work(edges.begin(), edges.end());
    std::set<std::pair<int, int>> visited;
    while (!work.empty()) {
        const int edge_id = work.front();
        work.pop_front();
        const edge_t& edge = we.es.at(edge_id);
        for (int vertex : { edge.vs, edge.ve }) {
            if (!visited.emplace(edge_id, vertex).second) continue;
            const std::optional<int> next = loop_continuation(edge_id, vertex, edge, we);
            if (next && result.insert(*next).second) work.push_back(*next);
        }
    }
    return result;
}

st_t MeshEdge_edge::select_loop(st_t& state) {
    if (state.selmode != "edge") return state;
    st_t selected = state;
    for (selection_item_t& selection : selected.sel) {
        selection.second = select_loop(selection.second, selected.shapes.at(selection.first).sh);
    }
    return selected;
}

std::pair<we_t, int> MeshEdge_edge::fast_cut(int edge_id, we_t& we) {
    edge_t& edge = we.es.at(edge_id);
    glm::vec3 position =
        (we.vs.at(edge.vs).pos + we.vs.at(edge.ve).pos) * 0.5f;
    return fast_cut(edge_id, position, we);
}

std::pair<we_t, int> MeshEdge_edge::fast_cut(int edge_id, const glm::vec3& position,
                                          we_t& source) {
    const edge_t template_edge = source.es.at(edge_id);
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z)) {
        throw std::invalid_argument("edge cut position must be finite");
    }
    const auto [new_ids, allocated] = MeshEdge_we::new_ids(1, source);
    const int new_vertex_id = new_ids.front();
    const int new_edge_id = new_vertex_id;
    const int edge_a = template_edge.ltpr;
    const int edge_b = template_edge.rtsu;

    we_t result = allocated;
    replace_edge_reference(result, edge_a, new_edge_id, edge_id);
    replace_edge_reference(result, edge_b, new_edge_id, edge_id);

    edge_t split_edge = template_edge;
    split_edge.vs = new_vertex_id;
    split_edge.ltsu = edge_id;
    split_edge.rtpr = edge_id;
    result.es.emplace(new_edge_id, split_edge);

    edge_t original_edge = template_edge;
    original_edge.ve = new_vertex_id;
    original_edge.rtsu = new_edge_id;
    original_edge.ltpr = new_edge_id;
    result.es.at(edge_id) = original_edge;

    result.vs.emplace(new_vertex_id, vtx_t{ new_edge_id, position });
    if (result.vs.at(template_edge.ve).edge == edge_id) {
        result.vs.at(template_edge.ve).edge = new_edge_id;
    }
    if (source.he.count(edge_id)) result.he.insert(new_edge_id);
    return { std::move(result), new_vertex_id };
}

st_t MeshEdge_edge::cut(int parts, st_t& state) {
    if (parts <= 1 || state.selmode != "edge") return state;
    st_t cut_state = state;
    cut_state.selmode = "vertex";
    cut_state.sel.clear();

    for (const selection_item_t& selection : state.sel) {
        const we_t& original = state.shapes.at(selection.first).sh;
        we_t updated = original;
        std::set<int> new_vertices;
        for (int edge_id : selection.second) {
            const edge_t initial_edge = updated.es.at(edge_id);
            const glm::vec3 start = updated.vs.at(initial_edge.vs).pos;
            const glm::vec3 end = updated.vs.at(initial_edge.ve).pos;
            int current_edge = edge_id;
            for (int part = 1; part < parts; ++part) {
                float fraction = static_cast<float>(part) / static_cast<float>(parts);
                glm::vec3 position = start + (end - start) * fraction;
                auto result = fast_cut(current_edge, position, updated);
                updated = std::move(result.first);
                current_edge = result.second;
                new_vertices.insert(result.second);
            }
        }
        if (!new_vertices.empty()) {
            cut_state.shapes.at(selection.first).sh = std::move(updated);
            cut_state.sel.emplace_back(selection.first, std::move(new_vertices));
        }
    }
    return cut_state;
}

st_t MeshEdge_edge::connect(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge connect requires edge selection mode");
    }
    st_t connected = state;
    connected.sel.clear();

    for (const selection_item_t& selection : state.sel) {
        const we_t& original = state.shapes.at(selection.first).sh;
        we_t cut_mesh = original;
        std::set<int> new_vertices;
        for (int edge_id : selection.second) {
            auto result = fast_cut(edge_id, cut_mesh);
            cut_mesh = std::move(result.first);
            new_vertices.insert(result.second);
        }

        we_t updated = cut_mesh;
        for (const auto& [face_id, vertices] : MeshEdge_vertex::per_face(new_vertices, cut_mesh)) {
            updated = MeshEdge_vertex::connect(face_id, vertices, updated);
        }
        const std::set<int> new_edges = MeshEdge_we::new_items(ITEM_EDGE, cut_mesh, updated);
        if (!selection.second.empty()) connected.shapes.at(selection.first).sh = std::move(updated);
        if (!new_edges.empty()) connected.sel.emplace_back(selection.first, new_edges);
    }
    return connected;
}

st_t MeshEdge_edge::dissolve(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge dissolve requires edge selection mode");
    }
    st_t dissolved = state;
    for (const selection_item_t& selection : state.sel) {
        shape_t& shape = dissolved.shapes.at(selection.first);
        shape.sh = ::dissolve_edges(selection.second, shape.sh);
    }
    dissolved.sel.clear();
    return dissolved;
}

st_t MeshEdge_edge::collapse(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge collapse requires edge selection mode");
    }

    st_t collapsed = state;
    collapsed.selmode = "vertex";
    collapsed.sel.clear();
    for (const selection_item_t& selection : state.sel) {
        const we_t& original = state.shapes.at(selection.first).sh;
        we_t mesh = original;
        for (int edge_id : selection.second) {
            mesh = collapse_edge(edge_id, mesh);
        }

        std::set<int> vertices = to_vertices(selection.second, original);
        for (auto vertex = vertices.begin(); vertex != vertices.end();) {
            if (!mesh.vs.count(*vertex)) vertex = vertices.erase(vertex);
            else ++vertex;
        }
        collapsed.shapes.at(selection.first).sh = std::move(mesh);
        if (!vertices.empty()) {
            collapsed.sel.emplace_back(selection.first, std::move(vertices));
        }
    }
    collapsed.saved = false;
    return collapsed;
}

st_t MeshEdge_edge::loop_cut(st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("loop cut requires edge selection mode");
    }

    st_t prepared = state;
    prepared.sel.clear();
    std::map<int, std::set<int>> face_selection;
    std::set<int> body_shapes;

    for (selection_item_t& selection : state.sel) {
        shape_t& original = state.shapes.at(selection.first);
        body_shapes.insert(selection.first);
        if (selection.second.empty()) continue;

        const int first_edge = *selection.second.begin();
        const edge_t& edge = original.sh.es.at(first_edge);
        std::set<int> left = collect_faces(edge.lf, selection.second, original.sh);
        std::set<int> right = collect_faces(edge.rf, selection.second, original.sh);
        if (!proper_division(left, right, original.sh)) continue;

        int clone_id = prepared.onext;
        while (prepared.shapes.count(clone_id)) ++clone_id;
        shape_t clone = original;
        clone.id = clone_id;
        clone.name += "_cut";
        prepared.shapes.emplace(clone_id, std::move(clone));
        prepared.onext = clone_id + 1;
        body_shapes.insert(clone_id);

        face_selection[selection.first].insert(left.begin(), left.end());
        face_selection[clone_id].insert(right.begin(), right.end());
    }

    prepared.selmode = "face";
    for (auto& [shape_id, faces] : face_selection) {
        prepared.sel.emplace_back(shape_id, std::move(faces));
    }
    st_t cut = MeshEdge_face_cmd::dissolve(prepared);
    cut.selmode = "body";
    cut.sel.clear();
    for (int shape_id : body_shapes) {
        cut.sel.emplace_back(shape_id, std::set<int>{});
    }
    return cut;
}

std::set<int> MeshEdge_edge::hardness(int edge, const std::string& hardness,
                                   std::set<int>& hard_edges) {
    std::set<int> updated = hard_edges;
    if (hardness == "hard") updated.insert(edge);
    else if (hardness == "soft") updated.erase(edge);
    else throw std::invalid_argument("edge hardness must be hard or soft");
    return updated;
}

st_t MeshEdge_edge::hardness(const std::string& hardness, st_t& state) {
    if (state.selmode != "edge") {
        throw std::invalid_argument("edge hardness requires edge selection mode");
    }
    st_t updated = state;
    for (const selection_item_t& selection : state.sel) {
        we_t& we = updated.shapes.at(selection.first).sh;
        for (int edge : selection.second) {
            we.he = MeshEdge_edge::hardness(edge, hardness, we.he);
        }
    }
    return updated;
}

std::set<int> MeshEdge_edge::collect_faces(int start_face, std::set<int>& cut_edges, we_t& we) {
    std::set<int> visited;
    std::deque<int> pending = { start_face };
    while (!pending.empty()) {
        const int face_id = pending.front();
        pending.pop_front();
        if (!visited.insert(face_id).second) continue;
        for (int edge_id : face_loop(face_id, we).edges) {
            if (cut_edges.count(edge_id)) continue;
            const edge_t& edge = we.es.at(edge_id);
            const int other_face = edge.lf == face_id ? edge.rf : edge.lf;
            if (we.fs.count(other_face) && !visited.count(other_face)) {
                pending.push_back(other_face);
            }
        }
    }
    return visited;
}

bool MeshEdge_edge::proper_division(std::set<int>& left, std::set<int>& right, we_t& we) {
    if (left.size() + right.size() != we.fs.size()) return false;
    for (int face : left) {
        if (right.count(face)) return false;
    }
    return true;
}