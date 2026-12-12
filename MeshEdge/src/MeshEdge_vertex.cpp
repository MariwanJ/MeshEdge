// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_vertex.h"
#include <algorithm>
#include <limits>
#include <optional>
#include <stdexcept>
#include <tuple>

namespace {
    struct face_cycle_t {
        std::vector<int> vertices;
        std::vector<int> edges;
    };

    face_cycle_t face_cycle(int face_id, const we_t& we) {
        const int start_edge = we.fs.at(face_id).edge;
        int edge_id = start_edge;
        face_cycle_t cycle;
        std::set<int> visited;

        for (;;) {
            if (!visited.insert(edge_id).second) {
                if (edge_id == start_edge) break;
                throw std::logic_error("face traversal encountered a cycle that does not return to its start");
            }

            const edge_t& edge = we.es.at(edge_id);
            int vertex;
            int next_edge;
            if (edge.lf == face_id) {
                vertex = edge.vs;
                next_edge = edge.ltpr;
            }
            else if (edge.rf == face_id) {
                vertex = edge.ve;
                next_edge = edge.rtpr;
            }
            else {
                throw std::logic_error("face traversal encountered an edge outside the face");
            }

            cycle.vertices.push_back(vertex);
            cycle.edges.push_back(edge_id);
            edge_id = next_edge;
        }

        if (cycle.edges.size() < 3 || cycle.vertices.size() != cycle.edges.size()) {
            throw std::logic_error("face boundary is not a polygon");
        }
        return cycle;
    }

    void set_face_cycle_links(we_t& we, int face_id, const std::vector<int>& cycle) {
        if (cycle.size() < 3) throw std::invalid_argument("a face must have at least three edges");
        for (size_t i = 0; i < cycle.size(); ++i) {
            edge_t& edge = we.es.at(cycle[i]);
            const int next = cycle[(i + 1) % cycle.size()];
            const int previous = cycle[(i + cycle.size() - 1) % cycle.size()];
            if (edge.lf == face_id) {
                edge.ltpr = next;
                edge.ltsu = previous;
            }
            else if (edge.rf == face_id) {
                edge.rtpr = next;
                edge.rtsu = previous;
            }
            else {
                throw std::logic_error("face cycle contains an edge not incident to that face");
            }
        }
    }

    void patch_edge_reference(we_t& we, int edge_id, int replacement, int removed_edge) {
        edge_t& edge = we.es.at(edge_id);
        if (edge.ltsu == removed_edge) edge.ltsu = replacement;
        else if (edge.ltpr == removed_edge) edge.ltpr = replacement;
        else if (edge.rtsu == removed_edge) edge.rtsu = replacement;
        else if (edge.rtpr == removed_edge) edge.rtpr = replacement;
        else throw std::logic_error("adjacent edge does not reference the removed edge");
    }

    std::optional<we_t> dissolve_edge(int edge_id, const we_t& source, size_t depth = 0) {
        if (depth > source.es.size()) throw std::logic_error("edge dissolution did not converge");

        const edge_t edge = source.es.at(edge_id);
        const bool remove_left = edge.ltpr == edge.ltsu;
        const int face_remove = remove_left ? edge.lf : edge.rf;
        const int face_keep = remove_left ? edge.rf : edge.lf;
        if (face_remove == face_keep) return std::nullopt;
        const face_cycle_t removed_cycle = face_cycle(face_remove, source);

        we_t result = source;
        for (int boundary_edge_id : removed_cycle.edges) {
            if (boundary_edge_id == edge_id) continue;
            edge_t& boundary_edge = result.es.at(boundary_edge_id);
            if ((boundary_edge.lf == face_remove && boundary_edge.rf == face_keep) ||
                (boundary_edge.rf == face_remove && boundary_edge.lf == face_keep)) {
                return std::nullopt;
            }
            if (boundary_edge.lf == face_remove) boundary_edge.lf = face_keep;
            else if (boundary_edge.rf == face_remove) boundary_edge.rf = face_keep;
            else throw std::logic_error("removed face boundary has inconsistent face references");
        }

        patch_edge_reference(result, edge.ltpr, edge.rtsu, edge_id);
        patch_edge_reference(result, edge.ltsu, edge.rtpr, edge_id);
        patch_edge_reference(result, edge.rtpr, edge.ltsu, edge_id);
        patch_edge_reference(result, edge.rtsu, edge.ltpr, edge_id);

        result.es.erase(edge_id);
        result.he.erase(edge_id);
        result.fs.erase(face_remove);
        result.fs.at(face_keep).edge = edge.ltpr;
        result.vs = MeshEdge_vertex::patch_vertex(edge.vs, edge.rtpr, result.vs);
        result.vs = MeshEdge_vertex::patch_vertex(edge.ve, edge.rtsu, result.vs);

        const edge_t& keep_edge = result.es.at(result.fs.at(face_keep).edge);
        int degenerate_edge = 0;
        if (keep_edge.lf == face_keep && keep_edge.ltpr == keep_edge.ltsu) {
            degenerate_edge = result.fs.at(face_keep).edge;
        }
        else if (keep_edge.rf == face_keep && keep_edge.rtpr == keep_edge.rtsu) {
            degenerate_edge = result.fs.at(face_keep).edge;
        }
        if (degenerate_edge != 0) return dissolve_edge(degenerate_edge, result, depth + 1);
        return result;
    }

    glm::vec3 face_normal(int face_id, const we_t& we) {
        const face_cycle_t cycle = face_cycle(face_id, we);
        std::vector<glm::vec3> positions;
        positions.reserve(cycle.vertices.size());
        for (int vertex : cycle.vertices) positions.push_back(we.vs.at(vertex).pos);

        if (positions.size() < 3) return glm::vec3(0.0f);

        glm::vec3 normal(0.0f);
        for (size_t i = 0; i < positions.size(); ++i) {
            const glm::vec3& current = positions[i];
            const glm::vec3& next = positions[(i + 1) % positions.size()];
            normal.x += (current.y - next.y) * (current.z + next.z);
            normal.y += (current.z - next.z) * (current.x + next.x);
            normal.z += (current.x - next.x) * (current.y + next.y);
        }

        const float length = glm::length(normal);
        return length == 0.0f ? glm::vec3(0.0f) : normal / length;
    }

    int next_free_id(const we_t& we) {
        int next = we.next_id;
        if (!we.es.empty()) next = std::max(next, we.es.rbegin()->first + 1);
        if (!we.vs.empty()) next = std::max(next, we.vs.rbegin()->first + 1);
        if (!we.fs.empty()) next = std::max(next, we.fs.rbegin()->first + 1);
        return next;
    }

    std::vector<int> cycle_path(const face_cycle_t& cycle, size_t start, size_t end) {
        std::vector<int> path;
        for (size_t i = start; i != end; i = (i + 1) % cycle.edges.size()) {
            path.push_back(cycle.edges[i]);
        }
        return path;
    }

    bool adjacent_vertices(const face_cycle_t& cycle, size_t a, size_t b) {
        return (a + 1) % cycle.vertices.size() == b ||
            (b + 1) % cycle.vertices.size() == a;
    }

    template <class VertexRange>
    std::vector<glm::vec3> bounding_box_for(const VertexRange& vertex_ids, const we_t& we) {
        if (vertex_ids.begin() == vertex_ids.end()) {
            throw std::invalid_argument("cannot calculate a bounding box for an empty vertex set");
        }

        glm::vec3 minimum(std::numeric_limits<float>::max());
        glm::vec3 maximum(std::numeric_limits<float>::lowest());
        for (int vertex_id : vertex_ids) {
            const glm::vec3& position = we.vs.at(vertex_id).pos;
            minimum = glm::min(minimum, position);
            maximum = glm::max(maximum, position);
        }
        return { minimum, maximum };
    }
}

int MeshEdge_vertex::other(int vertex, const edge_t& edge) {
    if (edge.vs == vertex) return edge.ve;
    if (edge.ve == vertex) return edge.vs;
    throw std::invalid_argument("vertex is not incident to the supplied edge");
}

glm::vec3 MeshEdge_vertex::pos(int vertex, const we_t& we) {
    return pos(vertex, we.vs);
}

glm::vec3 MeshEdge_vertex::pos(int vertex, const std::map<int, vtx_t>& vertices) {
    return vertices.at(vertex).pos;
}

glm::vec3 MeshEdge_vertex::center(const we_t& we) {
    glm::vec3 sum(0.0f);
    if (we.vs.empty()) throw std::invalid_argument("cannot calculate the center of an empty mesh");
    for (const auto& entry : we.vs) sum += entry.second.pos;
    return sum / static_cast<float>(we.vs.size());
}

glm::vec3 MeshEdge_vertex::center(const std::set<int>& vertices, const we_t& we) {
    if (vertices.empty()) throw std::invalid_argument("cannot calculate the center of an empty vertex set");
    glm::vec3 sum(0.0f);
    for (int vertex : vertices) sum += we.vs.at(vertex).pos;
    return sum / static_cast<float>(vertices.size());
}

glm::vec3 MeshEdge_vertex::center(const std::vector<int>& vertices, const we_t& we) {
    if (vertices.empty()) throw std::invalid_argument("cannot calculate the center of an empty vertex list");
    glm::vec3 sum(0.0f);
    for (int vertex : vertices) sum += we.vs.at(vertex).pos;
    return sum / static_cast<float>(vertices.size());
}

std::vector<glm::vec3> MeshEdge_vertex::bounding_box(const we_t& we) {
    std::vector<int> vertices;
    vertices.reserve(we.vs.size());
    for (const auto& entry : we.vs) vertices.push_back(entry.first);
    return bounding_box(vertices, we);
}

std::vector<glm::vec3> MeshEdge_vertex::bounding_box(const std::set<int>& vertices, const we_t& we) {
    return bounding_box_for(vertices, we);
}

std::vector<glm::vec3> MeshEdge_vertex::bounding_box(const std::vector<int>& vertices, const we_t& we) {
    return bounding_box_for(vertices, we);
}

glm::vec3 MeshEdge_vertex::normal(int vertex, const we_t& we) {
    std::set<int> face_ids = MeshEdge_vertex::fold([](int, int face, const edge_t&, std::set<int> acc) {
        acc.insert(face);
        return acc;
                                                }, std::set<int>(), vertex, we);

    glm::vec3 sum(0.0f);
    for (int face : face_ids) sum += face_normal(face, we);
    const float length = glm::length(sum);
    return length == 0.0f ? glm::vec3(0.0f) : sum / length;
}

std::map<int, std::set<int>> MeshEdge_vertex::per_face(const std::set<int>& vertices, const we_t& we) {
    std::map<int, std::set<int>> result;
    for (int vertex : vertices) {
        result = fold([vertex](int, int face, const edge_t&, std::map<int, std::set<int>> acc) {
            acc[face].insert(vertex);
            return acc;
                      }, result, vertex, we);
    }
    return result;
}

std::map<int, std::set<int>> MeshEdge_vertex::per_face(const std::vector<int>& vertices, const we_t& we) {
    return per_face(std::set<int>(vertices.begin(), vertices.end()), we);
}

std::set<int> MeshEdge_vertex::face_vertices(int face, const we_t& we) {
    const face_cycle_t cycle = face_cycle(face, we);
    return std::set<int>(cycle.vertices.begin(), cycle.vertices.end());
}

st_t MeshEdge_vertex::convert_selection(const st_t& state) {
    if (state.selmode == "vertex") return select_more(state);

    st_t converted = state;
    converted.selmode = "vertex";
    converted.sel.clear();

    for (const selection_item_t& selection : state.sel) {
        const auto shape_it = state.shapes.find(selection.first);
        if (shape_it == state.shapes.end()) throw std::out_of_range("selected shape does not exist");

        const we_t& we = shape_it->second.sh;
        std::set<int> vertices;
        if (state.selmode == "body") {
            for (const auto& entry : we.vs) vertices.insert(entry.first);
        }
        else if (state.selmode == "face") {
            for (int face : selection.second) {
                const std::set<int> face_vs = face_vertices(face, we);
                vertices.insert(face_vs.begin(), face_vs.end());
            }
        }
        else if (state.selmode == "edge") {
            for (int edge_id : selection.second) {
                const edge_t& edge = we.es.at(edge_id);
                vertices.insert(edge.vs);
                vertices.insert(edge.ve);
            }
        }
        else {
            throw std::invalid_argument("unsupported selection mode for vertex conversion");
        }
        if (!vertices.empty()) converted.sel.emplace_back(selection.first, std::move(vertices));
    }
    return converted;
}

st_t MeshEdge_vertex::select_more(const st_t& state) {
    if (state.selmode != "vertex") throw std::invalid_argument("select_more requires vertex selection mode");
    st_t selected = state;
    for (selection_item_t& selection : selected.sel) {
        const auto shape_it = selected.shapes.find(selection.first);
        if (shape_it == selected.shapes.end()) throw std::out_of_range("selected shape does not exist");
        const we_t& we = shape_it->second.sh;
        const std::set<int> original = selection.second;
        for (int vertex : original) {
            const std::set<int> neighbors = MeshEdge_vertex::fold([vertex](int, int, const edge_t& edge, std::set<int> acc) {
                acc.insert(other(vertex, edge));
                return acc;
                                                               }, std::set<int>(), vertex, we);
            selection.second.insert(neighbors.begin(), neighbors.end());
        }
    }
    return selected;
}

st_t MeshEdge_vertex::select_less(const st_t& state) {
    if (state.selmode != "vertex") throw std::invalid_argument("select_less requires vertex selection mode");
    st_t selected = state;
    for (selection_item_t& selection : selected.sel) {
        const auto shape_it = selected.shapes.find(selection.first);
        if (shape_it == selected.shapes.end()) throw std::out_of_range("selected shape does not exist");
        const we_t& we = shape_it->second.sh;
        const std::set<int> original = selection.second;
        std::set<int> interior;
        for (int vertex : original) {
            const std::set<int> neighbors = MeshEdge_vertex::fold([vertex](int, int, const edge_t& edge, std::set<int> acc) {
                acc.insert(other(vertex, edge));
                return acc;
                                                               }, std::set<int>(), vertex, we);
            if (std::includes(original.begin(), original.end(), neighbors.begin(), neighbors.end())) {
                interior.insert(vertex);
            }
        }
        selection.second = std::move(interior);
    }
    selected.sel.erase(std::remove_if(selected.sel.begin(), selected.sel.end(),
                                      [](const selection_item_t& item) { return item.second.empty(); }), selected.sel.end());
    return selected;
}

std::map<int, vtx_t> MeshEdge_vertex::patch_vertex(int vertex, int incident_edge,
                                                const std::map<int, vtx_t>& vertices) {
    std::map<int, vtx_t> patched = vertices;
    vtx_t& record = patched.at(vertex);
    if (record.edge != incident_edge) record.edge = incident_edge;
    return patched;
}

we_t MeshEdge_vertex::dissolve(int vertex, const we_t& we) {
    const edge_t& edge = we.es.at(we.vs.at(vertex).edge);
    const int edge_to_dissolve =
        edge.vs == vertex && edge.ltsu == edge.rtpr ? edge.ltsu :
        edge.ve == vertex && edge.rtsu == edge.ltpr ? edge.rtsu : -1;
    if (edge_to_dissolve < 0) throw std::invalid_argument("vertex is not a two-edge winged vertex");

    const std::optional<we_t> result = dissolve_edge(edge_to_dissolve, we);
    return result ? *result : we;
}

std::pair<we_t, int> MeshEdge_vertex::force_connect(int start_vertex, int end_vertex, int face,
                                                 const we_t& we) {
    if (start_vertex == end_vertex) throw std::invalid_argument("cannot connect a vertex to itself");
    const face_cycle_t cycle = face_cycle(face, we);
    const auto start_it = std::find(cycle.vertices.begin(), cycle.vertices.end(), start_vertex);
    const auto end_it = std::find(cycle.vertices.begin(), cycle.vertices.end(), end_vertex);
    if (start_it == cycle.vertices.end() || end_it == cycle.vertices.end()) {
        throw std::invalid_argument("both vertices must lie on the selected face");
    }
    const size_t start = static_cast<size_t>(start_it - cycle.vertices.begin());
    const size_t end = static_cast<size_t>(end_it - cycle.vertices.begin());
    if (adjacent_vertices(cycle, start, end)) {
        throw std::invalid_argument("vertices are already joined by a face boundary edge");
    }

    const int first_id = next_free_id(we);
    const int new_face = first_id;
    const int new_edge = first_id + 1;
    we_t result = we;

    std::vector<int> original_cycle(1, new_edge);
    const std::vector<int> original_path = cycle_path(cycle, start, end);
    original_cycle.insert(original_cycle.end(), original_path.begin(), original_path.end());

    std::vector<int> added_cycle(1, new_edge);
    const std::vector<int> added_path = cycle_path(cycle, end, start);
    added_cycle.insert(added_cycle.end(), added_path.begin(), added_path.end());

    for (int edge_id : added_path) {
        edge_t& edge = result.es.at(edge_id);
        if (edge.lf == face) edge.lf = new_face;
        else if (edge.rf == face) edge.rf = new_face;
        else throw std::logic_error("face boundary edge has inconsistent face references");
    }

    edge_t diagonal;
    diagonal.vs = start_vertex;
    diagonal.ve = end_vertex;
    diagonal.lf = new_face;
    diagonal.rf = face;
    result.es.emplace(new_edge, diagonal);
    result.fs.emplace(new_face, face_t{ new_edge, we.fs.at(face).mat });
    result.fs.at(face).edge = new_edge;

    set_face_cycle_links(result, face, original_cycle);
    set_face_cycle_links(result, new_face, added_cycle);
    if (glm::length(face_normal(face, result)) == 0.0f ||
        glm::length(face_normal(new_face, result)) == 0.0f) {
        throw std::invalid_argument("connection would create a face with an undefined normal");
    }
    result.next_id = new_edge + 1;
    return { std::move(result), new_face };
}

we_t MeshEdge_vertex::connect(int face, const std::set<int>& vertices, const we_t& we) {
    if (vertices.size() < 2) return we;
    we_t result = we;
    std::set<int> remaining = vertices;
    std::set<int> faces{ face };
    std::set<std::tuple<int, int, int>> rejected;

    struct candidate_t {
        float distance;
        int face;
        int first;
        int second;
    };

    while (remaining.size() > 1) {
        std::optional<candidate_t> best;
        for (int candidate_face : faces) {
            const face_cycle_t cycle = face_cycle(candidate_face, result);
            for (auto first = remaining.begin(); first != remaining.end(); ++first) {
                auto second = first;
                for (++second; second != remaining.end(); ++second) {
                    const auto first_pos = std::find(cycle.vertices.begin(), cycle.vertices.end(), *first);
                    const auto second_pos = std::find(cycle.vertices.begin(), cycle.vertices.end(), *second);
                    if (first_pos == cycle.vertices.end() || second_pos == cycle.vertices.end()) continue;
                    const size_t first_index = static_cast<size_t>(first_pos - cycle.vertices.begin());
                    const size_t second_index = static_cast<size_t>(second_pos - cycle.vertices.begin());
                    if (adjacent_vertices(cycle, first_index, second_index)) continue;
                    if (rejected.count({ candidate_face, *first, *second })) continue;

                    candidate_t candidate{
                        glm::distance(result.vs.at(*first).pos, result.vs.at(*second).pos),
                        candidate_face, *first, *second
                    };
                    if (!best || std::tie(candidate.distance, candidate.face, candidate.first, candidate.second) <
                        std::tie(best->distance, best->face, best->first, best->second)) {
                        best = candidate;
                    }
                }
            }
        }

        if (!best) break;
        std::pair<we_t, int> split;
        try {
            split = force_connect(best->first, best->second, best->face, result);
        }
        catch (const std::invalid_argument&) {
            rejected.emplace(best->face, best->first, best->second);
            continue;
        }
        result = std::move(split.first);
        faces.insert(split.second);
        remaining.erase(best->first);
        remaining.erase(best->second);
    }
    return result;
}