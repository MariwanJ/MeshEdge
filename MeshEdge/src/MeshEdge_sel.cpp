// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_sel.h"
#include "MeshEdge_edge.h"
#include "MeshEdge_face.h"
#include "MeshEdge_vertex.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <random>
#include <stdexcept>

namespace {
    using selection_map_t = std::map<int, std::set<int>>;

    std::set<int> all_items(const we_t& we, const std::string& mode) {
        std::set<int> items;
        if (mode == "vertex") {
            for (const auto& [id, item] : we.vs) {
                (void)item;
                items.insert(id);
            }
        }
        else if (mode == "edge") {
            for (const auto& [id, item] : we.es) {
                (void)item;
                items.insert(id);
            }
        }
        else if (mode == "face") {
            for (const auto& [id, item] : we.fs) {
                (void)item;
                items.insert(id);
            }
        }
        else if (mode != "body") {
            throw std::invalid_argument("unknown selection mode: " + mode);
        }
        return mode == "body" ? std::set<int>{ 0 } : items;
    }

    std::set<int> valid_items(const we_t& we, const std::set<int>& items,
                              const std::string& mode) {
        if (mode == "body") return items;
        const std::set<int> available = all_items(we, mode);
        std::set<int> valid;
        std::set_intersection(items.begin(), items.end(), available.begin(),
                              available.end(), std::inserter(valid, valid.end()));
        return valid;
    }

    std::vector<selection_item_t> validate_selection(
        const st_t& state, const std::vector<selection_item_t>& selection,
        const std::string& mode) {
        std::vector<selection_item_t> result;
        for (const selection_item_t& selected : selection) {
            const auto shape = state.shapes.find(selected.first);
            if (shape == state.shapes.end()) continue;
            std::set<int> items = valid_items(shape->second.sh, selected.second, mode);
            result.emplace_back(selected.first, std::move(items));
        }
        return result;
    }

    selection_map_t as_map(const std::vector<selection_item_t>& selection) {
        selection_map_t result;
        for (const selection_item_t& item : selection) {
            result[item.first] = item.second;
        }
        return result;
    }

    std::vector<selection_item_t> as_vector(const selection_map_t& selection) {
        std::vector<selection_item_t> result;
        for (const auto& [shape_id, items] : selection) {
            if (!items.empty()) result.emplace_back(shape_id, items);
        }
        return result;
    }

    struct similarity_template_t {
        int size = 0;
        double dot_sum = 0.0;
        double square_sum = 0.0;
    };

    similarity_template_t make_vertex_template(int vertex, const we_t& we) {
        const glm::vec3 center = MeshEdge_vertex::pos(vertex, we);
        const std::vector<glm::vec3> vectors = MeshEdge_vertex::fold(
            [vertex, &we, &center](int, int, const edge_t& edge,
                                   std::vector<glm::vec3> result) {
                                       const int other_vertex = MeshEdge_vertex::other(vertex, edge);
                                       result.push_back(MeshEdge_vertex::pos(other_vertex, we) - center);
                                       return result;
            }, std::vector<glm::vec3>{}, vertex, we);

        double dot_sum = 0.0;
        double square_sum = 0.0;
        if (vectors.size() >= 2) {
            for (size_t i = 0; i < vectors.size(); ++i) {
                dot_sum += std::abs(static_cast<double>(
                    glm::dot(vectors[i], vectors[(i + 1) % vectors.size()])));
                square_sum += static_cast<double>(glm::dot(vectors[i], vectors[i]));
            }
        }
        return { static_cast<int>(vectors.size()), dot_sum, square_sum };
    }

    double edge_dot(int edge_id, int vertex, const glm::vec3& position,
                    const glm::vec3& edge_vector, const we_t& we) {
        const edge_t& edge = we.es.at(edge_id);
        const glm::vec3 adjacent_vector =
            position - MeshEdge_vertex::pos(MeshEdge_vertex::other(vertex, edge), we);
        return std::abs(static_cast<double>(glm::dot(adjacent_vector, edge_vector)));
    }

    similarity_template_t make_edge_template(int edge_id, const we_t& we) {
        const edge_t& edge = we.es.at(edge_id);
        const glm::vec3 start_position = MeshEdge_vertex::pos(edge.vs, we);
        const glm::vec3 end_position = MeshEdge_vertex::pos(edge.ve, we);
        const glm::vec3 edge_vector = start_position - end_position;
        const double dot_sum =
            edge_dot(edge.ltpr, edge.ve, end_position, edge_vector, we) +
            edge_dot(edge.rtsu, edge.ve, end_position, edge_vector, we) +
            edge_dot(edge.ltsu, edge.vs, start_position, edge_vector, we) +
            edge_dot(edge.rtpr, edge.vs, start_position, edge_vector, we);
        const double square_sum = static_cast<double>(glm::dot(edge_vector, edge_vector));
        return { 0, dot_sum, square_sum };
    }

    similarity_template_t make_face_template(int face_id, const we_t& we) {
        const std::vector<int> vertices = MeshEdge_face::surrounding_vertices(face_id, we);
        double dot_sum = 0.0;
        double square_sum = 0.0;
        if (vertices.size() >= 2) {
            std::vector<glm::vec3> positions;
            positions.reserve(vertices.size());
            for (int vertex : vertices) positions.push_back(MeshEdge_vertex::pos(vertex, we));
            for (size_t i = 0; i < positions.size(); ++i) {
                const glm::vec3 edge = positions[i] - positions[(i + 1) % positions.size()];
                const glm::vec3 next_edge =
                    positions[(i + 1) % positions.size()] -
                    positions[(i + 2) % positions.size()];
                dot_sum += static_cast<double>(glm::dot(edge, next_edge));
                square_sum += static_cast<double>(glm::dot(edge, edge));
            }
        }
        return { static_cast<int>(vertices.size()), dot_sum, square_sum };
    }

    bool relatively_equal(double a, double b) {
        constexpr double tolerance = 1.0e-5;
        if (std::abs(a) < tolerance) return std::abs(b) < tolerance;
        if (std::abs(a) > std::abs(b)) {
            return std::abs(a - b) / std::abs(a) < tolerance;
        }
        return std::abs(a - b) / std::abs(b) < tolerance;
    }

    bool matches_template(const similarity_template_t& candidate,
                          const similarity_template_t& reference) {
        return candidate.size == reference.size &&
            relatively_equal(candidate.dot_sum, reference.dot_sum) &&
            relatively_equal(candidate.square_sum, reference.square_sum);
    }

    template <typename Table, typename Predicate>
    std::set<int> filtered_items(const Table& table, Predicate predicate) {
        std::set<int> result;
        for (const auto& [id, item] : table) {
            if (predicate(id, item)) result.insert(id);
        }
        return result;
    }
}

st_t MeshEdge_sel::convert_selection(const std::string& type, const st_t& state) {
    if (type == "vertex") return MeshEdge_vertex::convert_selection(state);
    if (type == "edge") {
        st_t mutable_state = state;
        return MeshEdge_edge::convert_selection(mutable_state);
    }
    if (type == "face") return MeshEdge_face::convert_selection(state);
    if (type == "body") {
        st_t converted = state;
        converted.selmode = "body";
        converted.sel.clear();
        for (const selection_item_t& selection : state.sel) {
            if (!state.shapes.count(selection.first)) {
                throw std::out_of_range("selected shape does not exist");
            }
            converted.sel.emplace_back(selection.first, std::set<int>{ 0 });
        }
        return converted;
    }
    throw std::invalid_argument("unknown selection mode: " + type);
}

st_t MeshEdge_sel::select_all(const st_t& state, const std::string& mode) {
    st_t selected = state;
    selected.selmode = mode;
    selected.sel.clear();
    if (mode == "body" || state.sel.empty()) {
        for (const auto& [shape_id, shape] : state.shapes) {
            std::set<int> items = all_items(shape.sh, mode);
            selected.sel.emplace_back(shape_id, std::move(items));
        }
    }
    else {
        for (const selection_item_t& previous : state.sel) {
            const auto shape = state.shapes.find(previous.first);
            if (shape == state.shapes.end()) continue;
            std::set<int> items = all_items(shape->second.sh, mode);
            selected.sel.emplace_back(previous.first, std::move(items));
        }
    }
    return selected;
}

st_t MeshEdge_sel::select_more(const st_t& state) {
    if (state.selmode == "vertex") return MeshEdge_vertex::select_more(state);
    if (state.selmode == "edge") {
        st_t mutable_state = state;
        return MeshEdge_edge::select_more(mutable_state);
    }
    if (state.selmode == "face") return MeshEdge_face::select_more(state);
    if (state.selmode == "body") return state;
    throw std::invalid_argument("unknown selection mode: " + state.selmode);
}

st_t MeshEdge_sel::select_less(const st_t& state) {
    if (state.selmode == "vertex") return MeshEdge_vertex::select_less(state);
    if (state.selmode == "edge") {
        st_t mutable_state = state;
        return MeshEdge_edge::select_less(mutable_state);
    }
    if (state.selmode == "face") return MeshEdge_face::select_less(state);
    if (state.selmode == "body") return state;
    throw std::invalid_argument("unknown selection mode: " + state.selmode);
}

st_t MeshEdge_sel::select_hard_edges(const st_t& state) {
    st_t selected = state;
    selected.selmode = "edge";
    selected.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> items = valid_items(shape.sh, shape.sh.he, "edge");
        if (!items.empty()) selected.sel.emplace_back(shape_id, std::move(items));
    }
    return selected;
}

st_t MeshEdge_sel::select_vertices_with(int edge_count, const st_t& state) {
    st_t selected = state;
    selected.selmode = "vertex";
    selected.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> items = filtered_items(shape.sh.vs,
                                             [&shape, edge_count](int vertex_id, const vtx_t&) {
                                                 const int count = MeshEdge_vertex::fold(
                                                     [](int, int, const edge_t&, int total) { return total + 1; },
                                                     0, vertex_id, shape.sh);
                                                 return count == edge_count;
                                             });
        if (!items.empty()) selected.sel.emplace_back(shape_id, std::move(items));
    }
    return selected;
}

st_t MeshEdge_sel::select_faces_with(int vertex_count, const st_t& state) {
    st_t selected = state;
    selected.selmode = "face";
    selected.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> items = filtered_items(shape.sh.fs,
                                             [&shape, vertex_count](int face_id, const face_t&) {
                                                 return static_cast<int>(
                                                     MeshEdge_face::surrounding_vertices(face_id, shape.sh).size()) ==
                                                     vertex_count;
                                             });
        if (!items.empty()) selected.sel.emplace_back(shape_id, std::move(items));
    }
    return selected;
}

st_t MeshEdge_sel::select_similar(const st_t& state) {
    if (state.sel.size() != 1 || state.selmode == "body") return state;
    const selection_item_t& selection = state.sel.front();
    const auto selected_shape = state.shapes.find(selection.first);
    if (selected_shape == state.shapes.end()) return state;

    std::vector<similarity_template_t> templates;
    for (int item : selection.second) {
        if (state.selmode == "vertex" && selected_shape->second.sh.vs.count(item)) {
            templates.push_back(make_vertex_template(item, selected_shape->second.sh));
        }
        else if (state.selmode == "edge" && selected_shape->second.sh.es.count(item)) {
            templates.push_back(make_edge_template(item, selected_shape->second.sh));
        }
        else if (state.selmode == "face" && selected_shape->second.sh.fs.count(item)) {
            templates.push_back(make_face_template(item, selected_shape->second.sh));
        }
    }

    st_t selected = state;
    selected.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> items;
        if (state.selmode == "vertex") {
            for (const auto& [item, vertex] : shape.sh.vs) {
                (void)vertex;
                const auto candidate = make_vertex_template(item, shape.sh);
                if (std::any_of(templates.begin(), templates.end(),
                                [&candidate](const similarity_template_t& reference) {
                                    return matches_template(candidate, reference);
                                })) items.insert(item);
            }
        }
        else if (state.selmode == "edge") {
            for (const auto& [item, edge] : shape.sh.es) {
                (void)edge;
                const auto candidate = make_edge_template(item, shape.sh);
                if (std::any_of(templates.begin(), templates.end(),
                                [&candidate](const similarity_template_t& reference) {
                                    return matches_template(candidate, reference);
                                })) items.insert(item);
            }
        }
        else if (state.selmode == "face") {
            for (const auto& [item, face] : shape.sh.fs) {
                (void)face;
                const auto candidate = make_face_template(item, shape.sh);
                if (std::any_of(templates.begin(), templates.end(),
                                [&candidate](const similarity_template_t& reference) {
                                    return matches_template(candidate, reference);
                                })) items.insert(item);
            }
        }
        else {
            return state;
        }
        if (!items.empty()) selected.sel.emplace_back(shape_id, std::move(items));
    }
    return selected;
}

st_t MeshEdge_sel::select_random(int percentage, const st_t& state) {
    if (state.selmode == "body") return state;
    if (percentage < 0 || percentage > 100) {
        throw std::invalid_argument("random selection percentage must be between 0 and 100");
    }
    std::mt19937 generator(std::random_device{}());
    std::uniform_real_distribution<double> distribution(0.0, 1.0);
    const double threshold = static_cast<double>(percentage) / 100.0;

    st_t selected = state;
    selected.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> items;
        for (int item : all_items(shape.sh, state.selmode)) {
            if (distribution(generator) < threshold) items.insert(item);
        }
        if (!items.empty()) selected.sel.emplace_back(shape_id, std::move(items));
    }
    return selected;
}

st_t MeshEdge_sel::save_selection(const st_t& state) {
    st_t saved = state;
    saved.ssel = state.sel;
    saved.sselmode = state.selmode;
    return saved;
}

st_t MeshEdge_sel::load_selection(const st_t& state) {
    st_t loaded = state;
    loaded.selmode = state.sselmode;
    loaded.sel = validate_selection(state, state.ssel, state.sselmode);
    return loaded;
}

st_t MeshEdge_sel::exchange_selection(const st_t& state) {
    st_t exchanged = state;
    exchanged.selmode = state.sselmode;
    exchanged.sel = validate_selection(state, state.ssel, state.sselmode);
    exchanged.sselmode = state.selmode;
    exchanged.ssel = state.sel;
    return exchanged;
}

st_t MeshEdge_sel::combine_saved_selection(const std::string& operation,
                                        const st_t& state) {
    if (operation != "union" && operation != "subtract" &&
        operation != "intersection") {
        throw std::invalid_argument("unknown saved-selection operation: " + operation);
    }

    st_t saved = state;
    saved.selmode = state.sselmode;
    saved.sel = validate_selection(state, state.ssel, state.sselmode);
    if (saved.selmode != state.selmode) {
        saved = convert_selection(state.selmode, saved);
    }

    selection_map_t current_items = as_map(state.sel);
    const selection_map_t saved_items = as_map(saved.sel);
    selection_map_t combined;
    if (operation == "union") {
        combined = current_items;
        for (const auto& [shape_id, items] : saved_items) {
            combined[shape_id].insert(items.begin(), items.end());
        }
    }
    else if (operation == "subtract") {
        for (const auto& [shape_id, items] : current_items) {
            std::set<int> remaining;
            const auto saved_shape = saved_items.find(shape_id);
            if (saved_shape == saved_items.end()) {
                remaining = items;
            }
            else {
                std::set_difference(items.begin(), items.end(),
                                    saved_shape->second.begin(), saved_shape->second.end(),
                                    std::inserter(remaining, remaining.end()));
            }
            if (!remaining.empty()) combined.emplace(shape_id, std::move(remaining));
        }
    }
    else {
        for (const auto& [shape_id, items] : current_items) {
            const auto saved_shape = saved_items.find(shape_id);
            if (saved_shape == saved_items.end()) continue;
            std::set<int> common;
            std::set_intersection(items.begin(), items.end(),
                                  saved_shape->second.begin(), saved_shape->second.end(),
                                  std::inserter(common, common.end()));
            if (!common.empty()) combined.emplace(shape_id, std::move(common));
        }
    }

    st_t result = state;
    result.sel = as_vector(combined);
    return result;
}

std::vector<glm::vec3> MeshEdge_sel::centers(const st_t& state) {
    std::vector<glm::vec3> result;
    for (const selection_item_t& selection : state.sel) {
        const auto shape = state.shapes.find(selection.first);
        if (shape == state.shapes.end()) throw std::out_of_range("selected shape does not exist");

        const we_t& we = shape->second.sh;
        std::set<int> vertices;
        if (state.selmode == "body") {
            for (const auto& entry : we.vs) vertices.insert(entry.first);
        }
        else if (state.selmode == "vertex") {
            vertices = selection.second;
        }
        else if (state.selmode == "edge") {
            for (int edge_id : selection.second) {
                const edge_t& edge = we.es.at(edge_id);
                vertices.insert(edge.vs);
                vertices.insert(edge.ve);
            }
        }
        else if (state.selmode == "face") {
            for (int face_id : selection.second) {
                const std::set<int> face_vs = MeshEdge_vertex::face_vertices(face_id, we);
                vertices.insert(face_vs.begin(), face_vs.end());
            }
        }
        else {
            throw std::invalid_argument("unknown selection mode");
        }

        if (!vertices.empty()) result.push_back(MeshEdge_vertex::center(vertices, we));
    }
    return result;
}

std::vector<std::vector<int>> MeshEdge_sel::find_face_regions(const we_t& we) {
    std::set<int> faces;
    for (const auto& [face_id, face] : we.fs) faces.insert(face_id);
    return find_face_regions(faces, we);
}

std::vector<std::vector<int>> MeshEdge_sel::find_face_regions(
    const std::set<int>& faces, const we_t& we) {
    std::map<int, std::set<int>> adjacent;
    for (int face_id : faces) {
        const face_t& face = we.fs.at(face_id);
        adjacent[face_id];
        int edge_id = face.edge;
        std::set<int> visited_edges;
        for (;;) {
            if (!visited_edges.insert(edge_id).second) {
                throw std::logic_error("face region traversal entered a non-starting cycle");
            }
            const edge_t& edge = we.es.at(edge_id);
            int next_face;
            if (edge.lf == face_id) {
                next_face = edge.rf;
                edge_id = edge.ltpr;
            }
            else if (edge.rf == face_id) {
                next_face = edge.lf;
                edge_id = edge.rtpr;
            }
            else {
                throw std::logic_error("face region traversal reached an unrelated edge");
            }
            if (faces.count(next_face) != 0) {
                adjacent[face_id].insert(next_face);
                adjacent[next_face].insert(face_id);
            }
            if (edge_id == face.edge) break;
        }
    }

    std::vector<std::vector<int>> regions;
    std::set<int> visited_faces;
    for (const auto& [face_id, neighbors] : adjacent) {
        if (!visited_faces.insert(face_id).second) continue;

        std::vector<int> region;
        std::vector<int> pending{ face_id };
        for (size_t i = 0; i < pending.size(); ++i) {
            const int current = pending[i];
            region.push_back(current);
            for (int neighbor : adjacent.at(current)) {
                if (visited_faces.insert(neighbor).second) pending.push_back(neighbor);
            }
        }
        std::sort(region.begin(), region.end());
        regions.push_back(std::move(region));
    }
    std::reverse(regions.begin(), regions.end());
    return regions;
}

bool MeshEdge_sel::is_member(int face, const we_t& we) {
    return we.fs.find(face) != we.fs.end();
}