// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_face.h"

#include "MeshEdge_vertex.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
namespace MeshEdge_face {
    struct face_cycle_t {
        std::vector<int> vertices;
        std::vector<int> edges;
    };

    face_cycle_t face_cycle(int face_id, const we_t& we) {
        const int start_edge = we.fs.at(face_id).edge;
        int edge_id = start_edge;
        std::set<int> visited;
        face_cycle_t cycle;

        for (;;) {
            if (!visited.insert(edge_id).second) {
                throw std::logic_error("face traversal encountered a cycle that does not return to its start");
            }

            const edge_t& edge = we.es.at(edge_id);
            cycle.edges.push_back(edge_id);
            int next_edge;
            if (edge.lf == face_id) {
                cycle.vertices.push_back(edge.ve);
                next_edge = edge.ltsu;
            }
            else if (edge.rf == face_id) {
                cycle.vertices.push_back(edge.vs);
                next_edge = edge.rtsu;
            }
            else {
                throw std::logic_error("face traversal reached an unrelated edge");
            }
            if (next_edge == start_edge) return cycle;
            edge_id = next_edge;
        }
    }

    std::vector<glm::vec3> face_positions(const std::vector<int>& vertices,
                                          const std::map<int, vtx_t>& vertex_table) {
        std::vector<glm::vec3> positions;
        positions.reserve(vertices.size());
        for (int vertex : vertices) positions.push_back(vertex_table.at(vertex).pos);
        return positions;
    }

    st_t MeshEdge_face::convert_selection(const st_t& state) {
        if (state.selmode != "body" && state.selmode != "face" &&
            state.selmode != "edge" && state.selmode != "vertex") {
            throw std::invalid_argument("face conversion requires body, face, edge, or vertex selection");
        }

        st_t converted = state;
        converted.selmode = "face";
        converted.sel.clear();
        for (const selection_item_t& selection : state.sel) {
            const we_t& we = state.shapes.at(selection.first).sh;
            std::set<int> faces;
            if (state.selmode == "body") {
                for (const auto& [face_id, face] : we.fs) faces.insert(face_id);
            }
            else if (state.selmode == "face") {
                faces = selection.second;
                for (int face_id : selection.second) {
                    auto new_faces = MeshEdge_vertex::fold([face_id](int, int, const edge_t& edge, std::set<int> acc) {
                        acc.insert(other(face_id, edge));
                        return acc;
                                                        }, std::move(faces), face_id, we);
                    faces = std::move(new_faces);
                }
            }
            else if (state.selmode == "edge") {
                for (int edge_id : selection.second) {
                    const edge_t& edge = we.es.at(edge_id);
                    faces.insert(edge.lf);
                    faces.insert(edge.rf);
                }
            }
            else {
                for (int vertex : selection.second) {
                    faces = MeshEdge_vertex::fold(
                        [](int, int face, const edge_t&, std::set<int> acc) {
                            acc.insert(face);
                            return acc;
                        }, std::move(faces), vertex, we);
                }
            }
            if (!faces.empty()) converted.sel.emplace_back(selection.first, std::move(faces));
        }
        return converted;
    }

    st_t MeshEdge_face::select_more(const st_t& state) {
        if (state.selmode != "face") {
            throw std::invalid_argument("face select-more requires face selection mode");
        }

        st_t selected = state;
        for (selection_item_t& selection : selected.sel) {
            const we_t& we = selected.shapes.at(selection.first).sh;
            const std::set<int> original = selection.second;
            for (int face_id : original) {
                const face_cycle_t cycle = face_cycle(face_id, we);
                for (int vertex : cycle.vertices) {
                    const std::set<int> adjacent = MeshEdge_vertex::fold(
                        [](int, int face, const edge_t&, std::set<int> acc) {
                            acc.insert(face);
                            return acc;
                        }, std::set<int>(), vertex, we);
                    selection.second.insert(adjacent.begin(), adjacent.end());
                }
            }
        }
        return selected;
    }

    st_t MeshEdge_face::select_less(const st_t& state) {
        if (state.selmode != "face") {
            throw std::invalid_argument("face select-less requires face selection mode");
        }

        st_t selected = state;
        for (selection_item_t& selection : selected.sel) {
            const we_t& we = selected.shapes.at(selection.first).sh;
            const std::set<int> border = MeshEdge_face::bordering_faces(selection.second, we);
            std::set<int> interior;
            std::set_difference(selection.second.begin(), selection.second.end(),
                                border.begin(), border.end(),
                                std::inserter(interior, interior.end()));
            selection.second = std::move(interior);
        }
        selected.sel.erase(std::remove_if(selected.sel.begin(), selected.sel.end(),
                                          [](const selection_item_t& item) { return item.second.empty(); }), selected.sel.end());
        return selected;
    }

    int MeshEdge_face::other(int face, const edge_t& edge) {
        if (edge.lf == face) return edge.rf;
        if (edge.rf == face) return edge.lf;
        throw std::invalid_argument("face is not adjacent to the supplied edge");
    }

    size_t MeshEdge_face::vertices(int face, const we_t& we) {
        return MeshEdge_face::face_cycle(face, we).vertices.size();
    }

    glm::vec3 MeshEdge_face::normal(int face, const we_t& we) {
        const std::vector<int> vertices = MeshEdge_face::surrounding_vertices(face, we);
        return MeshEdge_face::face_normal(vertices, we.vs);
    }

    glm::vec3 MeshEdge_face::face_normal(const std::vector<int>& vertices,
                                      const std::map<int, vtx_t>& vertex_table) {
        return MeshEdge_face::face_normal(face_positions(vertices, vertex_table));
    }

    glm::vec3 MeshEdge_face::face_normal(const std::vector<glm::vec3>& positions) {
        if (positions.size() < 3) return glm::vec3(0.0f);

        glm::vec3 sum(0.0f);
        for (size_t i = 0; i < positions.size(); ++i) {
            const glm::vec3 first = positions[i] - positions[(i + 1) % positions.size()];
            const glm::vec3 second =
                positions[(i + 1) % positions.size()] - positions[(i + 2) % positions.size()];
            sum += glm::cross(first, second);
        }
        const float length = glm::length(sum);
        return length < 1.0e-5f ? glm::vec3(0.0f) : sum / length;
    }

    bool MeshEdge_face::good_normal(int face, const we_t& we) {
        const std::vector<int> vertices = MeshEdge_face::surrounding_vertices(face, we);
        if (vertices.size() < 3) return false;
        const std::vector<glm::vec3> positions = face_positions(vertices, we.vs);
        for (size_t i = 0; i < positions.size(); ++i) {
            const glm::vec3 first = positions[i] - positions[(i + 1) % positions.size()];
            const glm::vec3 second =
                positions[(i + 1) % positions.size()] - positions[(i + 2) % positions.size()];
            if (glm::length(glm::cross(first, second)) >= 1.0e-5f) return true;
        }
        return false;
    }

    std::set<int> MeshEdge_face::to_vertices(const std::set<int>& faces, const we_t& we) {
        std::set<int> vertices;
        for (int face : faces) {
            const face_cycle_t cycle = MeshEdge_face::face_cycle(face, we);
            vertices.insert(cycle.vertices.begin(), cycle.vertices.end());
        }
        return vertices;
    }

    std::vector<int> MeshEdge_face::surrounding_vertices(int face, const we_t& we) {
        std::vector<int> vertices = MeshEdge_face::face_cycle(face, we).vertices;
        std::reverse(vertices.begin(), vertices.end());
        return vertices;
    }

    std::set<int> MeshEdge_face::bordering_faces(const std::set<int>& faces, const we_t& we) {
        std::set<int> bordering;
        for (int face : faces) {
            for (int edge_id : MeshEdge_face::face_cycle(face, we).edges) {
                if (!faces.count(MeshEdge_face::other(face, we.es.at(edge_id)))) {
                    bordering.insert(face);
                    break;
                }
            }
        }
        return bordering;
    }

    std::vector<int> MeshEdge_face::inner_edges(const std::set<int>& faces, const we_t& we) {
        std::map<int, size_t> occurrences;
        for (int face : faces) {
            for (int edge_id : MeshEdge_face::face_cycle(face, we).edges) ++occurrences[edge_id];
        }
        std::vector<int> result;
        for (const auto& [edge_id, count] : occurrences) {
            if (count > 1) result.push_back(edge_id);
        }
        return result;
    }

    std::vector<int> MeshEdge_face::outer_edges(const std::set<int>& faces, const we_t& we) {
        std::map<int, size_t> occurrences;
        for (int face : faces) {
            for (int edge_id : MeshEdge_face::face_cycle(face, we).edges) ++occurrences[edge_id];
        }
        std::vector<int> result;
        for (const auto& [edge_id, count] : occurrences) {
            if (count == 1) result.push_back(edge_id);
        }
        return result;
    }

    MeshEdge_face::face_iterator_t MeshEdge_face::iterator(int face, const we_t& we) {
        return { we.fs.at(face).edge, face };
    }

    MeshEdge_face::face_iterator_t MeshEdge_face::skip_to_edge(int edge, face_iterator_t current, const we_t& we) {
        const size_t face_edge_count = MeshEdge_face::face_cycle(current.face, we).edges.size();
        for (size_t i = 0; i < face_edge_count; ++i) {
            const face_step_t step = MeshEdge_face::next_cw(current, we);
            if (step.edge == edge) return current;
            current = step.next;
        }
        throw std::out_of_range("edge is not part of the face iterator's face");
    }

    MeshEdge_face::face_iterator_t MeshEdge_face::skip_to_cw(int vertex, face_iterator_t current, const we_t& we) {
        const size_t face_edge_count = MeshEdge_face::face_cycle(current.face, we).edges.size();
        for (size_t i = 0; i < face_edge_count; ++i) {
            const face_step_t step = MeshEdge_face::next_cw(current, we);
            const edge_t& edge = step.record;
            if ((edge.vs == vertex && edge.lf == current.face) ||
                (edge.ve == vertex && edge.rf == current.face)) {
                return step.next;
            }
            current = step.next;
        }
        throw std::out_of_range("vertex is not part of the face iterator's clockwise traversal");
    }

    MeshEdge_face::face_iterator_t MeshEdge_face::skip_to_ccw(int vertex, face_iterator_t current, const we_t& we) {
        const size_t face_edge_count = MeshEdge_face::face_cycle(current.face, we).edges.size();
        for (size_t i = 0; i < face_edge_count; ++i) {
            const MeshEdge_face::face_step_t step = MeshEdge_face::next_ccw(current, we);
            const edge_t& edge = step.record;
            if ((edge.ve == vertex && edge.lf == current.face) ||
                (edge.vs == vertex && edge.rf == current.face)) {
                return step.next;
            }
            current = step.next;
        }
        throw std::out_of_range("vertex is not part of the face iterator's counterclockwise traversal");
    }

    MeshEdge_face::face_step_t MeshEdge_face::next_cw(face_iterator_t current, const we_t& we) {
        const edge_t& edge = we.es.at(current.edge);
        if (edge.lf == current.face) {
            return { edge.ve, current.edge, edge,{ edge.ltsu, current.face } };
        }
        if (edge.rf == current.face) {
            return { edge.vs, current.edge, edge,{ edge.rtsu, current.face } };
        }
        throw std::logic_error("clockwise iterator reached an unrelated edge");
    }

    MeshEdge_face::face_step_t MeshEdge_face::next_ccw(face_iterator_t current, const we_t& we) {
        const edge_t& edge = we.es.at(current.edge);
        if (edge.lf == current.face) {
            return { edge.ve, current.edge, edge,{ edge.ltpr, current.face } };
        }
        if (edge.rf == current.face) {
            return { edge.vs, current.edge, edge,{ edge.rtpr, current.face } };
        }
        throw std::logic_error("counterclockwise iterator reached an unrelated edge");
    }

    std::map<int, face_t>  patch_face(int face, int new_edge,
                                      const std::map<int, face_t>& faces) {
        std::map<int, face_t> patched = faces;
        patched.at(face).edge = new_edge;
        return patched;
    }

    std::map<int, face_t> patch_face(int face, int edge, int new_edge,
                                     const std::map<int, face_t>& faces) {
        std::map<int, face_t> patched = faces;
        face_t& record = patched.at(face);
        if (record.edge == edge) record.edge = new_edge;
        return patched;
    }

    std::set<int> faces(const std::set<int>& selected, const we_t& we) {
        std::set<int> result;
        for (const auto& [id, face] : we.fs) {
            if (selected.count(id)) result.insert(id);
        }
        return result;
    }

    std::set<int> bordering(const std::set<int>& selected, const we_t& we) {
        std::set<int> bordering;
        for (int face : selected) {
            for (int edge_id : MeshEdge_face::face_cycle(face, we).edges) {
                if (!selected.count(MeshEdge_face::other(face, we.es.at(edge_id)))) {
                    bordering.insert(face);
                    break;
                }
            }
        }
        return bordering;
    }
}