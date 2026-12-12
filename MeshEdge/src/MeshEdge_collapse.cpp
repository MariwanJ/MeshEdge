// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_collapse.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_edge.h"
#include "MeshEdge_extrude_edge.h"

#include "MeshEdge_face_cmd.h"
#include "MeshEdge_vertex_cmd.h"
#include "MeshEdge_we.h"
#include <algorithm>
#include "e3d_vec.h"
#include <cmath>

namespace MeshEdge_collapse {
    // Fold utility function - traverses edges connected to target_vertex
    // and applies the accumulator function for each edge
    template<typename Func>
    std::pair<int, int> fold(Func func, int initial_acc, int target_vertex, const we_t& we) {
        int last_edge = 0;
        int acc = initial_acc;

        // Find all edges connected to target_vertex (either as vs or ve)
        for (const auto& [edge_id, edge_data] : we.es) {
            const edge_t& e = edge_data;
            if (e.vs == target_vertex || e.ve == target_vertex) {
                last_edge = edge_id;
                // Call the accumulator function
                std::pair<int, int> result = func(edge_id,
                                                  (e.vs == target_vertex ? e.ve : e.vs),  // The other vertex in the edge
                                                  e, acc);  // Pass current accumulator as n
                last_edge = result.first;
                acc = result.second;
            }
        }

        return { last_edge, acc };
    }

    // Check if two vertices form a waist (connected by exactly one edge)
    bool is_waist(int va, int vb, const we_t& we) {
        auto it = MeshEdge_collapse::fold(
            [va, vb](int e, int v, const edge_t&, int n) -> std::pair<int, int> {
                if (v == vb) return std::make_pair(e, n + 1);
                return std::make_pair(e, n);
            },
            0, va, we);

        auto it2 = MeshEdge_collapse::fold(
            [va, vb](int e, int v, const edge_t&, int n) -> std::pair<int, int> {
                if (v == va) return std::make_pair(e, n + 1);
                return std::make_pair(e, n);
            },
            0, vb, we);

        // If both folds found the connection, count = 2 (waist case should be skipped)
        int count = it.second;
        if (it2.second > count) count = it2.second;

        return count != 1;
    }

    // Compute center position of a set of vertices
    glm::vec3 compute_center(const std::set<int>& vertices, const we_t& we) {
        if (vertices.empty()) return glm::vec3(0, 0, 0);

        int first = *vertices.begin();
        auto pos_it = we.vs.find(first);
        if (pos_it == we.vs.end()) return glm::vec3(0, 0, 0);
        glm::vec3 sum = pos_it->second.pos;

        for (auto it = std::next(vertices.begin()); it != vertices.end(); ++it) {
            auto p = we.vs.find(*it);
            if (p != we.vs.end()) {
                e3d_vec::add(sum, p->second.pos);
            }
        }

        return e3d_vec::divide(sum, static_cast<float>(vertices.size()));
    }

    // Get all edges incident to a vertex
    std::vector<int> get_vertex_edges(int vertex_id, const we_t& we) {
        std::vector<int> result;
        auto it = we.vs.find(vertex_id);
        if (it == we.vs.end()) return result;

        int start_edge = it->second.edge;
        auto edge_it = we.es.find(start_edge);
        if (edge_it == we.es.end()) return result;

        const edge_t& edge = edge_it->second;
        if (edge.vs == vertex_id) {
            // Get the other end of this edge
            int next_edge = edge.rtsu;
            while (next_edge != start_edge) {
                auto eit = we.es.find(next_edge);
                if (eit == we.es.end()) break;
                const edge_t& e = eit->second;
                if (e.vs == vertex_id || e.ve == vertex_id) {
                    result.push_back(next_edge);
                }
                next_edge = e.rtsu;
            }
        }
        else {
            // Get the other end of this edge
            int next_edge = edge.ltsu;
            while (next_edge != start_edge) {
                auto eit = we.es.find(next_edge);
                if (eit == we.es.end()) break;
                const edge_t& e = eit->second;
                if (e.vs == vertex_id || e.ve == vertex_id) {
                    result.push_back(next_edge);
                }
                next_edge = e.ltsu;
            }
        }

        return result;
    }

    // Get all vertices surrounding a face
    std::vector<int> get_face_vertices(int face_id, const we_t& we) {
        auto fit = we.fs.find(face_id);
        if (fit == we.fs.end()) return {};

        const face_t& face = fit->second;
        std::vector<int> result;

        // Get all edges connected to this face
        for (const auto& [edge_id, edge_data] : we.es) {
            if (edge_data.lf == face_id || edge_data.rf == face_id) {
                const edge_t& e = edge_data;
                if (e.vs != -1) result.push_back(e.vs);
                if (e.ve != -1 && e.ve != e.vs) result.push_back(e.ve);
            }
        }

        return result;
    }

    // Get closest vertex from a point to a list of vertices
    int get_closest(const glm::vec3& pt, const std::vector<int>& vlist,
                    const we_t& we) {
        if (vlist.empty()) return -1;

        float best_dist = FLT_MAX;
        int closest = -1;

        for (int v : vlist) {
            auto vit = we.vs.find(v);
            if (vit == we.vs.end()) continue;
            float d = e3d_vec::len(pt - vit->second.pos);
            if (d < best_dist) {
                best_dist = d;
                closest = v;
            }
        }

        return closest;
    }

    // Check if vertices are on the same plane as the first three
    bool get_on_same_plane(const std::vector<int>& ordered,
                           const we_t& we) {
        if (ordered.size() < 3) return true;

        const glm::vec3 pt1 = we.vs.at(ordered[0]).pos;
        const glm::vec3 pt2 = we.vs.at(ordered[1]).pos;
        const glm::vec3 pt3 = we.vs.at(ordered[2]).pos;

        glm::vec3 v12 = pt2 - pt1;
        glm::vec3 v13 = pt3 - pt1;
        glm::vec3 normcross = e3d_vec::cross(v12, v13);

        for (size_t i = 3; i < ordered.size(); ++i) {
            const glm::vec3 pt4 = we.vs.at(ordered[i]).pos;
            glm::vec3 v14 = pt4 - pt1;
            glm::vec3 n14 = e3d_vec::cross(v12, v14);

            bool same = (e3d_vec::len(normcross - n14) < 1.0E-5f);
            bool neg = (e3d_vec::len(normcross + n14) < 1.0E-5f);

            if (!same && !neg) return false;
        }

        return true;
    }

    // Make pairs of vertices for connection
    std::vector<std::pair<int, int>> make_pairs(const std::vector<int>& ordered) {
        std::vector<std::pair<int, int>> result;
        if (ordered.size() < 2) return result;

        int n = static_cast<int>(ordered.size());
        for (int i = 0; i < n - 1; ++i) {
            result.push_back(std::make_pair(ordered[i], ordered[i + 1]));
        }

        if (n >= 2) {
            result.push_back(std::make_pair(ordered[n - 1], ordered[0]));
        }

        return result;
    }

    // Delete degenerate face (face with only 2 edges)
    we_t MeshEdge_collapse::delete_degenerate_face(int face_id, const we_t& mesh) {
        auto fit = mesh.fs.find(face_id);
        if (fit == mesh.fs.end()) return mesh;

        const face_t& face = fit->second;
        int edge = face.edge;
        auto eit = mesh.es.find(edge);
        if (eit == mesh.es.end()) return mesh;

        const edge_t& e = eit->second;

        // Check if both ends of the edge point to same vertex (degenerate)
        bool left_degenerate = (e.vs == e.ve && e.ltsu == e.rtpr);
        bool right_degenerate = (e.vs == e.ve && e.rtsu == e.ltpr);

        if (left_degenerate || right_degenerate) {
            // Dissolve the edge to remove degenerate geometry
            return MeshEdge_edge::dissolve_edges(std::set<int>{edge}, mesh);
        }

        return mesh;
    }

    // Collapse a single face into a vertex
    we_t collapse_face(int face_id, we_t& mesh) {
        auto fit = mesh.fs.find(face_id);
        if (fit == mesh.fs.end()) return mesh;

        // Get all surrounding vertices
        std::vector<int> vertices = get_face_vertices(face_id, mesh);
        if (vertices.empty()) return mesh;

        // Allocate new vertex ID
        we_t mesh_copy = mesh;
        auto new_it = MeshEdge_we::new_id(mesh_copy);
        int new_vertex = new_it.first;
        we_t result = std::move(new_it.second);

        // Compute center position
        glm::vec3 center_pos = compute_center(std::set<int>(vertices.begin(), vertices.end()), mesh);

        // Get the face data
        const face_t& face = fit->second;

        // Delete all edges and vertices incident to this face
        auto edge_it = mesh.es.find(face.edge);
        if (edge_it != mesh.es.end()) {
            int edge_to_remove = edge_it->first;

            // Remove the edge
            result.es.erase(edge_to_remove);

            // Get vertex IDs from this edge and remove them
            std::set<int> vertices_to_remove;
            auto vit1 = mesh.vs.find(mesh.es.at(edge_to_remove).vs);
            if (vit1 != mesh.vs.end()) {
                vertices_to_remove.insert(vit1->first);
            }
            auto vit2 = mesh.vs.find(mesh.es.at(edge_to_remove).ve);
            if (vit2 != mesh.vs.end()) {
                vertices_to_remove.insert(vit2->first);
            }

            // Remove all incident edges and vertices
            for (int v : vertices) {
                auto vit = mesh.vs.find(v);
                if (vit == mesh.vs.end()) continue;

                int start_edge = vit->second.edge;
                auto eit2 = mesh.es.find(start_edge);
                if (eit2 != mesh.es.end()) {
                    const edge_t& e = eit2->second;

                    // Follow edges around the vertex and remove them
                    int next_edge = (e.vs == v) ? e.rtsu : e.ltsu;
                    while (next_edge != start_edge) {
                        auto eit3 = mesh.es.find(next_edge);
                        if (eit3 == mesh.es.end()) break;

                        const edge_t& e2 = eit3->second;
                        result.es.erase(next_edge);

                        // Remove vertices from this edge
                        auto vit3 = mesh.vs.find(e2.vs);
                        if (vit3 != mesh.vs.end()) {
                            vertices_to_remove.insert(vit3->first);
                        }
                        auto vit4 = mesh.vs.find(e2.ve);
                        if (vit4 != mesh.vs.end()) {
                            vertices_to_remove.insert(vit4->first);
                        }

                        next_edge = (e2.vs == v) ? e2.rtsu : e2.ltsu;
                    }
                }

                // Remove the vertex
                result.vs.erase(v);
            }
        }

        // Insert new center vertex if there are edges left
        if (!result.es.empty()) {
            result.vs.insert({ new_vertex,{ 0, center_pos } });
        }
        else {
            // No edges left, return original mesh
            return mesh;
        }

        // Remove the face from face table
        result.fs.erase(face_id);

        return result;
    }

    // Collapse a single edge by merging its two vertices
    we_t MeshEdge_collapse::collapse_edge_internal(int edge_id, const we_t& mesh) {
        auto eit = mesh.es.find(edge_id);
        if (eit == mesh.es.end()) return mesh;

        const edge_t& e = eit->second;
        int v_keep = e.vs;
        int v_remove = e.ve;

        if (v_keep == v_remove) return mesh;

        // Check if this is a waist (should not collapse)
        if (is_waist(v_keep, v_remove, mesh)) {
            return mesh;
        }

        // Compute center position of the two vertices
        std::set<int> vertices = { v_keep, v_remove };
        glm::vec3 center_pos = compute_center(vertices, mesh);

        // Get the vertex record to keep
        auto vit_keep = mesh.vs.find(v_keep);
        if (vit_keep == mesh.vs.end()) return mesh;

        // Update position of kept vertex
        we_t result = mesh;
        result.vs[v_keep].pos = center_pos;

        // Remove the other vertex
        result.vs.erase(v_remove);

        // Dissolve all edges incident to the removed vertex
        std::vector<int> edges_to_dissolve = get_vertex_edges(v_remove, mesh);
        for (int edge_id : edges_to_dissolve) {
            if (!result.es.count(edge_id)) {
                edges_to_dissolve.push_back(edge_id);
            }
        }

        result = MeshEdge_edge::dissolve_edges(std::set<int>(edges_to_dissolve.begin(),
                                                          edges_to_dissolve.end()), result);

        return result;
    }

    // Connect two vertices by creating a new edge between them
    we_t connect(std::pair<int, int> v_pair, const we_t& mesh) {
        if (v_pair.first == v_pair.second) return mesh;

        we_t result = mesh;

        // Allocate new ID for the edge
        std::vector<int> ids;
        int new_edge_id = MeshEdge_we::id(1, ids);
        int vs = v_pair.first;
        int ve = v_pair.second;

        // Create the new edge
        result.es.insert({ new_edge_id,{ vs, ve } });

        return result;
    }

    // Collapse a single vertex into surrounding faces
    we_t MeshEdge_collapse::collapse_vertex_internal(int vertex_id, const we_t& mesh,
                                                  std::set<int>& selection) {
        auto vit = mesh.vs.find(vertex_id);
        if (vit == mesh.vs.end()) return mesh;

        // Handle winged vertices specially using dissolve
        const edge_t& incident = mesh.es.at(vit->second.edge);
        bool is_winged =
            (incident.vs == vertex_id && incident.ltsu == incident.rtpr) ||
            (incident.ve == vertex_id && incident.rtsu == incident.ltpr);

        if (is_winged) {
            return MeshEdge_vertex::dissolve(vertex_id, mesh);
        }

        // Get all surrounding vertices and edges
        std::vector<vertex_star_entry_t> star = MeshEdge_vertex_cmd::vertex_star(vertex_id, mesh);
        if (star.empty()) return mesh;

        we_t result = mesh;

        // If only 2 neighbors, just dissolve the edge
        if (star.size() == 2) {
            int neighbor1 = star[0].neighbor;
            int neighbor2 = star[1].neighbor;

            auto eit1 = mesh.es.find(star[0].edge_id);
            if (eit1 != mesh.es.end()) {
                const edge_t& e1 = eit1->second;
                if ((e1.vs == vertex_id && e1.ltsu == neighbor2) ||
                    (e1.ve == vertex_id && e1.ltsu == neighbor2)) {
                    result = MeshEdge_edge::dissolve_edges(std::set<int>{star[0].edge_id}, mesh);
                }
            }

            return result;
        }

        // For 3+ neighbors, check if they're coplanar
        std::vector<int> ordered_neighbors;
        for (const auto& entry : star) {
            ordered_neighbors.push_back(entry.neighbor);
        }

        glm::vec3 removed_pos = mesh.vs.at(vertex_id).pos;
        bool all_coplanar = true;

        if (ordered_neighbors.size() >= 3) {
            std::vector<std::pair<float, int>> closest;
            closest.reserve(ordered_neighbors.size());

            for (int neighbor : ordered_neighbors) {
                auto nit = mesh.vs.find(neighbor);
                if (nit != mesh.vs.end()) {
                    float d = glm::distance(removed_pos, nit->second.pos);
                    closest.emplace_back(d, neighbor);
                }
            }

            std::sort(closest.begin(), closest.end());
            ordered_neighbors.clear();
            for (const auto& [dist, n] : closest) {
                ordered_neighbors.push_back(n);
            }

            glm::vec3 plane_origin = mesh.vs.at(ordered_neighbors[0]).pos;
            glm::vec3 plane_first = mesh.vs.at(ordered_neighbors[1]).pos - plane_origin;
            glm::vec3 plane_second = mesh.vs.at(ordered_neighbors[2]).pos - plane_origin;
            glm::vec3 reference_normal = e3d_vec::cross(plane_first, plane_second);

            std::vector<int> coplanar{ ordered_neighbors[0], ordered_neighbors[1],
                                      ordered_neighbors[2] };

            for (size_t i = 3; i < ordered_neighbors.size(); ++i) {
                const glm::vec3 candidate = mesh.vs.at(ordered_neighbors[i]).pos - plane_origin;
                const glm::vec3 candidate_normal = e3d_vec::cross(plane_first, candidate);

                // Check if vectors are parallel (same or opposite direction)
                float dot = e3d_vec::dot(reference_normal, candidate_normal);
                float len_ref = e3d_vec::len(reference_normal);
                float len_cand = e3d_vec::len(candidate_normal);
                bool is_parallel = false;
                if (len_ref < 1e-6f || len_cand < 1e-6f) {
                    is_parallel = true;
                }
                else {
                    float threshold = 0.999f;
                    is_parallel = dot >= -threshold * len_ref * len_cand && dot <= threshold * len_ref * len_cand;
                }
                if (!is_parallel) {
                    all_coplanar = false;
                    break;
                }
            }
        }

        // If coplanar, just dissolve the edges
        if (all_coplanar) {
            std::set<int> edges_to_dissolve;
            for (const auto& entry : star) {
                edges_to_dissolve.insert(entry.edge_id);
            }

            result = MeshEdge_edge::dissolve_edges(edges_to_dissolve, mesh);
        }
        else {
            // Not coplanar - connect vertices in pairs
            std::vector<std::pair<int, int>> pairs = make_pairs(ordered_neighbors);

            for (const auto& [v1, v2] : pairs) {
                result = connect(std::make_pair(v1, v2), result);
            }
        }

        // Remove the vertex
        result.vs.erase(vertex_id);

        return result;
    }

    // Collapse all selected faces
    std::pair<we_t, std::set<int>> MeshEdge_collapse::collapse_faces(
        int shape_id, const std::set<int>& faces, const we_t& mesh) {
        we_t result = mesh;
        std::set<int> new_vertices;

        for (int face_id : faces) {
            result = collapse_face(face_id, result);

            // Track newly created vertices
            for (const auto& [vid, v] : result.vs) {
                if (!mesh.vs.count(vid)) {
                    new_vertices.insert(vid);
                }
            }
        }

        return std::make_pair(std::move(result), new_vertices);
    }

    // Collapse all selected edges
    std::pair<we_t, std::set<int>> MeshEdge_collapse::collapse_edges(int shape_id, const std::set<int>& edges, const we_t& mesh) {
        we_t result = mesh;
        std::set<int> new_vertices;

        for (int edge_id : edges) {
            result = collapse_edge_internal(edge_id, result);

            // Track newly created vertices
            for (const auto& [vid, v] : result.vs) {
                if (!mesh.vs.count(vid)) {
                    new_vertices.insert(vid);
                }
            }
        }

        return std::make_pair(std::move(result), new_vertices);
    }

    // Collapse all selected vertices
    std::pair<we_t, std::set<int>> MeshEdge_collapse::collapse_vertices(int shape_id, const std::set<int>& vertices, const we_t& mesh) {
        we_t result = mesh;
        std::set<int> new_faces;

        for (int vertex_id : vertices) {
            result = MeshEdge_collapse::collapse_vertex_internal(vertex_id, result, new_faces);

            // Track newly created faces
            for (const auto& [fid, f] : result.fs) {
                if (!mesh.fs.count(fid)) {
                    new_faces.insert(fid);
                }
            }
        }

        return std::make_pair(std::move(result), new_faces);
    }

    // Main collapse command - collapses based on current selection mode
    st_t collapse(const st_t& state) {
        if (state.selmode == "face") {
            st_t result = state;
            result.selmode = "vertex";
            result.sel.clear();

            for (const auto& item : state.sel) {
                const we_t& original = state.shapes.at(item.first).sh;
                auto [collapsed, new_verts] = collapse_faces(item.first, item.second, original);

                result.shapes[item.first].sh = std::move(collapsed);

                if (!new_verts.empty()) {
                    result.sel.emplace_back(item.first, std::move(new_verts));
                }
            }

            return result;
        }
        else if (state.selmode == "edge") {
            st_t result = state;
            result.selmode = "vertex";
            result.sel.clear();

            for (const auto& item : state.sel) {
                const we_t& original = state.shapes.at(item.first).sh;
                auto [collapsed, new_verts] = collapse_edges(item.first, item.second, original);

                result.shapes[item.first].sh = std::move(collapsed);

                if (!new_verts.empty()) {
                    result.sel.emplace_back(item.first, std::move(new_verts));
                }
            }

            return result;
        }
        else if (state.selmode == "vertex") {
            st_t result = state;
            result.selmode = "face";
            result.sel.clear();

            for (const auto& item : state.sel) {
                const we_t& original = state.shapes.at(item.first).sh;
                auto [collapsed, new_faces] = collapse_vertices(item.first, item.second, original);

                result.shapes[item.first].sh = std::move(collapsed);

                if (!new_faces.empty()) {
                    result.sel.emplace_back(item.first, std::move(new_faces));
                }
            }

            return result;
        }

        throw std::invalid_argument("collapse requires face/edge/vertex selection mode");
    }

    // Public API: collapse a single vertex into surrounding faces
    we_t collapse_vertex(int vertex_id, const we_t& mesh) {
        std::set<int> dummy_selection;
        return collapse_vertex_internal(vertex_id, mesh, dummy_selection);
    }

    // Public API: collapse an edge by merging its two vertices
    we_t collapse_edge(int edge_id, const we_t& mesh) {
        return collapse_edge_internal(edge_id, mesh);
    }
} // namespace MeshEdge_collapse