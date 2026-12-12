// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_EXTRUDE_EDGE_H
#define MESHEDGE_EXTRUDE_EDGE_H

#include "MeshEdge.h"

struct edge_bevel_shape_setup_t {
    int shape_id = 0;
    std::map<int, glm::vec3> directions;
};

struct edge_bevel_setup_t {
    std::vector<edge_bevel_shape_setup_t> shapes;
};

struct bevel_shape_data_t {
    int shape_id = 0;
    std::set<int> original_vertices;
    std::set<int> selected_faces;
    we_t dissolved_mesh;
};
using graph_node_t = std::pair<int, int>;

class edge_graph_t {
public:
    void add_edge(const edge_t& edge) {
        add_arc({ edge.vs, edge.lf }, { edge.ve, edge.lf });
        add_arc({ edge.ve, edge.rf }, { edge.vs, edge.rf });
    }

    std::vector<std::vector<graph_node_t>> components() const {
        std::set<graph_node_t> visited;
        std::vector<std::vector<graph_node_t>> result;
        for (const auto& [node, neighbors] : adjacent_) {
            (void)neighbors;
            if (!visited.insert(node).second) continue;

            std::vector<graph_node_t> component;
            std::deque<graph_node_t> pending{ node };
            while (!pending.empty()) {
                const graph_node_t current = pending.front();
                pending.pop_front();
                component.push_back(current);
                for (const graph_node_t& neighbor : adjacent_.at(current)) {
                    if (visited.insert(neighbor).second) pending.push_back(neighbor);
                }
            }
            result.push_back(std::move(component));
        }
        return result;
    }

    std::vector<graph_node_t> path(const graph_node_t& start,
                                   const graph_node_t& finish) const {
        if (!outgoing_.count(start) || !outgoing_.count(finish)) return {};

        std::map<graph_node_t, graph_node_t> previous;
        std::set<graph_node_t> visited{ start };
        std::deque<graph_node_t> pending{ start };
        while (!pending.empty()) {
            const graph_node_t current = pending.front();
            pending.pop_front();
            if (current == finish) break;
            for (const graph_node_t& next : outgoing_.at(current)) {
                if (visited.insert(next).second) {
                    previous.emplace(next, current);
                    pending.push_back(next);
                }
            }
        }
        if (!visited.count(finish)) return {};

        std::vector<graph_node_t> result{ finish };
        while (result.back() != start) result.push_back(previous.at(result.back()));
        std::reverse(result.begin(), result.end());
        return result;
    }

private:
    void add_arc(const graph_node_t& from, const graph_node_t& to) {
        outgoing_[from].insert(to);
        outgoing_[to];
        adjacent_[from].insert(to);
        adjacent_[to].insert(from);
    }

    std::map<graph_node_t, std::set<graph_node_t>> outgoing_;
    std::map<graph_node_t, std::set<graph_node_t>> adjacent_;
};

namespace MeshEdge_extrude_edge {
    st_t extrude(const std::string& direction, const st_t& state);
    std::pair<st_t, edge_bevel_setup_t> bevel_setup(const st_t& state);
    st_t apply_bevel_delta(const edge_bevel_setup_t& setup, double delta,
                           const st_t& original_state);

    std::vector<int> vertex_star(int vertex, const we_t& we);

    glm::vec3 face_normal(int face_id, const we_t& we);

    glm::vec3 new_vertex_position(int a, int b, int c, const glm::vec3& normal, const we_t& we);

    edge_t edge_between_vertices(int vertex_a, int vertex_b, int edge_a, int edge_b, const we_t& we);

    int face_between_vertices(int vertex_a, int vertex_b, int default_face, const we_t& we);

    we_t connect_inner(int current, const std::vector<int>& path, const glm::vec3& normal, int default_face, we_t mesh);

    we_t connect_graph(edge_graph_t& graph, int first_new_id, we_t mesh);

    std::pair<we_t, std::set<int>> extrude_edges(const std::set<int>& selected, const we_t& source);
};

#endif // MESHEDGE_EXTRUDE_EDGE_H
