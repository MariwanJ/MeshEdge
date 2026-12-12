// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_VERTEX_H
#define MESHEDGE_VERTEX_H

#include "MeshEdge.h"
#include <stdexcept>
#include <type_traits>
#include <utility>

struct MeshEdge_vertex {
public:
    template <class F, class Acc>
    static Acc fold(F&& f, Acc acc, int vertex, const we_t& we) {
        const int start_edge = we.vs.at(vertex).edge;
        const edge_t& start = we.es.at(start_edge);
        const int start_face = start.lf;
        int edge_id = start_edge;
        int face_id = start_face;
        std::set<std::pair<int, int>> visited;

        for (;;) {
            if (!visited.emplace(edge_id, face_id).second) {
                if (edge_id == start_edge && face_id == start_face) return acc;
                throw std::logic_error("vertex fold encountered a cycle that does not return to its start");
            }

            const edge_t& edge = we.es.at(edge_id);
            int next_edge;
            int next_face;
            if (edge.vs == vertex && edge.lf == face_id) {
                next_edge = edge.rtpr;
                next_face = edge.rf;
            }
            else if (edge.ve == vertex && edge.lf == face_id) {
                next_edge = edge.rtsu;
                next_face = edge.rf;
            }
            else if (edge.vs == vertex && edge.rf == face_id) {
                next_edge = edge.ltsu;
                next_face = edge.lf;
            }
            else if (edge.ve == vertex && edge.rf == face_id) {
                next_edge = edge.ltpr;
                next_face = edge.lf;
            }
            else {
                throw std::logic_error("vertex fold encountered an edge outside the current vertex/face");
            }

            if constexpr (std::is_void_v<std::invoke_result_t<F&, int, int, const edge_t&, Acc&>>) {
                f(edge_id, face_id, edge, acc);
            }
            else {
                acc = f(edge_id, face_id, edge, std::move(acc));
            }

            edge_id = next_edge;
            face_id = next_face;
        }
    }

    template <class F, class Acc>
    static Acc until(F&& f, Acc acc, int vertex, const we_t& we) {
        const int start_edge = we.vs.at(vertex).edge;
        const edge_t& start = we.es.at(start_edge);
        const int start_face = start.lf;
        int edge_id = start_edge;
        int face_id = start_face;
        std::set<std::pair<int, int>> visited;

        for (;;) {
            if (!visited.emplace(edge_id, face_id).second) {
                if (edge_id == start_edge && face_id == start_face) return acc;
                throw std::logic_error("vertex until encountered a cycle that does not return to its start");
            }

            const edge_t& edge = we.es.at(edge_id);
            int next_edge;
            int next_face;
            if (edge.vs == vertex && edge.lf == face_id) {
                next_edge = edge.rtpr;
                next_face = edge.rf;
            }
            else if (edge.ve == vertex && edge.lf == face_id) {
                next_edge = edge.rtsu;
                next_face = edge.rf;
            }
            else if (edge.vs == vertex && edge.rf == face_id) {
                next_edge = edge.ltsu;
                next_face = edge.lf;
            }
            else if (edge.ve == vertex && edge.rf == face_id) {
                next_edge = edge.ltpr;
                next_face = edge.lf;
            }
            else {
                throw std::logic_error("vertex until encountered an edge outside the current vertex/face");
            }

            Acc next_acc = acc;
            if constexpr (std::is_void_v<std::invoke_result_t<F&, int, int, const edge_t&, Acc&>>) {
                next_acc = acc;
                f(edge_id, face_id, edge, next_acc);
            }
            else {
                next_acc = f(edge_id, face_id, edge, acc);
            }
            if (next_acc == acc) return next_acc;
            acc = std::move(next_acc);
            edge_id = next_edge;
            face_id = next_face;
        }
    }

    static int other(int vertex, const edge_t& edge);
    static glm::vec3 pos(int vertex, const we_t& we);
    static glm::vec3 pos(int vertex, const std::map<int, vtx_t>& vertices);
    static glm::vec3 center(const we_t& we);
    static glm::vec3 center(const std::set<int>& vertices, const we_t& we);
    static glm::vec3 center(const std::vector<int>& vertices, const we_t& we);
    static std::vector<glm::vec3> bounding_box(const we_t& we);
    static std::vector<glm::vec3> bounding_box(const std::set<int>& vertices, const we_t& we);
    static std::vector<glm::vec3> bounding_box(const std::vector<int>& vertices, const we_t& we);
    static glm::vec3 normal(int vertex, const we_t& we);
    static std::map<int, std::set<int>> per_face(const std::set<int>& vertices, const we_t& we);
    static std::map<int, std::set<int>> per_face(const std::vector<int>& vertices, const we_t& we);
    static std::set<int> face_vertices(int face, const we_t& we);
    static st_t convert_selection(const st_t& state);
    static st_t select_more(const st_t& state);
    static st_t select_less(const st_t& state);
    static we_t dissolve(int vertex, const we_t& we);
    static std::pair<we_t, int> force_connect(int start_vertex, int end_vertex, int face, const we_t& we);
    static we_t connect(int face, const std::set<int>& vertices, const we_t& we);
    static std::map<int, vtx_t> patch_vertex(int vertex, int incident_edge,
                                             const std::map<int, vtx_t>& vertices);
};

#endif // MESHEDGE_VERTEX_H
