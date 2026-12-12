// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_body.h"

#include "MeshEdge_edge.h"
#include "MeshEdge_face.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace {
    we_t cleanup_mesh(const we_t& source) {
        we_t mesh = source;
        std::vector<int> vertices;
        vertices.reserve(mesh.vs.size());
        for (const auto& [id, vertex] : mesh.vs) {
            (void)vertex;
            vertices.push_back(id);
        }

        for (int vertex_id : vertices) {
            const auto vertex = mesh.vs.find(vertex_id);
            if (vertex == mesh.vs.end()) continue;
            const auto incident = mesh.es.find(vertex->second.edge);
            if (incident == mesh.es.end()) {
                throw std::logic_error("cleanup found a vertex without an incident edge");
            }
            const edge_t& edge = incident->second;
            const bool winged = (edge.vs == vertex_id && edge.ltsu == edge.rtpr) ||
                (edge.ve == vertex_id && edge.rtsu == edge.ltpr);
            if (winged) mesh = MeshEdge_vertex::dissolve(vertex_id, mesh);
        }

        std::vector<int> short_edges;
        for (const auto& [edge_id, edge] : mesh.es) {
            const glm::vec3& start = mesh.vs.at(edge.vs).pos;
            const glm::vec3& end = mesh.vs.at(edge.ve).pos;
            if (glm::distance(start, end) < 1.0e-3f) {
                short_edges.push_back(edge_id);
            }
        }
        std::reverse(short_edges.begin(), short_edges.end());
        for (int edge_id : short_edges) {
            mesh = MeshEdge_edge::collapse_edge(edge_id, mesh);
        }
        return mesh;
    }
}

st_t MeshEdge_body::cleanup(const st_t& state) {
    st_t cleaned = state;
    for (const selection_item_t& selection : state.sel) {
        shape_t& shape = cleaned.shapes.at(selection.first);
        shape.sh = cleanup_mesh(shape.sh);
    }
    return cleaned;
}

st_t MeshEdge_body::flip(const std::string& axis, const st_t& state) {
    int coordinate;
    if (axis == "x") coordinate = 0;
    else if (axis == "y") coordinate = 1;
    else if (axis == "z") coordinate = 2;
    else throw std::invalid_argument("flip axis must be x, y, or z");

    st_t flipped = state;
    for (const selection_item_t& selection : state.sel) {
        shape_t& shape = flipped.shapes.at(selection.first);
        const std::vector<glm::vec3> bounds =
            MeshEdge_vertex::bounding_box(shape.sh);
        if (bounds.size() != 2) {
            throw std::invalid_argument("cannot flip an object with no vertices");
        }
        const float center = (bounds[0][coordinate] + bounds[1][coordinate]) * 0.5f;
        for (auto& [vertex_id, vertex] : shape.sh.vs) {
            (void)vertex_id;
            vertex.pos[coordinate] = 2.0f * center - vertex.pos[coordinate];
        }
        shape.sh = MeshEdge_we::invert_normals(shape.sh);
    }
    return flipped;
}

st_t MeshEdge_body::auto_smooth(const st_t& state) {
    st_t smoothed = state;
    for (const selection_item_t& selection : state.sel) {
        we_t& mesh = smoothed.shapes.at(selection.first).sh;
        for (const auto& [edge_id, edge] : mesh.es) {
            const glm::vec3 left = MeshEdge_face::normal(edge.lf, mesh);
            const glm::vec3 right = MeshEdge_face::normal(edge.rf, mesh);
            if (glm::dot(left, left) == 0.0f || glm::dot(right, right) == 0.0f) {
                continue;
            }
            if (glm::dot(left, right) < 0.5f) mesh.he.insert(edge_id);
            else mesh.he.erase(edge_id);
        }
    }
    return smoothed;
}