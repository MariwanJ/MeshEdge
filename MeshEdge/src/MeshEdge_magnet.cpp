// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_magnet.h"

#include "MeshEdge_edge.h"
#include "MeshEdge_face.h"
#include "MeshEdge_vertex.h"

#include <cmath>
#include <limits>
#include <stdexcept>

glm::vec3 normalized(const glm::vec3& vector) {
    const float length = glm::length(vector);
    if (!std::isfinite(length) || length <= std::numeric_limits<float>::epsilon()) {
        throw std::invalid_argument("magnet direction must be nonzero");
    }
    return vector / length;
}

glm::vec3 direction_vector(const std::string& direction) {
    if (direction == "x") return { 1.0f, 0.0f, 0.0f };
    if (direction == "y") return { 0.0f, 1.0f, 0.0f };
    if (direction == "z") return { 0.0f, 0.0f, 1.0f };
    if (direction == "normal") return glm::vec3(0.0f);
    if (direction == "free") return glm::vec3(0.0f);
    throw std::invalid_argument("unsupported magnet direction: " + direction);
}

double falloff(const std::string& profile, double distance) {
    if (!std::isfinite(distance) || distance < 0.0) {
        throw std::invalid_argument("magnet distance must be finite and nonnegative");
    }
    if (profile == "linear") {
        const double value = 1.0 - distance;
        return value <= 0.0 ? 0.0 : value;
    }
    if (profile == "gaussian") {
        return std::exp(-(distance * distance) / 2.0);
    }
    throw std::invalid_argument("unsupported magnet profile: " + profile);
}

magnet_setup_t MeshEdge_magnet::setup(const std::string& profile,
                                   const std::string& direction,
                                   const st_t& state) {
    if (profile != "linear" && profile != "gaussian") {
        throw std::invalid_argument("unsupported magnet profile: " + profile);
    }
    if (state.selmode != "vertex") {
        throw std::invalid_argument("magnet setup requires vertex selection mode");
    }

    magnet_setup_t setup;
    setup.profile = profile;
    setup.direction = direction;
    setup.view_dependent = direction == "free";
    setup.radius = 1.0;
    const glm::vec3 fixed_direction = direction_vector(direction);

    for (const selection_item_t& selection : state.sel) {
        const shape_t& shape = state.shapes.at(selection.first);
        magnet_shape_setup_t shape_setup;
        shape_setup.shape_id = selection.first;

        if (direction == "normal") {
            shape_setup.targets.reserve(selection.second.size());
            for (int vertex_id : selection.second) {
                const glm::vec3 normal = MeshEdge_vertex::normal(vertex_id, shape.sh);
                if (glm::length(normal) > std::numeric_limits<float>::epsilon()) {
                    shape_setup.targets.push_back({ normalized(normal),{ vertex_id } });
                }
            }
        }
        else {
            shape_setup.targets.push_back({
                fixed_direction,
                selection.second
                                          });
        }

        if (!shape_setup.targets.empty()) setup.shapes.push_back(std::move(shape_setup));
    }
    return setup;
}

st_t MeshEdge_magnet::apply_delta(const magnet_setup_t& setup,
                               const glm::vec3& delta,
                               const st_t& original_state) {
    if (!std::isfinite(delta.x) || !std::isfinite(delta.y) || !std::isfinite(delta.z)) {
        throw std::invalid_argument("magnet drag delta must be finite");
    }

    st_t updated = original_state;
    for (const magnet_shape_setup_t& shape_setup : setup.shapes) {
        const shape_t& original_shape = original_state.shapes.at(shape_setup.shape_id);
        shape_t& updated_shape = updated.shapes.at(shape_setup.shape_id);
        std::map<int, glm::vec3> displacement;

        for (const magnet_target_t& target : shape_setup.targets) {
            if (target.vertices.empty()) continue;
            glm::vec3 center(0.0f);
            for (int vertex_id : target.vertices) {
                center += original_shape.sh.vs.at(vertex_id).pos;
            }
            center /= static_cast<float>(target.vertices.size());

            glm::vec3 movement = target.vector;
            if (setup.view_dependent) movement = delta;
            else if (glm::length(movement) > std::numeric_limits<float>::epsilon()) {
                movement *= delta.x;
            }

            for (const auto& [vertex_id, vertex] : original_shape.sh.vs) {
                const double distance =
                    glm::length(vertex.pos - center) / setup.radius;
                const double influence = falloff(setup.profile, distance);
                if (influence < 1.0e-5) continue;
                displacement[vertex_id] += movement * static_cast<float>(influence);
            }
        }

        for (const auto& [vertex_id, offset] : displacement) {
            updated_shape.sh.vs.at(vertex_id).pos =
                original_shape.sh.vs.at(vertex_id).pos + offset;
        }
    }
    updated.saved = false;
    return updated;
}

st_t MeshEdge_magnet::commit(const st_t& preview_state) {
    st_t committed = preview_state;
    committed.drag = "undefined";
    committed.saved = false;
    return committed;
}