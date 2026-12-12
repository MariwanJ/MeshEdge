// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_deform.h"

#include "MeshEdge_vertex.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <stdexcept>

namespace {
    constexpr double pi = 3.1416;

    int axis_index(const std::string& axis) {
        if (axis == "x") return 0;
        if (axis == "y") return 1;
        if (axis == "z") return 2;
        throw std::invalid_argument("deform axis must be x, y, or z");
    }

    glm::vec3 normalized_or_zero(const glm::vec3& vector) {
        const float length = glm::length(vector);
        return length > std::numeric_limits<float>::epsilon()
            ? vector / length
            : glm::vec3(0.0f);
    }

    glm::vec3 crumple_vector(std::mt19937& random) {
        std::uniform_real_distribution<double> uniform(
            std::numeric_limits<double>::min(), 1.0);
        const double first_radius = std::sqrt(-2.0 * std::log(uniform(random)));
        const double first_angle = 2.0 * pi * uniform(random);
        const double second_radius = std::sqrt(-2.0 * std::log(uniform(random)));
        const double second_angle = 2.0 * pi * uniform(random);
        return {
            static_cast<float>(first_radius * std::cos(first_angle) - 0.5),
            static_cast<float>(first_radius * std::sin(first_angle) - 0.5),
            static_cast<float>(second_radius * std::cos(second_angle) - 0.5)
        };
    }

    void validate_deformer(const std::string& kind, const std::string& primary,
                           const std::string& effect) {
        if (kind == "crumple" || kind == "inflate") {
            if (!primary.empty() || !effect.empty()) {
                throw std::invalid_argument(kind + " does not take axis arguments");
            }
            return;
        }
        if (kind == "twist") {
            (void)axis_index(primary);
            if (!effect.empty()) {
                throw std::invalid_argument("twist does not take an effect axis");
            }
            return;
        }
        if (kind != "taper") {
            throw std::invalid_argument("unsupported deformer: " + kind);
        }

        (void)axis_index(primary);
        const bool valid_effect =
            (primary == "x" && (effect == "yz" || effect == "y" || effect == "z")) ||
            (primary == "y" && (effect == "xz" || effect == "x" || effect == "z")) ||
            (primary == "z" && (effect == "xy" || effect == "x" || effect == "y"));
        if (!valid_effect) {
            throw std::invalid_argument("unsupported taper effect for primary axis");
        }
    }

    void set_scaled_axis(glm::vec3& position, const std::string& effect,
                         int primary, float scale) {
        if (effect.size() == 2) {
            for (int coordinate = 0; coordinate < 3; ++coordinate) {
                if (coordinate != primary) position[coordinate] *= scale;
            }
            return;
        }
        position[axis_index(effect)] *= scale;
    }
}

deform_setup_t MeshEdge_deform::setup(const std::string& kind,
                                   const std::string& primary_axis,
                                   const std::string& effect_axis,
                                   const st_t& state) {
    validate_deformer(kind, primary_axis, effect_axis);
    if (state.selmode != "vertex") {
        throw std::invalid_argument("deform requires vertex selection mode");
    }

    deform_setup_t setup;
    setup.kind = kind;
    setup.primary_axis = primary_axis;
    setup.effect_axis = effect_axis;

    std::mt19937 random;
    if (kind == "crumple") {
        std::random_device entropy;
        std::seed_seq seed{ entropy(), entropy(), entropy(), entropy() };
        random.seed(seed);
    }

    for (const selection_item_t& selection : state.sel) {
        const shape_t& shape = state.shapes.at(selection.first);
        if (selection.second.empty()) continue;

        deform_shape_setup_t shape_setup;
        shape_setup.shape_id = selection.first;
        shape_setup.vertices = selection.second;

        if (kind == "crumple") {
            for (int vertex_id : selection.second) {
                (void)shape.sh.vs.at(vertex_id);
                shape_setup.vectors.emplace(vertex_id, crumple_vector(random));
            }
        }
        else if (kind == "inflate") {
            const glm::vec3 center =
                MeshEdge_vertex::center(selection.second, shape.sh);
            double radius = 0.0;
            for (int vertex_id : selection.second) {
                radius = std::max(radius, static_cast<double>(
                    glm::distance(center, shape.sh.vs.at(vertex_id).pos)));
            }
            for (int vertex_id : selection.second) {
                const glm::vec3 offset =
                    shape.sh.vs.at(vertex_id).pos - center;
                const float distance = glm::length(offset);
                shape_setup.vectors.emplace(
                    vertex_id,
                    normalized_or_zero(offset) *
                    static_cast<float>(radius - distance));
            }
        }
        else {
            const int coordinate = axis_index(primary_axis);
            if (shape.sh.vs.empty()) continue;
            shape_setup.axis_minimum =
                shape.sh.vs.begin()->second.pos[coordinate];
            double maximum = shape_setup.axis_minimum;
            for (const auto& [vertex_id, vertex] : shape.sh.vs) {
                (void)vertex_id;
                shape_setup.axis_minimum =
                    std::min(shape_setup.axis_minimum,
                             static_cast<double>(vertex.pos[coordinate]));
                maximum = std::max(maximum,
                                   static_cast<double>(vertex.pos[coordinate]));
            }
            shape_setup.axis_range = maximum - shape_setup.axis_minimum;
        }
        setup.shapes.push_back(std::move(shape_setup));
    }
    return setup;
}

st_t MeshEdge_deform::apply_delta(const deform_setup_t& setup, double delta,
                               const st_t& original_state) {
    if (!std::isfinite(delta)) {
        throw std::invalid_argument("deform drag delta must be finite");
    }

    if (setup.kind == "crumple") delta = std::clamp(delta, 0.0, 10.0);
    else if (setup.kind == "inflate") delta = std::clamp(delta, -1.0, 1.0);
    else if (setup.kind == "taper") delta = std::max(delta, -1.0);

    st_t deformed = original_state;
    for (const deform_shape_setup_t& shape_setup : setup.shapes) {
        const shape_t& original = original_state.shapes.at(shape_setup.shape_id);
        shape_t& updated = deformed.shapes.at(shape_setup.shape_id);

        if (setup.kind == "crumple" || setup.kind == "inflate") {
            const double scale = setup.kind == "crumple"
                ? delta / 4.0
                : delta;
            for (const auto& [vertex_id, vector] : shape_setup.vectors) {
                updated.sh.vs.at(vertex_id).pos =
                    original.sh.vs.at(vertex_id).pos +
                    vector * static_cast<float>(scale);
            }
            continue;
        }

        const int coordinate = axis_index(setup.primary_axis);
        if (shape_setup.axis_range <= std::numeric_limits<double>::epsilon()) {
            continue;
        }
        for (int vertex_id : shape_setup.vertices) {
            const glm::vec3& original_position =
                original.sh.vs.at(vertex_id).pos;
            glm::vec3 position = original_position;
            const double distance =
                original_position[coordinate] - shape_setup.axis_minimum;

            if (setup.kind == "taper") {
                const double factor =
                    delta + 1.0 - delta *
                    (distance / shape_setup.axis_range);
                set_scaled_axis(position, setup.effect_axis, coordinate,
                                static_cast<float>(factor));
            }
            else {
                const float angle = static_cast<float>(
                    delta * 2.0 * pi * distance / shape_setup.axis_range);
                const float cosine = std::cos(angle);
                const float sine = std::sin(angle);
                if (coordinate == 0) {
                    position.y = original_position.y * cosine -
                        original_position.z * sine;
                    position.z = original_position.y * sine +
                        original_position.z * cosine;
                }
                else if (coordinate == 1) {
                    position.x = original_position.x * cosine +
                        original_position.z * sine;
                    position.z = original_position.z * cosine -
                        original_position.x * sine;
                }
                else {
                    position.x = original_position.x * cosine -
                        original_position.y * sine;
                    position.y = original_position.x * sine +
                        original_position.y * cosine;
                }
            }
            updated.sh.vs.at(vertex_id).pos = position;
        }
    }
    deformed.saved = false;
    return deformed;
}

st_t MeshEdge_deform::commit(const st_t& preview_state) {
    st_t committed = preview_state;
    committed.drag = "undefined";
    committed.saved = false;
    return committed;
}