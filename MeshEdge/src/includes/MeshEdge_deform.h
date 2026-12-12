// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_DEFORM_H
#define MESHEDGE_DEFORM_H

#include "MeshEdge.h"

struct deform_shape_setup_t {
    int shape_id = 0;
    std::set<int> vertices;
    std::map<int, glm::vec3> vectors;
    double axis_minimum = 0.0;
    double axis_range = 0.0;
};

struct deform_setup_t {
    std::string kind;
    std::string primary_axis;
    std::string effect_axis;
    std::vector<deform_shape_setup_t> shapes;
};

namespace MeshEdge_deform {
    deform_setup_t setup(const std::string& kind,
                         const std::string& primary_axis,
                         const std::string& effect_axis,
                         const st_t& state);
    st_t apply_delta(const deform_setup_t& setup, double delta,
                     const st_t& original_state);
    st_t commit(const st_t& preview_state);
}

#endif // MESHEDGE_DEFORM_H
