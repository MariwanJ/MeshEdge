// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_MAGNET_H
#define MESHEDGE_MAGNET_H

#include "MeshEdge.h"

#include <string>
#include <vector>

struct magnet_target_t {
    glm::vec3 vector = glm::vec3(0.0f);
    std::set<int> vertices;
};

struct magnet_shape_setup_t {
    int shape_id = 0;
    std::vector<magnet_target_t> targets;
};

struct magnet_setup_t {
    std::string profile = "linear";
    std::string direction = "free";
    bool view_dependent = false;
    double radius = 1.0;
    std::vector<magnet_shape_setup_t> shapes;
};

namespace MeshEdge_magnet {
    magnet_setup_t setup(const std::string& profile,
                         const std::string& direction,
                         const st_t& state);
    st_t apply_delta(const magnet_setup_t& setup,
                     const glm::vec3& delta,
                     const st_t& original_state);
    st_t commit(const st_t& preview_state);
};

#endif // MESHEDGE_MAGNET_H
