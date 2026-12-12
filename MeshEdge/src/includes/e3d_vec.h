// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_VEC_H_INCLUDED
#define E3D_VEC_H_INCLUDED

#include "e3d.h"
#include <vector>

namespace e3d_vec {
    glm::vec3 zero();
    bool is_zero(const glm::vec3& V);

    glm::vec3 add(const glm::vec3& V1, const glm::vec3& V2);

    glm::vec3 add(const std::vector<glm::vec3>& Vectors);

    glm::vec3 sub(const glm::vec3& V1, const glm::vec3& V2);

    glm::vec3 mul(const glm::vec3& V, float S);

    glm::vec3 divide(const glm::vec3& V, float S);

    glm::vec3 neg(const glm::vec3& V);

    float dot(const glm::vec3& V1, const glm::vec3& V2);

    glm::vec3 cross(const glm::vec3& V1, const glm::vec3& V2);

    glm::vec3 norm_cross(const glm::vec3& V1, const glm::vec3& V2);

    float len(const glm::vec3& V);

    float dist(const glm::vec3& V1, const glm::vec3& V2);

    glm::vec3 norm(const glm::vec3& V);

    glm::vec3 normal(const glm::vec3& V1, const glm::vec3& V2, const glm::vec3& V3);

    glm::vec3 average(const std::vector<glm::vec3>& Points);
}; // struct e3d_vec

#endif // E3D_VEC_H_INCLUDED