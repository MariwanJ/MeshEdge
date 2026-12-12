// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "e3d.h"
#include <cmath>
#include <stdexcept>
#include "e3d_vec.h"

 // ============================================================================
 // Vector operations using glm
 // ============================================================================

glm::vec3 e3d_vec::zero() {
    // Create zero vector

    return glm::vec3(0.0f, 0.0f, 0.0f);
}

bool e3d_vec::is_zero(const glm::vec3& V) {
    // Check if vector is zero

    return V.x == 0.0f && V.y == 0.0f && V.z == 0.0f;
}

glm::vec3 e3d_vec::add(const glm::vec3& V1, const glm::vec3& V2) {
    // Add two vectors

    return V1 + V2;
}

glm::vec3 e3d_vec::add(const std::vector<glm::vec3>& Vectors) {
    // Add multiple vectors

    if (Vectors.empty()) {
        throw std::invalid_argument("cannot add an empty vector list");
    }

    glm::vec3 result = zero();

    for (const auto& V : Vectors) {
        result += V;
    }

    return result;
}

glm::vec3 e3d_vec::sub(const glm::vec3& V1, const glm::vec3& V2) {
    // Subtract two vectors

    return V1 - V2;
}

glm::vec3 e3d_vec::mul(const glm::vec3& V, float S) {
    // Multiply vector by scalar

    return V * S;
}

glm::vec3 e3d_vec::divide(const glm::vec3& V, float S) {
    // Divide vector by scalar

    if (S == 0.0f) {
        throw std::domain_error("cannot divide a vector by zero");
    }

    return V / S;
}

glm::vec3 e3d_vec::neg(const glm::vec3& V) {
    // Negate vector

    return -V;
}

float e3d_vec::dot(const glm::vec3& V1, const glm::vec3& V2) {
    // Dot product of two vectors

    return glm::dot(V1, V2);
}

glm::vec3 e3d_vec::cross(const glm::vec3& V1, const glm::vec3& V2) {
    // Cross product of two vectors

    return glm::cross(V1, V2);
}

glm::vec3 e3d_vec::norm_cross(const glm::vec3& V1, const glm::vec3& V2) {
    // Normalized cross product of two vectors

    const glm::vec3 cross_product = cross(V1, V2);
    const float cross_length = glm::length(cross_product);
    return cross_length == 0.0f ? zero() : cross_product / cross_length;
}

float e3d_vec::len(const glm::vec3& V) {
    // Length of vector

    return glm::length(V);
}

float e3d_vec::dist(const glm::vec3& V1, const glm::vec3& V2) {
    // Distance between two points

    return len(sub(V1, V2));
}

glm::vec3 e3d_vec::norm(const glm::vec3& V) {
    // Normalize vector

    const float vector_length = glm::length(V);
    return vector_length == 0.0f ? zero() : V / vector_length;
}

glm::vec3 e3d_vec::normal(const glm::vec3& V1, const glm::vec3& V2, const glm::vec3& V3) {
    // Normal vector from three points

    const glm::vec3 edge1 = V1 - V2;
    const glm::vec3 edge2 = V2 - V3;
    return norm_cross(edge1, edge2);
}

glm::vec3 e3d_vec::average(const std::vector<glm::vec3>& Points) {
    // Average of multiple points

    if (Points.empty()) {
        throw std::invalid_argument("cannot average an empty point list");
    }

    glm::vec3 result = zero();

    for (const auto& P : Points) {
        result += P;
    }

    return divide(result, static_cast<float>(Points.size()));
}