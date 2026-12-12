// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_MAT_H_INCLUDED
#define E3D_MAT_H_INCLUDED

#include "e3d.h"
#include <vector>

namespace e3d_mat {
    std::vector<float> identity();

    std::vector<float> compress(const std::vector<float>& Mat);

    std::vector<float> expand(const std::vector<float>& Mat);

    std::vector<float> translate(const std::vector<float>& T);

    std::vector<float> translate(float Tx, float Ty, float Tz);

    std::vector<float> scale(const std::vector<float>& S);

    std::vector<float> scale(float Sx, float Sy, float Sz);

    std::vector<float> rotate(float Angle, const std::vector<float>& Vec);

    std::vector<float> mul(const std::vector<float>& A, const std::vector<float>& B);

    std::vector<float> mul_point(const std::vector<float>& Mat, const std::vector<float>& Point);
};// struct e3d_mat

#endif // E3D_MAT_H_INCLUDED