// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "e3d.h"
#include "e3d_mat.h"

 // ============================================================================
 // Matrix operations - using 14-element format matching Erlang tuples
 // Format: {A,B,C,0.0,D,E,F,0.0,G,H,I,0.0,Tx,Ty,Tz,1.0}
 //          or {A_a,A_b,A_c,A_d,A_e,A_f,A_g,A_h,A_i,A_tx,A_ty,A_tz} for 12-element
 // ============================================================================

std::vector<float> e3d_mat::identity() {
    // Create identity matrix - Erlang returns: {One,Zero,Zero, Zero,One,Zero, Zero,Zero,One, Zero,Zero,Zero}
    // Which is: {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0}
    // We use 14-element format: {A,B,C,0.0,D,E,F,0.0,G,H,I,0.0,Tx,Ty,Tz,1.0}

    std::vector<float> result(14);

    result[0] = 1.0f;
    result[4] = 1.0f;
    result[8] = 1.0f;
    result[13] = 1.0f;  // homogeneous coordinate

    return result;
}

std::vector<float> e3d_mat::compress(const std::vector<float>& Mat) {
    // Compress matrix (remove zero rows/cols)
    // Erlang: compress({A,B,C,0.0,D,E,F,0.0,G,H,I,0.0,Tx,Ty,Tz,1.0}) -> {A,B,C,D,E,F,G,H,I,Tx,Ty,Tz}
    // Returns 12-element vector

    if (Mat.size() != 14) return {};

    float A = Mat[0];
    float B = Mat[1];
    float C = Mat[2];
    float D = Mat[4];
    float E = Mat[5];
    float F = Mat[6];
    float G = Mat[8];
    float H = Mat[9];
    float I = Mat[10];
    float Tx = Mat[11];
    float Ty = Mat[12];
    float Tz = Mat[13];

    std::vector<float> result(12);

    result[0] = A;
    result[1] = B;
    result[2] = C;
    result[3] = D;
    result[4] = E;
    result[5] = F;
    result[6] = G;
    result[7] = H;
    result[8] = I;
    result[9] = Tx;
    result[10] = Ty;
    result[11] = Tz;

    return result;
}

std::vector<float> e3d_mat::expand(const std::vector<float>& Mat) {
    // Expand matrix (add zero rows/cols)
    // Erlang: expand({A,B,C,D,E,F,G,H,I,Tx,Ty,Tz}) -> {A,B,C,0.0,D,E,F,0.0,G,H,I,0.0,Tx,Ty,Tz,1.0}
    if (Mat.size() == 12) {
        std::vector<float> result(14);

        for (size_t i = 0; i < 12; i++) {
            result[i] = Mat[i];
        }

        result[3] = 0.0f;
        result[7] = 0.0f;
        result[11] = 0.0f;
        result[13] = 1.0f;

        return result;
    }
    else {
        // Already expanded format (14-element)
        return Mat;
    }
}

std::vector<float> e3d_mat::translate(const std::vector<float>& T) {
    // Create translation matrix from vector
    // Erlang: translate({X,Y,Z}) -> translate(X, Y, Z)

    if (T.size() != 3) return {};

    float Tx = T[0];
    float Ty = T[1];
    float Tz = T[2];

    return translate(Tx, Ty, Tz);
}

std::vector<float> e3d_mat::translate(float Tx, float Ty, float Tz) {
    // Create translation matrix with separate arguments
    // Erlang: translate(Tx, Ty, Tz) -> {One,Zero,Zero, Zero,One,Zero, Zero,Zero,One, Tx,Ty,Tz}
    // Which is: {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, Tx, Ty, Tz}
    // We use 14-element format

    std::vector<float> result(14);

    result[0] = 1.0f;
    result[4] = 1.0f;
    result[8] = 1.0f;
    result[3] = Tx;
    result[7] = Ty;
    result[11] = Tz;
    result[13] = 1.0f;  // homogeneous coordinate

    return result;
}

std::vector<float> e3d_mat::scale(const std::vector<float>& S) {
    // Create scaling matrix from vector
    // Erlang: scale({X,Y,Z}) -> scale(X, Y, Z)

    if (S.size() != 3) return {};

    float Sx = S[0];
    float Sy = S[1];
    float Sz = S[2];

    return scale(Sx, Sy, Sz);
}

std::vector<float> e3d_mat::scale(float Sx, float Sy, float Sz) {
    // Create scaling matrix with separate arguments
    // Erlang: scale(Sx, Sy, Sz) -> {Sx,Zero,Zero, Zero,Sy,Zero, Zero,Zero,Sz, Zero,Zero,Zero}
    // Which is: {Sx, 0.0, 0.0, 0.0, Sy, 0.0, 0.0, 0.0, Sz, 0.0, 0.0, 0.0}
    // We use 14-element format

    std::vector<float> result(14);

    result[0] = Sx;
    result[4] = Sy;
    result[8] = Sz;
    result[3] = 0.0f;
    result[7] = 0.0f;
    result[11] = 0.0f;
    result[13] = 1.0f;  // homogeneous coordinate

    return result;
}

std::vector<float> e3d_mat::rotate(float Angle, const std::vector<float>& Vec) {
    // Create rotation matrix around axis
    // Erlang: rotate(Angle, {X,Y,Z}) -> {M1,M2,M3, 0.0, M4,M5,M6, 0.0, M7,M8,M9, 0.0,0.0,0.0}

    if (Vec.size() != 3) return {};

    float X = Vec[0];
    float Y = Vec[1];
    float Z = Vec[2];

    float A = Angle * 3.1416f / 180.0f;
    float CosA = std::cos(A);
    float SinA = std::sin(A);

    // S = [0, -Z, Y, Z, 0, -X, -Y, X, 0] (from Erlang)
    float S[9] = {
        0.0f, -Z, Y,
         Z, 0.0f, -X,
        -Y, X, 0.0f
    };

    // Outer product of axis with itself: Uut = [X*X, X*Y, X*Z, Y*X, Y*Y, Y*Z, Z*X, Z*Y, Z*Z]
    float Uut[9] = {
        X * X, X * Y, X * Z,
        Y * X, Y * Y, Y * Z,
        Z * X, Z * Y, Z * Z
    };

    // Identity matrix: I = [1,0,0, 0,1,0, 0,0,1]
    float I[9] = { 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f };

    // Rotation matrix calculation using Rodrigues' formula
    // M = rot_add(M0, rot_mul(S, SinA)) where M0 = rot_add(Uut, rot_mul(rot_sub(I, Uut), CosA))

    std::vector<float> result(14);

    // Calculate rotation matrix elements
    float m00 = CosA + X * X * (1.0f - CosA);
    float m01 = S[1] * SinA + X * Y * (1.0f - CosA);
    float m02 = S[2] * SinA + X * Z * (1.0f - CosA);

    float m10 = S[3] * SinA + Y * X * (1.0f - CosA);
    float m11 = CosA + Y * Y * (1.0f - CosA);
    float m12 = S[5] * SinA + Y * Z * (1.0f - CosA);

    float m20 = S[6] * SinA + Z * X * (1.0f - CosA);
    float m21 = S[7] * SinA + Z * Y * (1.0f - CosA);
    float m22 = CosA + Z * Z * (1.0f - CosA);

    // Fill rotation part of 4x4 matrix (indices 0-8 for rotation, rest are translation/identity)
    result[0] = m00;
    result[1] = m01;
    result[2] = m02;
    result[3] = 0.0f;

    result[4] = m10;
    result[5] = m11;
    result[6] = m12;
    result[7] = 0.0f;

    result[8] = m20;
    result[9] = m21;
    result[10] = m22;
    result[11] = 0.0f;
    result[12] = 0.0f;
    result[13] = 1.0f;

    return result;
}

std::vector<float> e3d_mat::mul(const std::vector<float>& A, const std::vector<float>& B) {
    // Multiply two matrices
    // Erlang: mul({A_a,...,A_tz}, {B_a,...,B_tz}) -> {result0-11}
    // Returns 12-element vector (compressed format)

    if (A.size() != 14 || B.size() != 14) return {};

    // Extract rotation matrix elements from A
    float Aa = A[0], Ab = A[1], Ac = A[2], Ad = A[4], Ae = A[5], Af = A[6];
    float Ag = A[8], Ah = A[9], Ai = A[10];

    // Extract rotation matrix elements from B
    float Ba = B[0], Bb = B[1], Bc = B[2], Bd = B[4], Be = B[5], Bf = B[6];
    float Bg = B[8], Bh = B[9], Bi = B[10];

    // Extract translations
    float ATx = A[11], ATy = A[12], ATz = A[13];
    float BTx = B[11], BTy = B[12], BTz = B[13];

    // Matrix multiplication: C = A * B
    // C_ij = sum_k(A_ik * B_kj) for i,j in {0,1,2}
    float Ca = Aa * Ba + Ab * Bd + Ac * Bg;
    float Cb = Aa * Bb + Ab * Be + Ac * Bh;
    float Cc = Aa * Bc + Ab * Bf + Ac * Bi;

    float Cd = Ad * Ba + Ae * Bd + Af * Bg;
    float Ce = Ad * Bb + Ae * Be + Af * Bh;
    float Cf = Ad * Bc + Ae * Bf + Af * Bi;

    float Cg = Ag * Ba + Ah * Bd + Ai * Bg;
    float Ch = Ag * Bb + Ah * Be + Ai * Bh;
    float Ci = Ag * Bc + Ah * Bf + Ai * Bi;

    // Translation: new_T = A_translation * B_rotation + A_translation + B_translation
    float CTx = Ad * Ba + Ae * Bd + Af * Bg + ATx + BTx;
    float CTy = Ad * Bb + Ae * Be + Af * Bh + ATy + BTy;
    float CTz = Ad * Bc + Ae * Bf + Af * Bi + ATz + BTz;

    // Return compressed 12-element format
    std::vector<float> result(12);

    result[0] = Ca;
    result[1] = Cb;
    result[2] = Cc;
    result[3] = Cd;
    result[4] = Ce;
    result[5] = Cf;
    result[6] = Cg;
    result[7] = Ch;
    result[8] = Ci;
    result[9] = CTx;
    result[10] = CTy;
    result[11] = CTz;

    return result;
}

std::vector<float> e3d_mat::mul_point(const std::vector<float>& Mat, const std::vector<float>& Point) {
    // Multiply matrix with point
    // Erlang: mul_point({A,B,C,D,E,F,G,H,I,Tx,Ty,Tz}, {X,Y,Z}) -> share(X*A + Y*D + Z*G + Tx, ...)
    // Returns 3-element vector

    if (Mat.size() != 12 || Point.size() != 3) return {};

    float X = Point[0];
    float Y = Point[1];
    float Z = Point[2];

    std::vector<float> result(3);

    // For compressed matrix format {A,B,C,D,E,F,G,H,I,Tx,Ty,Tz}
    result[0] = Mat[0] * X + Mat[3] * Y + Mat[6] * Z + Mat[9];
    result[1] = Mat[1] * X + Mat[4] * Y + Mat[7] * Z + Mat[10];
    result[2] = Mat[2] * X + Mat[5] * Y + Mat[8] * Z + Mat[11];

    return result;
}