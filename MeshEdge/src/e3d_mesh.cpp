// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "e3d_mesh.h"
#include <vector>
#include <map>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstddef>

 // ============================================================================
 // Helper functions
 // ============================================================================

glm::vec3 e3d_mesh::pos(const e3d_mesh_t* M, int i) {
    return M->vs[i];
}

glm::vec3 e3d_mesh::sub(const glm::vec3& a, const glm::vec3& b) {
    return a - b;
}

glm::vec3 e3d_mesh::cross(const glm::vec3& a, const glm::vec3& b) {
    return glm::cross(a, b);
}

float e3d_mesh::dot(const glm::vec3& a, const glm::vec3& b) {
    return glm::dot(a, b);
}

float e3d_mesh::length(const glm::vec3& a) {
    return glm::length(a);
}

// Newell's method: works for any planar polygon (triangle, quad, n-gon).
glm::vec3 e3d_mesh::newell(const std::vector<glm::vec3>& P) {
    glm::vec3 N(0.0f, 0.0f, 0.0f);
    const size_t n = P.size();
    for (size_t i = 0; i < n; i++) {
        const glm::vec3& a = P[i];
        const glm::vec3& b = P[(i + 1) % n];
        N.x += (a.y - b.y) * (a.z + b.z);
        N.y += (a.z - b.z) * (a.x + b.x);
        N.z += (a.x - b.x) * (a.y + b.y);
    }
    return N;
}

bool e3d_mesh::valid_face(const e3d_mesh_t* M, const e3d_face_t& F) {
    if (F.vs.size() < 3) return false;
    for (auto v : F.vs)
        if (v < 0 || static_cast<size_t>(v) >= M->vs.size()) return false;
    return true;
}

// Build a new face from corners (src face, local index) keeping mat/tx.
e3d_face_t e3d_mesh::make_face(const e3d_face_t& base, const std::vector<Corner>& corners, int vis) {
    e3d_face_t f = base;
    f.vs.clear();
    f.tx.clear();
    for (const auto& c : corners) {
        f.vs.push_back(c.first->vs[c.second]);
        if (!c.first->tx.empty())
            f.tx.push_back(c.first->tx[c.second]);
    }
    f.vis = vis;
    return f;
}

// ============================================================================
// Ear clipping triangulation
// ============================================================================

std::vector<std::array<size_t, 3>> e3d_mesh::ear_clip(const e3d_mesh_t* M, const e3d_face_t& F) {
    const size_t n = F.vs.size();
    std::vector<glm::vec3> P3;
    for (auto v : F.vs) P3.push_back(pos(M, v));

    // Project to the 2D plane where the polygon has the largest extent
    glm::vec3 N = newell(P3);
    int drop = 0;
    if (std::fabs(N.y) > std::fabs(N.x)) drop = 1;
    else if (std::fabs(N.z) > std::fabs(N.x)) drop = 2;
    int a = (drop + 1) % 3, b = (drop + 2) % 3;
    if (N.x < 0) std::swap(a, b);

    std::vector<std::array<float, 2>> P2(n);
    for (size_t i = 0; i < n; i++) P2[i] = { P3[i][a], P3[i][b] };

    auto cross2 = [&](size_t o, size_t p, size_t q) {
        return (P2[p][0] - P2[o][0]) * (P2[q][1] - P2[o][1]) -
            (P2[p][1] - P2[o][1]) * (P2[q][0] - P2[o][0]);
        };

    std::vector<size_t> rem(n);
    for (size_t i = 0; i < n; i++) rem[i] = i;

    std::vector<std::array<size_t, 3>> Tris;

    while (rem.size() > 3) {
        bool found = false;
        const size_t m = rem.size();
        for (size_t k = 0; k < m && !found; k++) {
            size_t ip = rem[(k + m - 1) % m], ic = rem[k], in = rem[(k + 1) % m];
            if (cross2(ip, ic, in) <= 1e-12f) continue;

            bool inside = false;
            for (size_t r : rem) {
                if (r == ip || r == ic || r == in) continue;
                if (cross2(ip, ic, r) >= 0 && cross2(ic, in, r) >= 0 && cross2(in, ip, r) >= 0) {
                    inside = true; break;
                }
            }
            if (inside) continue;

            Tris.push_back({ ip, ic, in });
            rem.erase(rem.begin() + k);
            found = true;
        }
        if (!found) {
            for (size_t k = 1; k + 1 < rem.size(); k++)
                Tris.push_back({ rem[0], rem[k], rem[k + 1] });
            return Tris;
        }
    }
    Tris.push_back({ rem[0], rem[1], rem[2] });
    return Tris;
}

// ============================================================================
// Mesh utilities
// ============================================================================

e3d_mesh_t* e3d_mesh::clean(e3d_mesh_t* Mesh) {
    if (!Mesh) return nullptr;
    return e3d__meshclean(Mesh);
}

std::vector<e3d_face_t> e3d_mesh::triangulate(e3d_mesh_t* Mesh) {
    if (!Mesh || Mesh->type != "poly") return {};

    std::vector<e3d_face_t> Result;

    for (const auto& Face : Mesh->fs) {
        const size_t n = Face.vs.size();

        if (n < 3) continue;
        if (n == 3) {
            Result.push_back(Face);
            continue;
        }

        if (n == 4) {
            Result.push_back(e3d_mesh::make_face(Face, { { &Face,0 },{ &Face,1 },{ &Face,2 } }, 6));
            Result.push_back(e3d_mesh::make_face(Face, { { &Face,2 },{ &Face,3 },{ &Face,0 } }, 6));
            continue;
        }

        if (!valid_face(Mesh, Face)) {
            Result.push_back(Face);
            continue;
        }

        for (const auto& t : ear_clip(Mesh, Face))
            Result.push_back(make_face(Face,
                                       { { &Face, t[0] },{ &Face, t[1] },{ &Face, t[2] } }, 7));
    }
    return Result;
}

std::vector<e3d_face_t> e3d_mesh::make_quads(e3d_mesh_t* Mesh) {
    if (!Mesh) return {};

    const auto& Fs = Mesh->fs;
    std::vector<bool> used(Fs.size(), false);

    std::map<std::pair<int, int>, std::vector<size_t>> Edges;
    for (size_t fi = 0; fi < Fs.size(); fi++) {
        if (Fs[fi].vs.size() != 3) continue;
        for (size_t k = 0; k < 3; k++) {
            int a = Fs[fi].vs[k], b = Fs[fi].vs[(k + 1) % 3];
            Edges[{std::min(a, b), std::max(a, b)}].push_back(fi);
        }
    }

    std::vector<e3d_face_t> Result;

    for (size_t fi = 0; fi < Fs.size(); fi++) {
        if (used[fi]) continue;
        used[fi] = true;
        const auto& F = Fs[fi];

        if (F.vs.size() != 3 || !valid_face(Mesh, F)) {
            Result.push_back(F);
            continue;
        }

        bool merged = false;
        for (size_t k = 0; k < 3 && !merged; k++) {
            int a = F.vs[k], b = F.vs[(k + 1) % 3];
            auto it = Edges.find({ std::min(a, b), std::max(a, b) });
            if (it == Edges.end()) continue;

            for (size_t pj : it->second) {
                if (pj == fi || used[pj]) continue;
                const auto& G = Fs[pj];
                if (G.vs.size() != 3 || !valid_face(Mesh, G)) continue;
                if (G.mat != F.mat) continue;

                int m = -1;
                for (size_t j = 0; j < 3; j++)
                    if (G.vs[j] == b && G.vs[(j + 1) % 3] == a) { m = (int)j; break; }
                if (m < 0) continue;

                std::vector<Corner> q = {
                    { &F, k },{ &G, (size_t)(m + 2) % 3 },
                    { &F, (k + 1) % 3 },{ &F, (k + 2) % 3 } };

                std::vector<glm::vec3> P;
                for (auto& c : q) P.push_back(pos(Mesh, c.first->vs[c.second]));

                glm::vec3 N1 = newell({ pos(Mesh,F.vs[0]), pos(Mesh,F.vs[1]), pos(Mesh,F.vs[2]) });
                glm::vec3 N2 = newell({ pos(Mesh,G.vs[0]), pos(Mesh,G.vs[1]), pos(Mesh,G.vs[2]) });
                float l1 = length(N1), l2 = length(N2);
                if (l1 < 1e-9f || l2 < 1e-9f) continue;
                if (dot(N1, N2) / (l1 * l2) < 0.9999f) continue;

                bool convex = true;
                for (size_t i = 0; i < 4; i++) {
                    glm::vec3 e1 = sub(P[(i + 1) % 4], P[i]);
                    glm::vec3 e2 = sub(P[(i + 2) % 4], P[(i + 1) % 4]);
                    if (dot(cross(e1, e2), N1) <= 0) { convex = false; break; }
                }
                if (!convex) continue;

                Result.push_back(e3d_mesh::make_face(F, q, F.vis));
                used[pj] = true;
                merged = true;
                break;
            }
        }
        if (!merged) Result.push_back(F);
    }
    return Result;
}

// One averaged, normalized normal per vertex.
std::vector<glm::vec3> e3d_mesh::vertex_normals(e3d_mesh_t* Mesh) {
    if (!Mesh || Mesh->vs.empty()) return {};

    std::vector<glm::vec3> Acc(Mesh->vs.size(), glm::vec3{ 0.0f, 0.0f, 0.0f });

    for (const auto& Face : Mesh->fs) {
        if (!valid_face(Mesh, Face)) continue;

        std::vector<glm::vec3> P;
        for (auto v : Face.vs) P.push_back(pos(Mesh, v));

        glm::vec3 N = newell(P);
        for (auto v : Face.vs)
            Acc[v] += N;
    }

    for (size_t i = 0; i < Acc.size(); i++) {
        glm::vec3& N = Acc[i];
        float Len = length(N);
        if (Len < 0.0001f) continue;
        N.x /= Len;
        N.y /= Len;
        N.z /= Len;
    }
    return Acc;
}