// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_H_INCLUDED
#define E3D_H_INCLUDED

#include "MeshEdge.h"
#include <vector>
#include <string>
#include <cstring>
#include <glm/glm.hpp>

struct e3d_material_t {
    std::string name;
    glm::vec3 ambient;   // Ambient color
    glm::vec3 diffuse;   // Diffuse color
    glm::vec3 specular;  // Specular color
    float shininess;                     // Shininess (0..1)
    float opacity;                       // Opacity (0..1)
    bool twosided;                      // Twosided material
    std::string diffuse_map;            // Diffuse map name
    std::vector<int> attr;              // Uninterpreted attributes
};

struct e3d_he_t {
    int he = 0;                    // Hard edge ID
};

struct e3d_vertex_t {
    int vertex = 0;                  // Vertex ID
    glm::vec3 pos;                       // Position vector
};

struct e3d_edge_t {
    int edge = 0;                    // Edge ID
    int v1 = 0;                      // First vertex index
    int v2 = 0;                      // Second vertex index
};

struct e3d_face_t {
    int face = 0;                    // Face ID
    std::vector<int> vs;             // List of vertex indices.
    std::vector<int> tx;             // List of texture indices.
    std::vector<int> mat;            // Materials for face.
    int vis = -1;                    // Visible edges (as in 3DS). Default -1 means all visible.
    int edge = 0;                    // Incident edge
};

struct e3d_face_material_t {
    std::string name;
    std::vector<uint16_t> faces;
};

// Polygon mesh using glm vectors and matrices.
struct e3d_mesh_t {
    std::string name;                // Name of object
    std::string type;                // 'triangle' or 'polygon'.
    std::vector<glm::vec3> vs;       // Vertex table (glm::vec3 per vertex).
    std::vector<glm::vec2> tx;       // Texture coordinates.
    std::vector<e3d_face_t> fs;      // Face table (list of e3d_face).
    std::vector<e3d_edge_t> es;       // Edge table (list of e3d_edge)
    std::vector<std::pair<int, int>> he;  // List of hard edges.
    std::vector<e3d_face_material_t> face_materials;  // Material groups from 0x4130 chunks.
    std::vector<e3d_he_t> hehs;      // Hard edge headers
    glm::mat4x4 matrix = glm::mat4x4(1.0f);  // Local coordinate system (identity by default)

    e3d_mesh_t() : type("triangle") {
        // Identity matrix already set in declaration
    }
};

// Object record with all data from OBJ file import.
struct e3d_object_t {
    std::string name;                // Name of object (string).
    e3d_mesh_t* obj;                 // Object mesh implementation.
    std::vector<int> attr;           // List of attributes.
    std::vector<glm::vec3> v;        // Vertex table (glm::vec3 per vertex).
    std::vector<glm::vec2> vt;       // Texture coordinates.
    std::vector<e3d_face_t> f;       // Face table.
    std::vector<glm::vec3> vn;       // Vertex normals.
    std::vector<e3d_material_t> matdef;  // Material definitions.
    std::vector<std::string> matlibs;    // Referenced material libraries.
    std::vector<std::string> face_material_names; // Material name for each face.
    std::string current_material;       // Active OBJ usemtl name.
    std::vector<glm::vec3> vs;       // Vertex table (for direct access)
    std::vector<int> es;             // Edge list (for direct access)
    std::vector<e3d_face_t> fs;      // Face list (for direct access)
    std::vector<e3d_he_t> hehs;      // Hard edges list (for direct access)
};

struct e3d_file_t {
    std::vector<e3d_object_t> objs;  // List of objects.
    std::vector<e3d_material_t> mats; // List of materials.
    std::string creator;              // Creator string.
    std::vector<e3d_material_t> mat;  // Material vector for TDS export
};

// Mesh cleaning function declarations (defined in e3d__meshclean.cpp)
e3d_mesh_t* e3d__meshclean(e3d_mesh_t* Mesh);
std::vector<e3d_face_t> turn_normals(size_t Face,
                                     const std::vector<size_t>& BadFaces,
                                     const std::vector<e3d_face_t>& Fs,
                                     std::vector<e3d_face_t>& Acc);
std::vector<size_t> interior_bad_faces(const std::vector<e3d_face_t>& Fs);

#endif