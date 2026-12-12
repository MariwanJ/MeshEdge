// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_OBJ_H_INCLUDED
#define E3D_OBJ_H_INCLUDED

#include "e3d.h"
#include <vector>
#include <string>
#include <utility>
#include <sstream>
#include <fstream>
#include <memory>
#include <tuple>
#include <glm/glm.hpp>

namespace e3d_obj {
    e3d_object_t* read(const char* Filename);
    std::pair<bool, e3d_file_t*> import(const std::string& Name);
    std::pair<bool, e3d_file_t*> import_1(std::ifstream& F, const std::string& Dir);
    std::pair<std::string, e3d_file_t*> import_2(std::ifstream& F, const std::string& Dir);
    e3d_object_t* read(std::ifstream& F);
    void parse(const std::string& Line, e3d_object_t& Object);
    std::pair<int, int> collect_vtxref(const std::string& Tag);
    e3d_file_t* read_matlib(const std::string& Name, const std::string& Dir);
    glm::vec3 parse_matlib_line(const std::string& Line);
    std::pair<bool, std::string> export_object(std::ofstream& F, const e3d_object_t& Obj, int Vbase, int Nbase);
    std::pair<std::string, std::string> materials(const std::string& Name, const std::vector<e3d_material_t>& Mats, const std::string& Creator);
    std::string material(std::ostringstream& Stream, const e3d_material_t& Mat);
    std::string label(std::ostringstream& Stream, const std::string& Creator);
    std::string mesh_info(std::ostringstream& Stream, const e3d_mesh_t& Mesh);
    std::string face_mat(std::ostringstream& Stream, const std::string& Name, const e3d_face_t& Face, int Vbase, int Nbase);
    std::string face(std::ostringstream& Stream, const std::vector<std::pair<float, float>>& Vs, int Vbase, int Nbase);
    void write(const char* Filename, const e3d_object_t* Obj);
    std::pair<bool, std::string> export_file(const std::string& Name, const e3d_file_t* St);
}; // struct e3d_obj

#endif // E3D_OBJ_H_INCLUDED