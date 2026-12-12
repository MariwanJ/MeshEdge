// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "e3d.h"
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
#include <stdexcept>
#include "e3d_rib.h"

 // ============================================================================
 // RIB file export
 // ============================================================================

void e3d_rib::write(const char* Filename, const e3d_file_t* File) {
    if (!Filename || !File) {
        throw std::invalid_argument("RIB export requires a filename and file");
    }

    std::ofstream F(Filename);
    if (!F.is_open()) {
        throw std::runtime_error(std::string("Failed to open RIB file: ") + Filename);
    }

    F << "# Exported from " << File->creator << "\n";
    F << "WorldBegin\n";

    for (const auto& Obj : File->objs) {
        write_object(F, Obj);
    }

    F << "WorldEnd\n";
    if (!F) {
        throw std::runtime_error(std::string("Failed while writing RIB file: ") + Filename);
    }
}

void e3d_rib::write(const char* Filename, const std::shared_ptr<e3d_file_t>& File) {
    if (!File) {
        throw std::invalid_argument("RIB export requires a file");
    }
    write(Filename, File.get());
}

void e3d_rib::write_object(std::ofstream& F, const e3d_object_t& Obj) {
    // Export single object to RIB format

    if (!Obj.obj) {
        throw std::invalid_argument("RIB object has no mesh");
    }

    F << "# Object: " << Obj.name << "\n";

    const e3d_mesh_t& Mesh = *Obj.obj;

    F << "AttributeBegin\n";
    F << "SubdivisionMesh \"catmull-clark\"\n";

    // Face counts
    F << "[ ";
    for (const auto& Face : Mesh.fs) {
        F << Face.vs.size() << " ";
    }
    F << "]\n";

    // Vertex indices
    F << "[ ";
    for (const auto& Face : Mesh.fs) {
        for (int Vidx : Face.vs) {
            F << Vidx << " ";
        }
    }
    F << "]\n";

    // Interpolate boundary flag
    F << "[\"interpolateboundary\"] [0 0] [] []\n";

    // Vertices (scaled) - iterate over mesh vertices directly
    F << "\"P\"\n[\n";

    float Scale = 50.0f;

    for (const glm::vec3& vertex : Mesh.vs) {
        F << vertex.x / Scale << " "
            << vertex.y / Scale << " "
            << vertex.z / Scale << "\n";
    }

    F << "]\n";
    F << "AttributeEnd\n";
}