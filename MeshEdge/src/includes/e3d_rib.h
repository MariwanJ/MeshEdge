// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_RIB_H_INCLUDED
#define E3D_RIB_H_INCLUDED

#include "e3d.h"
#include <vector>
#include <string>
#include <memory>

namespace e3d_rib {
    void write(const char* Filename, const std::shared_ptr<e3d_file_t>& File);

    void write(const char* Filename, const e3d_file_t* File);

    void write_object(std::ofstream& F, const e3d_object_t& Obj);
}; // struct e3d_rib

#endif // E3D_RIB_H_INCLUDED