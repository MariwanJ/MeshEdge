// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_SHAPE_H
#define MESHEDGE_SHAPE_H

#include "MeshEdge.h"

#include <string>

struct MeshEdge_shape {
    static st_t new_shape(const std::string& name, const we_t& mesh, const st_t& state);
    static st_t insert(const shape_t& shape, const std::string& suffix, const st_t& state);
    static st_t update(const shape_t& shape, const st_t& state);
    static std::string extract_base(const std::string& old_name);
};

#endif // MESHEDGE_SHAPE_H
