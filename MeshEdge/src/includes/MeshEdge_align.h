// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_ALIGN_H
#define MESHEDGE_ALIGN_H

#include "MeshEdge.h"

namespace MeshEdge_align {
    st_t align(const std::string& axis, const st_t& state);
    st_t center(const std::string& axis, const st_t& state);
    st_t copy_bb(const st_t& state);
    st_t scale_to_bb(const std::string& axis, const st_t& state);
    st_t scale_to_bb_prop(const std::string& axis, const st_t& state);
    st_t move_to_bb(const std::string& axis, const st_t& state);
}

#endif // MESHEDGE_ALIGN_H
