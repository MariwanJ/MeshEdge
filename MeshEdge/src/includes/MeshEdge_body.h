// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_BODY_H
#define MESHEDGE_BODY_H

#include "MeshEdge.h"

namespace MeshEdge_body {
    st_t cleanup(const st_t& state);
    st_t flip(const std::string& axis, const st_t& state);
    st_t auto_smooth(const st_t& state);
}

#endif // MESHEDGE_BODY_H
