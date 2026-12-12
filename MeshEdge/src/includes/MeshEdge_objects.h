// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_OBJECTS_H
#define MESHEDGE_OBJECTS_H

#include "MeshEdge.h"

namespace MeshEdge_objects {
    st_t toggle_visibility(int id, const st_t& state);
    st_t show_all(const st_t& state);
    st_t hide_all(const st_t& state);
    st_t toggle_all(const st_t& state);
    st_t hide_selected(const st_t& state);
    st_t hide_unselected(const st_t& state);
}

#endif // MESHEDGE_OBJECTS_H
