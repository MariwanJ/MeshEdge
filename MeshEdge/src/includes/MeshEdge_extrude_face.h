// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_EXTRUDE_FACE_H
#define MESHEDGE_EXTRUDE_FACE_H

#include "MeshEdge.h"

namespace MeshEdge_extrude_face {
    we_t faces(const std::set<int>& faces, const we_t& source);
    std::pair<we_t, std::set<int>> region(const std::set<int>& faces,
                                          const we_t& source);
};

#endif // MESHEDGE_EXTRUDE_FACE_H
