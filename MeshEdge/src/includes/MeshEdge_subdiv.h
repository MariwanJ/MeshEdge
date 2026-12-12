// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_SUBDIV_H
#define MESHEDGE_SUBDIV_H

#include "MeshEdge.h"

namespace MeshEdge_subdiv {
    we_t smooth(const we_t& source);
    we_t smooth(const std::set<int>& all_faces,
                const std::set<int>& faces,
                const std::set<int>& vertices,
                const std::set<int>& edges,
                const std::set<int>& hard_edges,
                const we_t& source);
}

#endif // MESHEDGE_SUBDIV_H
