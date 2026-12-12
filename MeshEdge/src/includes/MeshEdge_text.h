// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_TEXT_H
#define MESHEDGE_TEXT_H

#include "MeshEdge.h"
#include <vector>
#include <map>

struct MeshEdge_text {
    void draw(const std::vector<char>& Text);
    void Char(char C);
};
#endif //MESHEDGE_TEXT_H