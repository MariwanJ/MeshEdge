// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef WPA_H_
#define WPA_H_

#include "MeshEdge.h"
#include <functional>

void wpa_ask(const char* ask, const char* qs, std::function<void()> fun);

#endif //WPA_H_