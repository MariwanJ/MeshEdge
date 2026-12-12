// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge.h"
#include <vector>
#include <map>
#include "MeshEdge_text.h"
#include <../vendor/Glad2/include/glad/glad.h>
 // ============================================================================
 // draw - Draw text characters using fixed-width font
 // ============================================================================

void MeshEdge_text::draw(const std::vector<char>& Text) {
    for (char c : Text) {
        Char(c);
    }
}

// ============================================================================
// char - Draw a single character with its bitmap
// ============================================================================
void MeshEdge_text::Char(char C)
{
    auto bitmap = [](GLsizei width, GLsizei height,
                     GLfloat xorig, GLfloat yorig,
                     GLfloat xmove, GLfloat ymove,
                     std::initializer_list<GLubyte> data)
        {
            glBitmap(width, height, xorig, yorig, xmove, ymove,
                     data.size() ? data.begin() : nullptr);
        };

    switch (static_cast<unsigned char>(C)) {
    case ' ':       // Space
    case 0x7f:      // DEL
    case 0xa0:      // Non-breaking space
        bitmap(0, 0, 0.0f, 0.0f, 7.0f, 0.0f, {});
        break;

    case 0xff:      // Unknown character
        bitmap(6, 11, -1.0f, 2.0f, 7.0f, 0.0f,
               { 0x60, 0x90, 0x0a, 0x38, 0x28, 0x48,
                0x44, 0x84, 0x84, 0x00, 0x48 });
        break;

    case 0xfe:      // ~ (tilde)
        bitmap(6, 12, -1.0f, 2.0f, 7.0f, 0.0f,
               { 0x80, 0x80, 0xb8, 0xc4, 0x84, 0x84,
                0x84, 0xc4, 0xb8, 0x80, 0x80, 0x80 });
        break;

    case 0xfd:      // ^ (caret)
        bitmap(6, 12, -1.0f, 2.0f, 7.0f, 0.0f,
               { 0x60, 0x90, 0x0a, 0x38, 0x28, 0x48,
                0x44, 0x84, 0x84, 0x20, 0x10, 0x08 });
        break;

    case 0xfc:      // ` (backtick)
        bitmap(6, 9, -1.0f, 0.0f, 7.0f, 0.0f,
               { 0x74, 0x8c, 0x84, 0x84, 0x84, 0x84,
                0x84, 0x00, 0x48 });
        break;

    case 0xfb:      // ' (apostrophe)
        bitmap(6, 10, -1.0f, 0.0f, 7.0f, 0.0f,
               { 0x74, 0x8c, 0x84, 0x84, 0x84, 0x84,
                0x84, 0x00, 0x48, 0x30 });
        break;

    case 0xfa:      // " (double quote)
        bitmap(6, 10, -1.0f, 0.0f, 7.0f, 0.0f,
               { 0x74, 0x8c, 0x84, 0x84, 0x84, 0x84,
                0x84, 0x20, 0x10, 0x08 });
        break;

    case 0xf9:      // # (hash)
        bitmap(6, 10, -1.0f, 0.0f, 7.0f, 0.0f,
               { 0x74, 0x8c, 0x84, 0x84, 0x84, 0x84,
                0x84, 0x10, 0x20, 0x40 });
        break;

    case 0xf8:      // $ (dollar)
        bitmap(6, 11, -1.0f, 2.0f, 7.0f, 0.0f,
               { 0x80, 0x80, 0x78, 0xc4, 0xa4, 0xa4,
                0x94, 0x94, 0x78, 0x08, 0x04 });
        break;

    case 0xf7:      // % (percent)
        bitmap(6, 5, 0.0f, 0.0f, 7.0f, 0.0f,
               { 0x30, 0x00, 0xfc, 0x00, 0x30 });
        break;

        // Continue the remaining cases using the same pattern.
    default:
        bitmap(6, 9, -1.0f, 0.0f, 7.0f, 0.0f, {});
        break;
    }
}