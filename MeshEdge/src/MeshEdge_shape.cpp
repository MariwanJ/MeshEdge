// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_shape.h"

#include <algorithm>
#include <cctype>
#include <stdexcept>

std::string reverse(const std::string& value) {
    return std::string(value.rbegin(), value.rend());
}

std::string strip_trailing_digits(const std::string& value) {
    std::string base = value;
    while (!base.empty() && base.front() >= '0' && base.front() <= '9') {
        base.erase(base.begin());
    }
    return base;
}

std::string MeshEdge_shape::extract_base(const std::string& old_name) {
    const std::string reversed_name = reverse(old_name);
    std::string base = strip_trailing_digits(reversed_name);
    const char* suffixes[] = { "ypoc_", "tcartxe_", "pes_", "tuc_" };
    for (const char* suffix : suffixes) {
        const size_t suffix_length = std::char_traits<char>::length(suffix);
        if (base.rfind(suffix, 0) == 0) {
            base.erase(0, suffix_length);
            return reverse(base);
        }
    }
    return old_name;
}

st_t MeshEdge_shape::new_shape(const std::string& name, const we_t& mesh, const st_t& state) {
    if (state.shapes.count(state.onext) || state.hidden.count(state.onext)) {
        throw std::out_of_range("next shape id is already in use");
    }

    st_t updated = state;
    shape_t shape;
    shape.id = updated.onext;
    shape.name = name;
    shape.matrix = glm::mat4(1.0f);
    shape.sh = mesh;
    updated.shapes.emplace(shape.id, std::move(shape));
    ++updated.onext;
    return updated;
}

st_t MeshEdge_shape::insert(const shape_t& shape, const std::string& suffix, const st_t& state) {
    if (state.shapes.count(state.onext) || state.hidden.count(state.onext)) {
        throw std::out_of_range("next shape id is already in use");
    }

    st_t updated = state;
    shape_t inserted = shape;
    inserted.id = updated.onext;
    inserted.name = extract_base(shape.name) + "_" + suffix +
        std::to_string(inserted.id);
    updated.shapes.emplace(inserted.id, std::move(inserted));
    ++updated.onext;
    return updated;
}

st_t MeshEdge_shape::update(const shape_t& shape, const st_t& state) {
    st_t updated = state;
    if (!updated.shapes.count(shape.id)) {
        throw std::out_of_range("shape id does not exist");
    }
    updated.shapes.at(shape.id) = shape;
    return updated;
}