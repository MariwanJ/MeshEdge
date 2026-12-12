// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_FF_MESHEDGE_H
#define MESHEDGE_FF_MESHEDGE_H

#include "MeshEdge.h"
#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
#include <filesystem>

enum class term_kind_t {
    atom,
    integer,
    real,
    binary,
    tuple,
    list,
    string,
    nil
};

struct term_t {
    term_kind_t kind = term_kind_t::nil;
    std::string text;
    std::int64_t integer = 0;
    double real = 0.0;
    std::vector<std::uint8_t> bytes;
    std::vector<term_t> elements;
};


constexpr std::array<std::uint8_t, 16> MeshEdge_header{
    '#', '!', 'M', 'E', 'S', 'H', 'E', 'D', 'G', '0','.', '1',
    '\r', '\n', 0x1a, 0x04
};
constexpr std::size_t maximum_term_size = 512u * 1024u * 1024u;


namespace MeshEdge_ff_wings {

    term_t atom_term(std::string value);
    term_t integer_term(std::int64_t value);
    term_t real_term(double value);

    const term_t& tuple_element(const term_t& term, std::size_t index, std::size_t expected_size);

    std::string term_string(const term_t& term);

    std::string term_atom(const term_t& term);


    st_t import_file(const std::filesystem::path& path, const st_t& state,                     bool replace_scene);
    void export_file(const std::filesystem::path& path, const st_t& state);
    term_t read_MeshEdge_term(const std::vector<std::uint8_t>& data);
    std::vector<std::uint8_t> encode_MeshEdge_term(const term_t& term);
    std::vector<term_t> selection_property(const shape_t& shape, const st_t& state, const std::map<int, int>& vertex_indices, const std::map<int, int>& face_indices);
    term_t shape_term(const shape_t& shape, const st_t& state, const std::map<int, std::string>& material_names);
    std::vector<std::uint8_t> read_MeshEdge_data(const std::filesystem::path& path);
    void append_be_u32(std::vector<std::uint8_t>& output, std::uint32_t value);


    void export_file(const std::filesystem::path& path, const st_t& state);

}

#endif // MESHEDGE_FF_MESHEDGE_H


