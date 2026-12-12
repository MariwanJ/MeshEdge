// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef E3D_TDS_H_INCLUDED
#define E3D_TDS_H_INCLUDED

#include "e3d.h"
#include <vector>
#include <string>
#include <memory>

namespace e3d_tds {
    void append_bytes(std::vector<uint8_t>& destination, const std::vector<uint8_t>& source);
    std::pair<std::string, glm::vec3> general(const uint8_t* Buffer, size_t Size);
    void append_u16(std::vector<uint8_t>& destination, uint16_t value);
    void append_u32(std::vector<uint8_t>& destination, uint32_t value);
    void append_float(std::vector<uint8_t>& destination, float value);
    uint32_t read_u32(const uint8_t* data);
    std::vector<glm::vec3> parse_vertices(const uint8_t* Buffer, size_t Size);
    std::vector<e3d_face_t> parse_faces(const uint8_t* Buffer, size_t Size);
    void parse_faces(const uint8_t* Buffer, size_t Size, std::vector<e3d_face_t>& Faces);
    std::shared_ptr<e3d_file_t> read(const char* Filename);
    std::pair<std::string, glm::vec3> read_float_le(const uint8_t* Buffer);
    std::pair<std::string, e3d_material_t> parse_material_block(const uint8_t* Buffer, size_t Size);
    std::pair<std::string, e3d_face_material_t> parse_face_materials(const uint8_t* Buffer, size_t Size);
    std::pair<std::string, std::vector<uint32_t>> parse_smoothing_groups(const uint8_t* Buffer, size_t Size);
    std::pair<std::string, glm::vec3> parse_string(const uint8_t* Buffer);
    std::pair<std::string, std::vector<glm::vec3>> parse_bin_vectors(const uint8_t* Buffer, size_t Size);
    std::pair<std::string, std::vector<glm::vec2>> parse_texture_coords(const uint8_t* Buffer, size_t Size);

    uint8_t* find_chunk_start(const uint8_t* Buffer, size_t Size, uint16_t ChunkType);

    void write(const char* Filename, const std::shared_ptr<e3d_file_t>& File);

    std::pair<bool, e3d_file_t*> import(const std::string& Name);

    std::pair<std::string, e3d_file_t*> import_1(const std::string& Name);

    std::pair<std::string, e3d_file_t*> import_2(const uint8_t* Buffer, size_t BufferSize, const std::string& Name);

    void parse_main(const uint8_t* Buffer, size_t Size, e3d_file_t& File);

    void parse_editor(const uint8_t* Buffer, size_t Size, e3d_file_t& File);

    void parse_object(const uint8_t* Buffer, e3d_file_t& File);

    void parse_mesh(const uint8_t* Buffer, size_t Size, e3d_mesh_t& Mesh);

    void parse_vertices(const uint8_t* Buffer, size_t Size, std::vector<glm::vec3>& Vertices);

    void parse_faces(const uint8_t* Buffer, size_t Size, std::vector<e3d_face_t>& Faces);

    std::vector<uint8_t> make_editor(const e3d_file_t& File);

    std::vector<uint8_t> make_objects(const std::vector<e3d_object_t>& Objects,
                                      const std::vector<e3d_material_t>& Materials);

    std::vector<uint8_t> make_mesh(const e3d_mesh_t& Mesh);

    std::vector<uint8_t> make_vertices(const std::vector<glm::vec3>& Vertices);

    std::vector<uint8_t> make_faces(const std::vector<e3d_face_t>& Faces,
                                    const std::vector<std::pair<int, int>>& HardEdges,
                                    const std::vector<e3d_face_material_t>& MaterialGroups = {});

    std::vector<uint8_t> make_material(const std::vector<e3d_material_t>& Materials);

    std::vector<uint8_t> make_local_coords(const glm::mat4x4& matrix);

    std::vector<uint8_t> make_face_materials(const std::vector<e3d_face_material_t>& face_materials);

    std::vector<uint8_t> make_smoothing_groups(const std::vector<uint32_t>& smoothing_groups);

    std::vector<uint8_t> make_rgb(const glm::vec3& RGB);

    std::vector<uint8_t> make_percent(float Percent);

    std::vector<uint8_t> make_chunk(uint16_t Tag, const std::vector<uint8_t>& Contents);

    std::pair<bool, std::string> export_file(const std::string& Name, const e3d_file_t* File);
};

#endif // E3D_TDS_H_INCLUDED