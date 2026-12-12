// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "e3d.h"
#include "e3d_tds.h"
#include <fstream>
#include <sstream>
#include <vector>
#include <string>
#include <algorithm>
#include <map>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include "e3d_mesh.h"

namespace {
    struct tds_chunk_t {
        uint16_t id;
        const uint8_t* payload;
        size_t payload_size;
        size_t total_size;
    };

    uint16_t read_u16_le(const uint8_t* data) {
        return static_cast<uint16_t>(data[0])
            | (static_cast<uint16_t>(data[1]) << 8);
    }

    float read_f32_le(const uint8_t* data) {
        uint32_t bits = e3d_tds::read_u32(data);
        float value{};
        std::memcpy(&value, &bits, sizeof(value));
        return value;
    }

    bool next_chunk(const uint8_t* buffer, size_t size, size_t& offset, tds_chunk_t& chunk) {
        if (offset == size) {
            return false;
        }
        if (!buffer || size - offset < 6) {
            throw std::runtime_error("truncated 3DS chunk header");
        }

        const uint32_t chunk_size = e3d_tds::read_u32(buffer + offset + 2);
        if (chunk_size < 6 || chunk_size > size - offset) {
            throw std::runtime_error("invalid 3DS chunk size");
        }
        chunk.id = read_u16_le(buffer + offset);
        chunk.payload = buffer + offset + 6;
        chunk.payload_size = chunk_size - 6;
        chunk.total_size = chunk_size;
        offset += chunk_size;
        return true;
    }

    void destroy_file(e3d_file_t* file) {
        if (!file) {
            return;
        }
        for (e3d_object_t& object : file->objs) {
            delete object.obj;
            object.obj = nullptr;
        }
        delete file;
    }

    std::pair<std::string, size_t> read_cstring(const uint8_t* buffer, size_t size) {
        size_t length = 0;
        while (length < size && buffer[length] != 0) {
            ++length;
        }
        if (length == size) {
            throw std::runtime_error("unterminated 3DS string");
        }
        return { std::string(reinterpret_cast<const char*>(buffer), length), length + 1 };
    }

    glm::vec3 parse_color(const uint8_t* buffer, size_t size) {
        size_t offset = 0;
        tds_chunk_t chunk{};
        if (!next_chunk(buffer, size, offset, chunk)) {
            throw std::runtime_error("missing 3DS material color value");
        }
        if (chunk.id == 0x0010 && chunk.payload_size >= 12) {
            return glm::vec3(read_f32_le(chunk.payload),
                             read_f32_le(chunk.payload + 4),
                             read_f32_le(chunk.payload + 8));
        }
        if (chunk.id == 0x0011 && chunk.payload_size >= 3) {
            constexpr float scale = 1.0f / 255.0f;
            return glm::vec3(chunk.payload[0] * scale,
                             chunk.payload[1] * scale,
                             chunk.payload[2] * scale);
        }
        throw std::runtime_error("invalid 3DS material color value");
    }

    float parse_percent(const uint8_t* buffer, size_t size) {
        size_t offset = 0;
        tds_chunk_t chunk{};
        if (!next_chunk(buffer, size, offset, chunk) || chunk.id != 0x0030 ||
            chunk.payload_size < 2) {
            throw std::runtime_error("invalid 3DS material percentage");
        }
        return static_cast<float>(read_u16_le(chunk.payload)) / 100.0f;
    }

    std::vector<uint32_t> smoothing_values(const uint8_t* data, size_t size, size_t face_count) {
        if (size != face_count * sizeof(uint32_t)) {
            throw std::runtime_error("3DS smoothing-group count does not match face count");
        }
        std::vector<uint32_t> values;
        values.reserve(face_count);
        for (size_t i = 0; i < face_count; ++i) {
            values.push_back(e3d_tds::read_u32(data + i * sizeof(uint32_t)));
        }
        return values;
    }

    std::vector<std::pair<int, int>> hard_edges_from_smoothing(
        const std::vector<e3d_face_t>& faces, const std::vector<uint32_t>& groups) {
        if (groups.size() != faces.size()) {
            throw std::runtime_error("3DS smoothing-group count does not match face count");
        }

        std::map<std::pair<int, int>, uint32_t> shared_masks;
        std::map<std::pair<int, int>, size_t> edge_counts;
        for (size_t face_index = 0; face_index < faces.size(); ++face_index) {
            const auto& vertices = faces[face_index].vs;
            if (vertices.size() != 3) {
                continue;
            }
            for (size_t edge_index = 0; edge_index < 3; ++edge_index) {
                int a = vertices[edge_index];
                int b = vertices[(edge_index + 1) % 3];
                if (a > b) {
                    std::swap(a, b);
                }
                const auto edge = std::make_pair(a, b);
                auto found = shared_masks.find(edge);
                if (found == shared_masks.end()) {
                    shared_masks.emplace(edge, groups[face_index]);
                }
                else {
                    found->second &= groups[face_index];
                }
                ++edge_counts[edge];
            }
        }

        std::vector<std::pair<int, int>> hard_edges;
        for (const auto& entry : edge_counts) {
            const auto mask = shared_masks.at(entry.first);
            if (mask == 0) {
                hard_edges.push_back(entry.first);
            }
        }
        return hard_edges;
    }
}

// Helper functions for byte manipulation
void e3d_tds::append_bytes(std::vector<uint8_t>& destination, const std::vector<uint8_t>& source) {
    destination.insert(destination.end(), source.begin(), source.end());
}

void e3d_tds::append_u16(std::vector<uint8_t>& destination, uint16_t value) {
    destination.push_back(static_cast<uint8_t>(value & 0xFF));
    destination.push_back(static_cast<uint8_t>(value >> 8));
}

void e3d_tds::append_u32(std::vector<uint8_t>& destination, uint32_t value) {
    for (unsigned int shift = 0; shift < 32; shift += 8) {
        destination.push_back(static_cast<uint8_t>((value >> shift) & 0xFF));
    }
}

void e3d_tds::append_float(std::vector<uint8_t>& destination, float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    append_u32(destination, bits);
}

uint32_t e3d_tds::read_u32(const uint8_t* data) {
    return static_cast<uint32_t>(data[0])
        | (static_cast<uint32_t>(data[1]) << 8)
        | (static_cast<uint32_t>(data[2]) << 16)
        | (static_cast<uint32_t>(data[3]) << 24);
}

std::vector<glm::vec3> e3d_tds::parse_vertices(const uint8_t* Buffer, size_t Size) {
    std::vector<glm::vec3> vertices;
    if (!Buffer || Size % (3 * sizeof(float)) != 0) {
        return vertices;
    }

    for (size_t offset = 0; offset < Size; offset += 3 * sizeof(float)) {
        glm::vec3 vertex{};
        std::memcpy(&vertex.x, Buffer + offset, sizeof(float));
        std::memcpy(&vertex.y, Buffer + offset + sizeof(float), sizeof(float));
        std::memcpy(&vertex.z, Buffer + offset + 2 * sizeof(float), sizeof(float));
        vertices.push_back(vertex);
    }
    return vertices;
}

std::vector<e3d_face_t> e3d_tds::parse_faces(const uint8_t* Buffer, size_t Size) {
    std::vector<e3d_face_t> faces;
    if (!Buffer || Size % 8 != 0) {
        return faces;
    }

    for (size_t offset = 0; offset < Size; offset += 8) {
        e3d_face_t face{};
        face.vis = static_cast<int>(Buffer[offset + 6])
            | (static_cast<int>(Buffer[offset + 7]) << 8);
        face.vis &= 7;
        for (size_t vertex = 0; vertex < 3; ++vertex) {
            const size_t index_offset = offset + vertex * 2;
            face.vs.push_back(static_cast<int>(Buffer[index_offset])
                              | (static_cast<int>(Buffer[index_offset + 1]) << 8));
        }
        faces.push_back(face);
    }
    return faces;
}

void e3d_tds::parse_faces(const uint8_t* Buffer, size_t Size,
                          std::vector<e3d_face_t>& Faces) {
    Faces = parse_faces(Buffer, Size);
}

std::vector<uint8_t> e3d_tds::make_rgb(const glm::vec3& RGB) {
    std::vector<uint8_t> contents;
    append_float(contents, RGB.r);
    append_float(contents, RGB.g);
    append_float(contents, RGB.b);
    return make_chunk(0x0010, contents);
}

std::vector<uint8_t> e3d_tds::make_percent(float Percent) {
    const float clamped = std::clamp(Percent, 0.0f, 1.0f);
    std::vector<uint8_t> contents;
    append_u16(contents, static_cast<uint16_t>(clamped * 100.0f));
    return make_chunk(0x0030, contents);
}

std::vector<uint8_t> e3d_tds::make_chunk(uint16_t Tag, const std::vector<uint8_t>& Contents) {
    if (Contents.size() > std::numeric_limits<uint32_t>::max() - 6) {
        throw std::length_error("3DS chunk exceeds the format size limit");
    }
    const auto size = static_cast<uint32_t>(Contents.size()) + 6;
    std::vector<uint8_t> result;
    append_u16(result, Tag);
    append_u32(result, size);
    append_bytes(result, Contents);
    return result;
}

std::pair<std::string, glm::vec3> e3d_tds::read_float_le(const uint8_t* Buffer) {
    auto bits = static_cast<uint32_t>(Buffer[0])
        | (static_cast<uint32_t>(Buffer[1]) << 8)
        | (static_cast<uint32_t>(Buffer[2]) << 16)
        | (static_cast<uint32_t>(Buffer[3]) << 24);
    float value{};
    std::memcpy(&value, &bits, sizeof(float));
    return { "success", glm::vec3{ value, 0.0f, 0.0f } };
}

std::pair<std::string, e3d_material_t> e3d_tds::parse_material_block(const uint8_t* Buffer, size_t Size) {
    if (!Buffer || Size < 6) {
        return { "error",{} };
    }

    const uint16_t chunk_id = read_u16_le(Buffer);
    const uint32_t chunk_size = read_u32(Buffer + 2);
    if (chunk_id != 0xAFFF || chunk_size < 6 || chunk_size > Size) {
        return { "error",{} };
    }

    e3d_material_t material{};
    material.ambient = glm::vec3(0.0f);
    material.diffuse = glm::vec3(0.0f);
    material.specular = glm::vec3(0.0f);
    material.shininess = 0.0f;
    material.opacity = 1.0f;
    material.twosided = false;

    size_t offset = 0;
    tds_chunk_t property{};
    const uint8_t* payload = Buffer + 6;
    const size_t payload_size = chunk_size - 6;
    while (next_chunk(payload, payload_size, offset, property)) {
        switch (property.id) {
        case 0xA000: {
            const auto name = read_cstring(property.payload, property.payload_size);
            material.name = name.first;
            break;
        }
        case 0xA010:
            material.ambient = parse_color(property.payload, property.payload_size);
            break;
        case 0xA020:
            material.diffuse = parse_color(property.payload, property.payload_size);
            break;
        case 0xA030:
            material.specular = parse_color(property.payload, property.payload_size);
            break;
        case 0xA040:
            material.shininess = parse_percent(property.payload, property.payload_size);
            break;
        case 0xA050:
            material.opacity = 1.0f - parse_percent(property.payload, property.payload_size);
            break;
        case 0xA081:
            material.twosided = true;
            break;
        default:
            break;
        }
    }
    return { "success",std::move(material) };
}

std::pair<std::string, e3d_face_material_t> e3d_tds::parse_face_materials(const uint8_t* Buffer, size_t Size) {
    if (!Buffer || Size < 6) {
        return { "error",{} };
    }

    const uint16_t chunk_type = read_u16_le(Buffer);
    const uint32_t chunk_size = read_u32(Buffer + 2);
    if (chunk_type != 0x4130 || chunk_size < 6 || chunk_size > Size) {
        return { "error",{} };
    }

    e3d_face_material_t group;
    const auto name = read_cstring(Buffer + 6, chunk_size - 6);
    group.name = name.first;
    size_t offset = 6 + name.second;
    if (chunk_size - offset < 2) {
        return { "error",{} };
    }
    const uint16_t count = read_u16_le(Buffer + offset);
    offset += 2;
    if (static_cast<size_t>(count) > (chunk_size - offset) / 2 ||
        offset + static_cast<size_t>(count) * 2 != chunk_size) {
        return { "error",{} };
    }
    group.faces.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
        group.faces.push_back(read_u16_le(Buffer + offset + static_cast<size_t>(i) * 2));
    }
    return { "success",std::move(group) };
}

std::pair<std::string, std::vector<uint32_t>> e3d_tds::parse_smoothing_groups(const uint8_t* Buffer, size_t Size) {
    if (!Buffer || Size < 6) {
        return { "error",{} };
    }

    const uint16_t chunk_type = read_u16_le(Buffer);
    const uint32_t chunk_size = read_u32(Buffer + 2);
    if (chunk_type != 0x4150 || chunk_size < 6 || chunk_size > Size ||
        (chunk_size - 6) % sizeof(uint32_t) != 0) {
        return { "error",{} };
    }

    std::vector<uint32_t> smoothing_groups;
    smoothing_groups.reserve((chunk_size - 6) / sizeof(uint32_t));
    for (size_t offset = 6; offset < chunk_size; offset += sizeof(uint32_t)) {
        smoothing_groups.push_back(read_u32(Buffer + offset));
    }
    return { "success", smoothing_groups };
}

std::pair<std::string, glm::vec3> e3d_tds::parse_string(const uint8_t* Buffer) {
    std::string str;
    while (Buffer[0] != 0 && Buffer[0] != -1) {
        str += static_cast<char>(Buffer[0]);
        ++Buffer;
    }
    return { "success", glm::vec3{ static_cast<float>(str.length()), 0.0f, 0.0f } };
}

std::pair<std::string, std::vector<glm::vec3>> e3d_tds::parse_bin_vectors(const uint8_t* Buffer, size_t Size) {
    std::vector<glm::vec3> vectors;
    if (!Buffer || Size % 12 != 0) {
        return { "error", vectors };
    }

    for (size_t offset = 0; offset < Size; offset += 12) {
        glm::vec3 vertex{};
        std::memcpy(&vertex.x, Buffer + offset, sizeof(float));
        std::memcpy(&vertex.y, Buffer + offset + sizeof(float), sizeof(float));
        std::memcpy(&vertex.z, Buffer + offset + 2 * sizeof(float), sizeof(float));
        vectors.push_back(vertex);
    }
    return { "success", vectors };
}

std::pair<std::string, std::vector<glm::vec2>> e3d_tds::parse_texture_coords(const uint8_t* Buffer, size_t Size) {
    std::vector<glm::vec2> tex_coords;
    if (!Buffer || Size < 2) {
        return { "error", tex_coords };
    }

    const uint16_t count = read_u16_le(Buffer);
    if (static_cast<size_t>(count) > (Size - 2) / 8 ||
        2 + static_cast<size_t>(count) * 8 != Size) {
        return { "error",{} };
    }
    tex_coords.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
        const size_t offset = 2 + static_cast<size_t>(i) * 8;
        tex_coords.emplace_back(read_f32_le(Buffer + offset),
                                read_f32_le(Buffer + offset + 4));
    }

    return { "success", tex_coords };
}

uint8_t* e3d_tds::find_chunk_start(const uint8_t* Buffer, size_t Size, uint16_t ChunkType) {
    if (!Buffer) {
        return nullptr;
    }
    size_t offset = 0;
    tds_chunk_t chunk{};
    while (offset < Size) {
        const size_t chunk_start = offset;
        if (!next_chunk(Buffer, Size, offset, chunk)) {
            break;
        }
        if (chunk.id == ChunkType) {
            return const_cast<uint8_t*>(Buffer + chunk_start);
        }
    }
    return nullptr;
}

// Import functions
std::pair<bool, e3d_file_t*> e3d_tds::import(const std::string& Name) {
    if (Name.empty()) {
        return { false, nullptr };
    }

    auto result = import_1(Name);
    if (result.first != "success") {
        return { false, nullptr };
    }
    return { true, result.second };
}

std::pair<std::string, e3d_file_t*> e3d_tds::import_1(const std::string& Name) {
    std::ifstream F(Name, std::ios::binary);

    if (!F.is_open()) return { "error", nullptr };

    auto Buffer = std::vector<char>(std::istreambuf_iterator<char>(F),
                                    std::istreambuf_iterator<char>());

    F.close();

    return import_2(reinterpret_cast<const uint8_t*>(Buffer.data()), static_cast<size_t>(Buffer.size()), Name);
}

std::pair<std::string, e3d_file_t*> e3d_tds::import_2(const uint8_t* Buffer, size_t BufferSize, const std::string& Name) {
    if (!Buffer || BufferSize < 6 || read_u16_le(Buffer) != 0x4D4D) {
        return std::make_pair<std::string, e3d_file_t*>("error", nullptr);
    }

    auto chunk_size = read_u32(Buffer + 2);
    if (chunk_size < 6 || chunk_size > BufferSize) {
        return std::make_pair<std::string, e3d_file_t*>("error", nullptr);
    }

    std::unique_ptr<e3d_file_t, decltype(&destroy_file)> file(
        new e3d_file_t{}, destroy_file);
    try {
        parse_main(Buffer + 6, chunk_size - 6, *file);
    }
    catch (const std::exception&) {
        return { "error", nullptr };
    }
    (void)Name;
    return { "success", file.release() };
}

void e3d_tds::parse_main(const uint8_t* Buffer, size_t Size, e3d_file_t& File) {
    size_t offset = 0;
    tds_chunk_t chunk{};
    while (next_chunk(Buffer, Size, offset, chunk)) {
        if (chunk.id == 0x3D3D) {
            parse_editor(chunk.payload, chunk.payload_size, File);
        }
    }
}

void e3d_tds::parse_editor(const uint8_t* Buffer, size_t Size, e3d_file_t& File) {
    size_t offset = 0;
    tds_chunk_t chunk{};
    while (next_chunk(Buffer, Size, offset, chunk)) {
        const uint8_t* chunk_start = Buffer + offset - chunk.total_size;
        if (chunk.id == 0x4000) {
            parse_object(chunk_start, File);
        }
        else if (chunk.id == 0xAFFF) {
            auto result = parse_material_block(chunk_start, chunk.total_size);
            if (result.first != "success") {
                throw std::runtime_error("invalid 3DS material block");
            }
            File.mat.push_back(std::move(result.second));
        }
    }

    for (auto& object : File.objs) {
        if (!object.obj) {
            continue;
        }
        for (const auto& group : object.obj->face_materials) {
            const auto material = std::find_if(File.mat.begin(), File.mat.end(),
                                               [&group](const e3d_material_t& candidate) {
                                                   return candidate.name == group.name;
                                               });
            if (material == File.mat.end()) {
                continue;
            }
            const int material_index = static_cast<int>(std::distance(File.mat.begin(), material));
            for (uint16_t face_index : group.faces) {
                if (face_index < object.obj->fs.size()) {
                    auto& face_materials = object.obj->fs[face_index].mat;
                    if (std::find(face_materials.begin(), face_materials.end(), material_index)
                        == face_materials.end()) {
                        face_materials.push_back(material_index);
                    }
                }
            }
        }
    }
}

void e3d_tds::parse_object(const uint8_t* Buffer, e3d_file_t& File) {
    if (!Buffer) {
        throw std::runtime_error("null 3DS object chunk");
    }
    const uint32_t chunk_size = read_u32(Buffer + 2);
    if (read_u16_le(Buffer) != 0x4000 || chunk_size < 7) {
        throw std::runtime_error("invalid 3DS object chunk");
    }

    const auto name = read_cstring(Buffer + 6, chunk_size - 6);
    e3d_object_t object{};
    object.name = name.first;
    object.obj = new e3d_mesh_t();
    object.obj->name = name.first;

    const uint8_t* payload = Buffer + 6 + name.second;
    const size_t payload_size = chunk_size - 6 - name.second;
    size_t offset = 0;
    tds_chunk_t chunk{};
    try {
        while (next_chunk(payload, payload_size, offset, chunk)) {
            if (chunk.id == 0x4100) {
                parse_mesh(chunk.payload, chunk.payload_size, *object.obj);
            }
        }
    }
    catch (...) {
        delete object.obj;
        throw;
    }
    File.objs.push_back(std::move(object));
}

void e3d_tds::parse_mesh(const uint8_t* Buffer, size_t Size, e3d_mesh_t& Mesh) {
    size_t offset = 0;
    tds_chunk_t chunk{};
    while (next_chunk(Buffer, Size, offset, chunk)) {
        switch (chunk.id) {
        case 0x4110: {
            if (chunk.payload_size < 2) {
                throw std::runtime_error("truncated 3DS vertex list");
            }
            const uint16_t count = read_u16_le(chunk.payload);
            const size_t vertex_bytes = static_cast<size_t>(count) * 12;
            if (chunk.payload_size != 2 + vertex_bytes) {
                throw std::runtime_error("invalid 3DS vertex list size");
            }
            Mesh.vs = parse_vertices(chunk.payload + 2, vertex_bytes);
            break;
        }
        case 0x4120: {
            if (chunk.payload_size < 2) {
                throw std::runtime_error("truncated 3DS face list");
            }
            const uint16_t count = read_u16_le(chunk.payload);
            const size_t face_bytes = static_cast<size_t>(count) * 8;
            if (chunk.payload_size < 2 + face_bytes) {
                throw std::runtime_error("invalid 3DS face list size");
            }
            parse_faces(chunk.payload + 2, face_bytes, Mesh.fs);
            for (size_t i = 0; i < Mesh.fs.size(); ++i) {
                Mesh.fs[i].face = static_cast<int>(i);
            }

            const uint8_t* descriptions = chunk.payload + 2 + face_bytes;
            const size_t descriptions_size = chunk.payload_size - 2 - face_bytes;
            size_t description_offset = 0;
            tds_chunk_t description{};
            std::vector<uint32_t> smoothing_groups;
            while (next_chunk(descriptions, descriptions_size, description_offset, description)) {
                const uint8_t* description_start =
                    descriptions + description_offset - description.total_size;
                if (description.id == 0x4130) {
                    auto group = parse_face_materials(description_start, description.total_size);
                    if (group.first != "success") {
                        throw std::runtime_error("invalid 3DS face material group");
                    }
                    for (uint16_t face_index : group.second.faces) {
                        if (face_index >= Mesh.fs.size()) {
                            throw std::runtime_error("3DS material references an invalid face");
                        }
                    }
                    Mesh.face_materials.push_back(std::move(group.second));
                }
                else if (description.id == 0x4150) {
                    auto groups = parse_smoothing_groups(description_start, description.total_size);
                    if (groups.first != "success") {
                        throw std::runtime_error("invalid 3DS smoothing groups");
                    }
                    smoothing_groups = std::move(groups.second);
                }
            }
            if (!smoothing_groups.empty()) {
                Mesh.he = hard_edges_from_smoothing(Mesh.fs, smoothing_groups);
            }
            break;
        }
        case 0x4140: {
            auto coordinates = parse_texture_coords(chunk.payload, chunk.payload_size);
            if (coordinates.first != "success") {
                throw std::runtime_error("invalid 3DS texture coordinates");
            }
            Mesh.tx = std::move(coordinates.second);
            break;
        }
        case 0x4160:
            if (chunk.payload_size != 48) {
                throw std::runtime_error("invalid 3DS local coordinate system");
            }
            else {
                const glm::vec3 origin(read_f32_le(chunk.payload + 36),
                                       read_f32_le(chunk.payload + 40),
                                       read_f32_le(chunk.payload + 44));
                Mesh.matrix = glm::mat4x4(1.0f);
                Mesh.matrix[3] = glm::vec4(origin, 1.0f);
            }
            break;
        default:
            break;
        }
    }

    for (const e3d_face_t& face : Mesh.fs) {
        for (int vertex : face.vs) {
            if (vertex < 0 || static_cast<size_t>(vertex) >= Mesh.vs.size()) {
                throw std::runtime_error("3DS face references an invalid vertex");
            }
        }
    }
}

// Export functions
std::pair<bool, std::string> e3d_tds::export_file(const std::string& Name, const e3d_file_t* File) {
    if (!File) {
        return { false, "null 3DS file" };
    }
    if (Name.empty()) {
        return { false, "empty filename" };
    }

    std::vector<uint8_t> version;
    append_u32(version, 3);
    auto contents = make_chunk(0x0002, version);
    append_bytes(contents, make_editor(*File));
    const auto output = make_chunk(0x4D4D, contents);

    std::ofstream file(Name, std::ios::binary);
    if (!file.is_open()) {
        return { false, "file open error" };
    }
    file.write(reinterpret_cast<const char*>(output.data()),
               static_cast<std::streamsize>(output.size()));
    if (!file) {
        return { false, "file write error" };
    }
    return { true, "success" };
}

std::vector<uint8_t> e3d_tds::make_editor(const e3d_file_t& File) {
    std::vector<uint8_t> version;
    append_u32(version, 3);
    auto contents = make_chunk(0x3D3E, version);

    std::vector<uint8_t> unit;
    append_float(unit, 1.0f);
    append_bytes(contents, make_chunk(0x0100, unit));
    append_bytes(contents, make_material(File.mat));
    append_bytes(contents, make_objects(File.objs, File.mat));

    return make_chunk(0x3D3D, contents);
}

std::vector<uint8_t> e3d_tds::make_objects(const std::vector<e3d_object_t>& Objects,
                                           const std::vector<e3d_material_t>& Materials) {
    std::vector<uint8_t> result;
    for (const auto& object : Objects) {
        if (!object.obj) {
            continue;
        }

        e3d_mesh_t mesh = *object.obj;
        if (mesh.type == "poly") {
            mesh.fs = e3d_mesh::triangulate(&mesh);
        }
        std::map<int, std::vector<uint16_t>> grouped_faces;
        for (size_t face_index = 0; face_index < mesh.fs.size(); ++face_index) {
            for (int material_index : mesh.fs[face_index].mat) {
                if (material_index >= 0 &&
                    static_cast<size_t>(material_index) < Materials.size() &&
                    face_index <= std::numeric_limits<uint16_t>::max()) {
                    grouped_faces[material_index].push_back(static_cast<uint16_t>(face_index));
                }
            }
        }
        if (!grouped_faces.empty() && mesh.face_materials.empty()) {
            // Only rebuild face materials from per-face assignments if none were imported
            for (const auto& [material_index, faces] : grouped_faces) {
                mesh.face_materials.push_back({ Materials[material_index].name, faces });
            }
        }
        std::vector<uint8_t> contents;
        const std::string name = object.name.substr(0, 10);
        contents.insert(contents.end(), name.begin(), name.end());
        contents.push_back(0);
        append_bytes(contents, make_mesh(mesh));
        append_bytes(result, make_chunk(0x4000, contents));
    }
    return result;
}

std::vector<uint8_t> e3d_tds::make_mesh(const e3d_mesh_t& Mesh) {
    auto contents = make_local_coords(Mesh.matrix);
    append_bytes(contents, make_vertices(Mesh.vs));
    append_bytes(contents, make_faces(Mesh.fs, Mesh.he, Mesh.face_materials));
    return make_chunk(0x4100, contents);
}

std::vector<uint8_t> e3d_tds::make_vertices(const std::vector<glm::vec3>& Vertices) {
    if (Vertices.size() > std::numeric_limits<uint16_t>::max()) {
        throw std::length_error("3DS files support at most 65535 vertices per mesh");
    }

    std::vector<uint8_t> contents;
    append_u16(contents, static_cast<uint16_t>(Vertices.size()));
    for (const glm::vec3& vertex : Vertices) {
        append_float(contents, static_cast<float>(vertex.x));
        append_float(contents, static_cast<float>(vertex.y));
        append_float(contents, static_cast<float>(vertex.z));
    }
    return make_chunk(0x4110, contents);
}

std::vector<uint8_t> e3d_tds::make_faces(
    const std::vector<e3d_face_t>& Faces,
    const std::vector<std::pair<int, int>>& HardEdges,
    const std::vector<e3d_face_material_t>& MaterialGroups) {
    if (Faces.size() > std::numeric_limits<uint16_t>::max()) {
        throw std::length_error("3DS files support at most 65535 faces per mesh");
    }
    // Build face data chunk
    std::vector<uint8_t> face_contents;
    append_u16(face_contents, static_cast<uint16_t>(Faces.size()));
    for (const auto& Face : Faces) {
        if (Face.vs.size() != 3) {
            throw std::invalid_argument("3DS export requires triangulated faces");
        }
        for (int vertex : Face.vs) {
            if (vertex < 0 || vertex > std::numeric_limits<uint16_t>::max()) {
                throw std::out_of_range("3DS face vertex index is out of range");
            }
            append_u16(face_contents, static_cast<uint16_t>(vertex));
        }
        append_u16(face_contents, static_cast<uint16_t>(Face.vis) & 7);
    }

    std::vector<uint32_t> smoothing_groups(Faces.size(), 1);
    append_bytes(face_contents, make_face_materials(MaterialGroups));
    append_bytes(face_contents, make_smoothing_groups(smoothing_groups));
    (void)HardEdges;
    return make_chunk(0x4120, face_contents);
}

std::vector<uint8_t> e3d_tds::make_material(const std::vector<e3d_material_t>& Materials) {
    std::vector<uint8_t> result;
    for (const auto& Mat : Materials) {
        std::vector<uint8_t> contents;
        const std::string name = Mat.name.empty() ? "Material" : Mat.name;
        std::vector<uint8_t> name_contents(name.begin(), name.end());
        name_contents.push_back(0);
        e3d_tds::append_bytes(contents, make_chunk(0xA000, name_contents));
        e3d_tds::append_bytes(contents, make_chunk(0xA010, make_rgb(Mat.ambient)));
        e3d_tds::append_bytes(contents, make_chunk(0xA020, make_rgb(Mat.diffuse)));
        e3d_tds::append_bytes(contents, make_chunk(0xA030, make_rgb(Mat.specular)));
        e3d_tds::append_bytes(contents, make_chunk(0xA040, make_percent(Mat.shininess)));
        e3d_tds::append_bytes(contents, make_chunk(0xA050,
                                                   make_percent(1.0f - std::clamp(Mat.opacity, 0.0f, 1.0f))));
        if (Mat.twosided) {
            e3d_tds::append_bytes(contents, make_chunk(0xA081, {}));
        }
        e3d_tds::append_bytes(result, make_chunk(0xAFFF, contents));
    }
    return result;
}

std::vector<uint8_t> e3d_tds::make_face_materials(
    const std::vector<e3d_face_material_t>& face_materials) {
    std::vector<uint8_t> result;
    for (const auto& group : face_materials) {
        if (group.faces.size() > std::numeric_limits<uint16_t>::max()) {
            throw std::length_error("3DS material group exceeds the format limit");
        }
        std::vector<uint8_t> contents(group.name.begin(), group.name.end());
        contents.push_back(0);
        append_u16(contents, static_cast<uint16_t>(group.faces.size()));
        for (uint16_t face : group.faces) {
            append_u16(contents, face);
        }
        append_bytes(result, make_chunk(0x4130, contents));
    }
    return result;
}

std::vector<uint8_t> e3d_tds::make_smoothing_groups(const std::vector<uint32_t>& smoothing_groups) {
    std::vector<uint8_t> contents;
    for (uint32_t sg_idx : smoothing_groups) {
        append_u32(contents, sg_idx);
    }
    return make_chunk(0x4150, contents);
}

std::vector<uint8_t> e3d_tds::make_local_coords(const glm::mat4x4& matrix) {
    std::vector<uint8_t> contents;
    for (const glm::vec3& axis : { glm::vec3(1, 0, 0), glm::vec3(0, 1, 0),
                                   glm::vec3(0, 0, 1), glm::vec3(matrix[3]) }) {
        append_float(contents, axis.x);
        append_float(contents, axis.y);
        append_float(contents, axis.z);
    }
    return make_chunk(0x4160, contents);
}

void e3d_tds::write(const char* Filename, const std::shared_ptr<e3d_file_t>& File) {
    if (!File) {
        throw std::invalid_argument("null 3DS file");
    }
    if (Filename == nullptr || Filename[0] == '\0') {
        throw std::invalid_argument("empty filename");
    }

    std::vector<uint8_t> version;
    append_u32(version, 3);
    auto contents = make_chunk(0x0002, version);
    append_bytes(contents, make_editor(*File));
    const auto output = make_chunk(0x4D4D, contents);

    std::ofstream file(Filename, std::ios::binary);
    if (!file.is_open()) {
        throw std::runtime_error("file open error");
    }
    file.write(reinterpret_cast<const char*>(output.data()),
               static_cast<std::streamsize>(output.size()));
    if (!file) {
        throw std::runtime_error("file write error");
    }
}

std::shared_ptr<e3d_file_t> e3d_tds::read(const char* Filename) {
    try {
        auto result = import_1(Filename);
        if (result.first == "success") {
            return std::shared_ptr<e3d_file_t>(result.second, destroy_file);
        }
        return nullptr;
    }
    catch (...) {
        return nullptr;
    }
}