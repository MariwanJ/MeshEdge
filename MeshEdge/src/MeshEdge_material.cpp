// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_material.h"
#include <SDL.h>
#include <algorithm>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

material_t MeshEdge_material::make_default(const glm::vec3& color, int id) {
    if (id < 0) throw std::invalid_argument("negative material id");

    return {
        .id = static_cast<int>(id),
        .name = "",
        .diffuse = color,
        .shininess = 50.0f,
        .opacity = 1.0f,
        .texture = std::nullopt,
    };
}

material_table_t MeshEdge_material::default_materials() {
    material_table_t mat;

    // White
    auto white_mat = make_default(glm::vec3(1.0f), 0);
    white_mat.name = "white";
    mat["white"] = white_mat;

    // Black
    auto black_mat = make_default(glm::vec3(0.0f), 1);
    black_mat.name = "black";
    mat["black"] = black_mat;

    // Red
    auto red_mat = make_default(glm::vec3(1.0f, 0.0f, 0.0f), 2);
    red_mat.name = "red";
    mat["red"] = red_mat;

    // Green
    auto green_mat = make_default(glm::vec3(0.0f, 1.0f, 0.0f), 3);
    green_mat.name = "green";
    mat["green"] = green_mat;

    // Blue
    auto blue_mat = make_default(glm::vec3(0.0f, 0.0f, 1.0f), 4);
    blue_mat.name = "blue";
    mat["blue"] = blue_mat;

    // Yellow
    auto yellow_mat = make_default(glm::vec3(1.0f, 1.0f, 0.0f), 5);
    yellow_mat.name = "yellow";
    mat["yellow"] = yellow_mat;

    return mat;
}

material_t MeshEdge_material::translate_mat(const material_properties_t& properties, const material_t& base) {
    if (properties.empty()) {
        return base;
    }

    // Start with base material and apply properties on top
    material_t result = base;

    for (const auto& prop : properties) {
        if (prop.name == "color") {
            result.diffuse = property_value<glm::vec3>(prop);
        }
        else if (prop.name == "opacity") {
            result.opacity = std::get<float>(prop.value);
        }
        else if (prop.name == "shininess") {
            result.shininess = std::get<float>(prop.value);
        }
    }

    return result;
}

st_t MeshEdge_material::add_materials(
    const std::vector<std::pair<std::string, material_properties_t>>& mat,
    const st_t& state) {
    auto new_state = state;
    for (const auto& [name, props] : mat) {
        // Get base material by name from the map
        auto it = state.mat.find(name);
        if (it == state.mat.end()) {
            throw std::invalid_argument("base material not found: " + name);
        }
        const material_t& base = it->second;
        const material_t& translated = MeshEdge_material::translate_mat(props, base);
        new_state = MeshEdge_material::add(name, translated, new_state);
    }
    return new_state;
}

st_t MeshEdge_material::add(const std::string& name, const material_t& material, const st_t& state) {
    auto new_state = state;

    // Check for duplicate name
    if (new_state.mat.find(name) != new_state.mat.end()) {
        throw std::invalid_argument("duplicate material name: " + name);
    }

    // Set the material ID based on existing mat
    int next_id = next_material_id(new_state.mat);
    auto new_mat = material;  // Make a copy to modify
    new_mat.id = next_id;
    new_mat.name = name;      // Set the name field

    new_state.mat[name] = new_mat;
    return new_state;
}

const material_t& MeshEdge_material::get_material(const std::string& name, const material_table_t& mat) {
    auto it = mat.find(name);
    if (it == mat.end()) {
        throw std::invalid_argument("material not found: " + name);
    }
    return it->second;
}

const material_t& MeshEdge_material::get_material(int id, const material_table_t& mat) {
    for (const auto& [name, mat] : mat) {
        if (mat.id == id) {
            return mat;
        }
    }
    throw std::invalid_argument("material id not found: " + std::to_string(id));
}

material_t MeshEdge_material::apply_material(const std::string& name,
                                          const material_table_t& mat) {
    auto it = mat.find(name);
    if (it == mat.end()) {
        throw std::invalid_argument("material not found: " + name);
    }
    return it->second;
}

material_t MeshEdge_material::apply_material(const std::vector<std::string>& names,
                                          const material_table_t& mat) {
    if (names.empty()) {
        // Return default material if no names provided
        return make_default(glm::vec3(1.0f));
    }

    // Erlang behavior: use the first non-empty name
    for (const auto& name : names) {
        if (!name.empty()) {
            auto it = mat.find(name);
            if (it != mat.end()) {
                return it->second;
            }
        }
    }

    throw std::invalid_argument("no valid material found for names: " +
                                std::to_string(names.size()));
}

std::vector<std::pair<std::string, material_t>> MeshEdge_material::used_materials(const st_t& state) {
    std::vector<std::pair<std::string, material_t>> result;

    // Collect all faces and their mat
    for (const auto& [face_id, face] : state.faces) {
        if (face.mat != MAT_DEFAULT) {
            const material_t& mat = MeshEdge_material::get_material(face.mat, state.mat);
            // Avoid duplicates
            bool found = false;
            for (const auto& existing : result) {
                if (existing.first == mat.name) {
                    found = true;
                    break;
                }
            }
            if (!found) {
                result.push_back({ mat.name, mat });
            }
        }
    }
    return result;
}

st_t MeshEdge_material::edit(const std::string& name, const st_t& state,
                          SDL_Window* parent) {
    const material_t& material = get_material(name, state.mat);
    std::ostringstream details;
    details << std::fixed << std::setprecision(3);
    const auto write_color = [&details](const char* label, const glm::vec3& color) {
        details << label << ": (" << color.x << ", " << color.y << ", "
            << color.z << ")\n";
        };
    write_color("Ambient", material.ambient);
    write_color("Diffuse", material.diffuse);
    write_color("Specular", material.specular);
    details << "Shininess: " << material.shininess << '\n'
        << "Opacity: " << material.opacity << '\n'
        << "Two-sided: " << (material.twosided ? "yes" : "no") << '\n';
    if (material.texture) {
        details << "Diffuse map: embedded texture (" << material.texture->width
            << " x " << material.texture->height << ")\n";
    }
    else {
        details << "Diffuse map: "
            << (material.diffuse_map.empty() ? "none" : material.diffuse_map)
            << '\n';
    }
    for (const material_attribute_t& attribute : material.attr) {
        details << attribute.name << ": ";
        std::visit([&details](const auto& value) {
            using value_t = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<value_t, glm::vec3>) {
                details << '(' << value.x << ", " << value.y << ", "
                    << value.z << ')';
            }
            else if constexpr (std::is_same_v<value_t, material_texture_t>) {
                details << "embedded texture (" << value.width << " x "
                    << value.height << ')';
            }
            else if constexpr (std::is_same_v<value_t, bool>) {
                details << (value ? "true" : "false");
            }
            else {
                details << value;
            }
                   }, attribute.value);
        details << '\n';
    }

    const std::string title = "Material: " + name;
    const std::string message = details.str();
    if (SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_INFORMATION, title.c_str(),
                                 message.c_str(), parent) != 0) {
        throw std::runtime_error(std::string("failed to display material: ") +
                                 SDL_GetError());
    }
    return state;
}

st_t MeshEdge_material::edit(const std::string& name, const material_t& edited,
                          const st_t& state) {
    auto new_state = state;

    auto it = new_state.mat.find(name);
    if (it == new_state.mat.end()) {
        throw std::invalid_argument("material not found: " + name);
    }

    it->second = edited;
    return new_state;
}

std::set<int> MeshEdge_material::used_material_ids(const st_t& state) {
    std::set<int> ids;

    // Collect all faces and their mat
    for (const auto& [face_id, face] : state.faces) {
        if (face.mat != MAT_DEFAULT) {
            const material_t& mat = MeshEdge_material::get_material(face.mat, state.mat);
            ids.insert(mat.id);
        }
    }

    return ids;
}

std::pair<material_t, st_t> MeshEdge_material::init_texture(const material_t& material,
                                                         const st_t& state) {
    if (!material.texture && !material.diffuse_map.empty()) {
        auto texture = MeshEdge_material::load_texture(material.diffuse_map);
        return { std::move(material), state };
    }
    return { material, state };
}

material_texture_t MeshEdge_material::load_texture(const std::string& file) {
    if (file.empty()) throw std::invalid_argument("texture filename cannot be empty");

    using surface_ptr = std::unique_ptr<SDL_Surface, decltype(&SDL_FreeSurface)>;
    surface_ptr source(SDL_LoadBMP(file.c_str()), SDL_FreeSurface);
    if (!source) {
        throw std::runtime_error(std::string("failed to load BMP texture: ") + SDL_GetError());
    }

    surface_ptr converted(SDL_ConvertSurfaceFormat(source.get(), SDL_PIXELFORMAT_RGB24, 0),
                          SDL_FreeSurface);
    if (!converted) {
        throw std::runtime_error(std::string("failed to convert BMP texture: ") + SDL_GetError());
    }

    material_texture_t texture;
    texture.width = converted->w;
    texture.height = converted->h;
    if (texture.width <= 0 || texture.height <= 0) {
        throw std::runtime_error("BMP texture has invalid dimensions");
    }
    const size_t width = static_cast<size_t>(texture.width);
    if (width > std::numeric_limits<size_t>::max() / 3) {
        throw std::overflow_error("BMP texture row exceeds addressable memory");
    }
    const size_t row_size = width * 3;
    if (row_size > std::numeric_limits<size_t>::max() /
        static_cast<size_t>(texture.height)) {
        throw std::overflow_error("BMP texture dimensions exceed addressable memory");
    }
    texture.rgb.resize(row_size * static_cast<size_t>(texture.height));
    const auto* pixels = static_cast<const std::uint8_t*>(converted->pixels);
    if (pixels == nullptr || static_cast<size_t>(converted->pitch) < row_size) {
        throw std::runtime_error("converted BMP texture has an invalid pixel buffer");
    }
    for (int row = 0; row < texture.height; ++row) {
        std::copy_n(pixels + static_cast<size_t>(row) * converted->pitch,
                    row_size,
                    texture.rgb.begin() + static_cast<size_t>(row) * row_size);
    }

    return texture;
}

void MeshEdge_material::init(st_t& state) {
    // Initialize default mat (matching Erlang implementation)
    material_table_t& mat = state.mat;

    // Clear existing mat if any
    mat.clear();

    // Add default mat from Erlang reference
    // White material (ID 0 in Erlang)
    auto white_mat = MeshEdge_material::make_default(glm::vec3(1.0f, 1.0f, 1.0f), 0);
    mat["white"] = white_mat;

    // Black material (ID 1 in Erlang)
    auto black_mat = MeshEdge_material::make_default(glm::vec3(0.0f, 0.0f, 0.0f), 1);
    mat["black"] = black_mat;

    // Red material (ID 2 in Erlang)
    auto red_mat = MeshEdge_material::make_default(glm::vec3(1.0f, 0.0f, 0.0f), 2);
    mat["red"] = red_mat;

    // Green material (ID 3 in Erlang)
    auto green_mat = MeshEdge_material::make_default(glm::vec3(0.0f, 1.0f, 0.0f), 3);
    mat["green"] = green_mat;

    // Blue material (ID 4 in Erlang)
    auto blue_mat = MeshEdge_material::make_default(glm::vec3(0.0f, 0.0f, 1.0f), 4);
    mat["blue"] = blue_mat;

    // Yellow material (ID 5 in Erlang)
    auto yellow_mat = MeshEdge_material::make_default(glm::vec3(1.0f, 1.0f, 0.0f), 5);
    mat["yellow"] = yellow_mat;
}