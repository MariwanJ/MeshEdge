// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_MATERIAL_H
#define MESHEDGE_MATERIAL_H

#include "MeshEdge.h"
#include <SDL.h>
#include <map>
#include <string>
#include <vector>
#include <memory>

using material_properties_t = std::vector<material_attribute_t>;
using material_table_t = std::map<std::string, material_t>;

namespace MeshEdge_material {
    void init(st_t& state);
    material_t make_default(const glm::vec3& color, int id = MAT_DEFAULT);
    material_table_t default_materials();
    material_t translate_mat(const material_properties_t& properties,
                             const material_t& base = material_t{});
    st_t add_materials(
        const std::vector<std::pair<std::string, material_properties_t>>& materials,
        const st_t& state);
    st_t add(const std::string& name, const material_t& material, const st_t& state);
    const material_t& get_material(const std::string& name,
                                   const material_table_t& materials);
    const material_t& get_material(int id, const material_table_t& materials);
    material_t apply_material(const std::string& name,
                              const material_table_t& materials);
    material_t apply_material(const std::vector<std::string>& names,
                              const material_table_t& materials);
    std::vector<std::pair<std::string, material_t>> used_materials(const st_t& state);
    st_t edit(const std::string& name, const st_t& state, SDL_Window* parent);
    st_t edit(const std::string& name, const material_t& edited,
              const st_t& state);
    std::set<int> used_material_ids(const st_t& state);
    std::pair<material_t, st_t> init_texture(const material_t& material,
                                             const st_t& state);
    material_texture_t load_texture(const std::string& file);
    glm::vec4 append_element(const glm::vec3& color, float opacity);
    material_table_t convert_to_materials(
        const std::vector<std::pair<std::string, material_t>>& materials);
};

template <typename T>
const T& property_value(const material_attribute_t& property) {
    const T* value = std::get_if<T>(&property.value);
    if (value == nullptr) {
        throw std::invalid_argument("material property has an incompatible value type: " +
                                    property.name);
    }
    return *value;
}

inline int next_material_id(const material_table_t& materials) {
    int next_id = 0;
    for (const auto& [name, material] : materials) {
        if (material.id >= next_id) next_id = material.id + 1;
    }
    return next_id;
}

class texture_lock_t {
public:
    explicit texture_lock_t(SDL_Surface* surface) : surface_(surface) {
        // SDL surfaces are always lockable for OpenGL
        locked_ = true;
    }

    ~texture_lock_t() {
        // No unlock needed for OpenGL surfaces
    }

    texture_lock_t(const texture_lock_t&) = delete;
    texture_lock_t& operator=(const texture_lock_t&) = delete;

    SDL_Surface* get() const { return surface_; }

private:
    SDL_Surface* surface_;
    bool locked_ = true;
};

#endif // MESHEDGE_MATERIAL_H