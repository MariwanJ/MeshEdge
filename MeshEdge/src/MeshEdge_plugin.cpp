// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_plugin.h"

#include "MeshEdge_shape.h"
#include "MeshEdge_we.h"

#include <filesystem>
#include <map>
#include <stdexcept>

std::map<std::string, plugin_descriptor_t>& registry() {
    static std::map<std::string, plugin_descriptor_t> plugins;
    return plugins;
}

bool is_plugin_extension(const std::filesystem::path& path) {
    const std::string extension = path.extension().string();
    return extension == ".dll" || extension == ".DLL";
}

bool MeshEdge_plugin::register_plugin(plugin_descriptor_t descriptor) {
    if (descriptor.name.empty()) throw std::invalid_argument("plugin name is empty");
    registry()[descriptor.name] = std::move(descriptor);
    return true;
}

void MeshEdge_plugin::clear_plugins() {
    registry().clear();
}

const std::map<std::string, plugin_descriptor_t>& MeshEdge_plugin::plugins() {
    return registry();
}

std::string MeshEdge_plugin::extract_module_name(const std::string& path) {
    std::filesystem::path file(path);
    std::string name = file.stem().string();
    if (name.empty()) throw std::invalid_argument("plugin path has no module name");
    return name;
}

st_t MeshEdge_plugin::init(const st_t& state) {
    const std::filesystem::path plugin_dir("plugins");
    std::error_code error;
    if (!std::filesystem::is_directory(plugin_dir, error)) return state;

    for (const std::filesystem::directory_entry& entry :
         std::filesystem::directory_iterator(plugin_dir, error)) {
        if (error) break;
        if (!entry.is_regular_file(error) || !is_plugin_extension(entry.path())) continue;
        const std::string name = extract_module_name(entry.path().filename().string());
        if (registry().count(name)) continue;

        plugin_descriptor_t descriptor;
        descriptor.name = name;
        descriptor.command = nullptr;
        registry().emplace(name, std::move(descriptor));
    }
    return state;
}

std::vector<plugin_menu_item_t> MeshEdge_plugin::menu(
    const std::string& name,
    const std::vector<plugin_menu_item_t>& base) {
    const auto found = registry().find(name);
    if (found == registry().end()) return base;

    std::vector<plugin_menu_item_t> combined = base;
    if (!combined.empty()) {
        plugin_menu_item_t separator;
        separator.label = "separator";
        combined.push_back(std::move(separator));
    }
    combined.insert(combined.end(),
                    found->second.menus.begin(),
                    found->second.menus.end());
    return combined;
}

plugin_command_result_t MeshEdge_plugin::command(const std::string& module,
                                              const std::string& command_name,
                                              bool ask,
                                              const st_t& state) {
    const auto found = registry().find(module);
    if (found == registry().end() || !found->second.command) {
        return std::monostate{};
    }
    return found->second.command(state, ask);
}

plugin_command_result_t MeshEdge_plugin::command(
    const std::pair<std::string, std::string>& command,
    bool ask,
    const st_t& state) {
    return MeshEdge_plugin::command(command.first, command.second, ask, state);
}

st_t MeshEdge_plugin::apply_command_result(const plugin_command_result_t& result,
                                        const st_t& state) {
    if (std::holds_alternative<std::monostate>(result)) return state;
    if (std::holds_alternative<st_t>(result)) return std::get<st_t>(result);

    const plugin_new_shape_t& new_shape = std::get<plugin_new_shape_t>(result);
    const we_t mesh = MeshEdge_we::build(new_shape.faces, new_shape.vertices);
    const std::string name = new_shape.prefix +
        std::to_string(state.onext);
    return MeshEdge_shape::new_shape(name, mesh, state);
}