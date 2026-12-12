// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_PLUGIN_H
#define MESHEDGE_PLUGIN_H

#include "MeshEdge.h"

#include <functional>
#include <map>
#include <string>
#include <variant>
#include <vector>

struct plugin_menu_item_t {
    std::string label;
    std::string command;
    std::string module;
    bool ask = false;
};

struct plugin_new_shape_t {
    std::string prefix;
    faces_t faces;
    std::vector<glm::vec3> vertices;
};

using plugin_command_result_t =
std::variant<std::monostate, st_t, plugin_new_shape_t>;

using plugin_command_t =
std::function<plugin_command_result_t(const st_t&, bool)>;

struct plugin_descriptor_t {
    std::string name;
    std::vector<plugin_menu_item_t> menus;
    plugin_command_t command;
};

namespace MeshEdge_plugin {
    static st_t init(const st_t& state);
    static std::vector<plugin_menu_item_t> menu(const std::string& name,
                                                const std::vector<plugin_menu_item_t>& base);
    static plugin_command_result_t command(const std::string& module,
                                           const std::string& command_name,
                                           bool ask,
                                           const st_t& state);
    static plugin_command_result_t command(const std::pair<std::string, std::string>& command,
                                           bool ask,
                                           const st_t& state);

    static bool register_plugin(plugin_descriptor_t descriptor);
    static void clear_plugins();
    static const std::map<std::string, plugin_descriptor_t>& plugins();
    static std::string extract_module_name(const std::string& path);

    static st_t apply_command_result(const plugin_command_result_t& result,
                                     const st_t& state);
};

#endif // MESHEDGE_PLUGIN_H
