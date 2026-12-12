// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_MENU_H
#define MESHEDGE_MENU_H

#include "MeshEdge.h"
#include <optional>
#include <variant>

struct menu_definition_t;
struct menu_state_t;

using menu_action_t = std::variant<std::monostate, std::string, int, std::vector<std::string>>;

struct menu_item_t {
    std::string label;
    std::string secondary_label;
    menu_action_t action;
    std::shared_ptr<const menu_definition_t> submenu;
    bool separator = false;
    bool wrapped_action = false;
};

struct menu_definition_t {
    std::string name;
    std::vector<menu_item_t> items;
};

struct menu_state_t {
    int xleft = 0;
    int ytop = 0;
    int shortcut = 0;
    int width = 0;
    int height = 0;
    int viewport_width = 0;
    int viewport_height = 0;
    std::optional<size_t> selected_item;
    std::shared_ptr<const menu_definition_t> menu;
    std::shared_ptr<menu_state_t> previous;
};

struct menu_hit_t {
    enum class kind_t { outside, none, item };
    kind_t kind = kind_t::outside;
    size_t item_index = 0;
};

struct menu_result_t {
    enum class kind_t { ignore, continue_menu, action, submenu };
    kind_t kind = kind_t::ignore;
    menu_action_t action;
    std::shared_ptr<menu_state_t> menu;
};

struct menu_event_t {
    enum class kind_t { escape, motion, button_release, other };
    kind_t kind = kind_t::other;
    int x = 0;
    int y = 0;
    int button = 0;
};

namespace MeshEdge_menu {
    menu_state_t menu(int x, int y, const menu_definition_t& definition,
                      int viewport_width, int viewport_height);
    menu_state_t menu_setup(int x, int y, const menu_definition_t& definition,
                            int viewport_width, int viewport_height);
    menu_hit_t selected_item(int x, int y, const menu_state_t& menu);
    bool selectable(size_t item_index, const menu_definition_t& menu);
    bool has_options(size_t item_index, const menu_definition_t& menu);
    std::vector<size_t> highlight_item(menu_state_t& menu, int x, int y);
    menu_result_t select_item(const menu_state_t& menu, int x, int y);
    menu_result_t handle_event(menu_state_t& menu, const menu_event_t& event);
    menu_result_t reactivate(int x, int y, const std::shared_ptr<menu_state_t>& menu);
};

#endif // MESHEDGE_MENU_H
