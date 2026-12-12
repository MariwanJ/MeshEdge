// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_menu.h"
#include <algorithm>
#include <stdexcept>

std::pair<int, int> menu_width(const menu_definition_t& definition) {
    int left_width = 0;
    int right_width = 0;
    for (const menu_item_t& item : definition.items) {
        int item_left = 0;
        int item_right = 0;
        if (!item.separator) {
            item_left = static_cast<int>(item.label.size());
            if (!item.secondary_label.empty()) {
                item_right = static_cast<int>(item.secondary_label.size());
            }
            else if (item.submenu || item.wrapped_action) {
                ++item_left;
            }
        }
        left_width = std::max(left_width, item_left);
        right_width = std::max(right_width, item_right);
    }
    return { left_width, right_width };
}

void move_if_outside(int& x, int& y, int width, int height,
                     int viewport_width, int viewport_height) {
    if (x + width > viewport_width) x = viewport_width - width;
    if (y + height > viewport_height) y = viewport_height - height;
    x = std::max(0, x);
    y = std::max(0, y);
}

menu_state_t MeshEdge_menu::menu(int x, int y, const menu_definition_t& definition,
                              int viewport_width, int viewport_height) {
    return menu_setup(x, y, definition, viewport_width, viewport_height);
}

menu_state_t MeshEdge_menu::menu_setup(int x, int y, const menu_definition_t& definition,
                                    int viewport_width, int viewport_height) {
    if (viewport_width < 0 || viewport_height < 0) {
        throw std::invalid_argument("menu viewport dimensions cannot be negative");
    }

    const auto [left_width, right_width] = menu_width(definition);
    const int total_width = (left_width + right_width + 9) * CHAR_WIDTH;
    const int width = total_width - 10;
    const int height = static_cast<int>(definition.items.size()) * LINE_HEIGHT;
    move_if_outside(x, y, total_width, height, viewport_width, viewport_height);

    menu_state_t state;
    state.xleft = x;
    state.ytop = y;
    state.shortcut = left_width + 2;
    state.width = width;
    state.height = height;
    state.viewport_width = viewport_width;
    state.viewport_height = viewport_height;
    state.menu = std::make_shared<menu_definition_t>(definition);
    return state;
}

menu_hit_t MeshEdge_menu::selected_item(int x, int y, const menu_state_t& menu) {
    if (!menu.menu) throw std::invalid_argument("menu state has no menu definition");
    if (x < menu.xleft || x >= menu.xleft + menu.width ||
        y < menu.ytop || y >= menu.ytop + menu.height) {
        return { menu_hit_t::kind_t::outside, 0 };
    }

    const size_t index = static_cast<size_t>((y - menu.ytop) / LINE_HEIGHT);
    if (!selectable(index, *menu.menu)) {
        return { menu_hit_t::kind_t::none, 0 };
    }
    return { menu_hit_t::kind_t::item, index };
}

bool MeshEdge_menu::selectable(size_t item_index, const menu_definition_t& menu) {
    if (item_index >= menu.items.size()) return false;
    const menu_item_t& item = menu.items[item_index];
    return !item.separator &&
        (item.submenu != nullptr || !std::holds_alternative<std::monostate>(item.action));
}

bool MeshEdge_menu::has_options(size_t item_index, const menu_definition_t& menu) {
    if (item_index >= menu.items.size()) return false;
    const menu_item_t& item = menu.items[item_index];
    return item.submenu != nullptr || item.wrapped_action;
}

std::vector<size_t> MeshEdge_menu::highlight_item(menu_state_t& menu, int x, int y) {
    const menu_hit_t hit = selected_item(x, y, menu);
    const std::optional<size_t> next =
        hit.kind == menu_hit_t::kind_t::item ? std::optional<size_t>(hit.item_index) : std::nullopt;
    if (next == menu.selected_item) return {};

    std::vector<size_t> changed;
    if (menu.selected_item) changed.push_back(*menu.selected_item);
    if (next) changed.push_back(*next);
    menu.selected_item = next;
    return changed;
}

menu_result_t MeshEdge_menu::select_item(const menu_state_t& menu, int x, int y) {
    if (!menu.menu) throw std::invalid_argument("menu state has no menu definition");
    const menu_hit_t hit = selected_item(x, y, menu);
    if (hit.kind == menu_hit_t::kind_t::outside) {
        return { menu_result_t::kind_t::ignore,{}, nullptr };
    }
    if (hit.kind == menu_hit_t::kind_t::none) {
        return { menu_result_t::kind_t::continue_menu,{}, nullptr };
    }

    const menu_item_t& item = menu.menu->items[hit.item_index];
    if (item.submenu) {
        auto submenu = std::make_shared<menu_state_t>(
            menu_setup(menu.xleft + menu.width,
                       menu.ytop + static_cast<int>(hit.item_index) * LINE_HEIGHT,
                       *item.submenu, menu.viewport_width, menu.viewport_height));
        submenu->previous = std::make_shared<menu_state_t>(menu);
        return { menu_result_t::kind_t::submenu,{}, std::move(submenu) };
    }

    if (item.wrapped_action &&
        !(menu.xleft <= x && x < menu.xleft + menu.width - 2 * CHAR_WIDTH)) {
        return { menu_result_t::kind_t::continue_menu,{}, nullptr };
    }
    return { menu_result_t::kind_t::action, item.action, nullptr };
}

menu_result_t MeshEdge_menu::handle_event(menu_state_t& menu, const menu_event_t& event) {
    switch (event.kind) {
    case menu_event_t::kind_t::escape:
        return { menu_result_t::kind_t::ignore,{}, nullptr };
    case menu_event_t::kind_t::motion:
        highlight_item(menu, event.x, event.y);
        return { menu_result_t::kind_t::continue_menu,{}, nullptr };
    case menu_event_t::kind_t::button_release:
        if (event.button == 1 || event.button == 3) {
            return select_item(menu, event.x, event.y);
        }
        return { menu_result_t::kind_t::continue_menu,{}, nullptr };
    case menu_event_t::kind_t::other:
        return { menu_result_t::kind_t::continue_menu,{}, nullptr };
    }
    return { menu_result_t::kind_t::continue_menu,{}, nullptr };
}

menu_result_t MeshEdge_menu::reactivate(int x, int y, const std::shared_ptr<menu_state_t>& menu) {
    if (!menu) return { menu_result_t::kind_t::ignore,{}, nullptr };
    const menu_hit_t hit = selected_item(x, y, *menu);
    if (hit.kind == menu_hit_t::kind_t::outside) {
        return { menu_result_t::kind_t::ignore,{}, menu->previous };
    }
    highlight_item(*menu, x, y);
    return { menu_result_t::kind_t::continue_menu,{}, menu };
}