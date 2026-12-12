// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_objects.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace {
    template <class Map>
    std::vector<int> object_ids(const Map& objects) {
        std::vector<int> ids;
        ids.reserve(objects.size());
        for (const auto& [id, shape] : objects) {
            (void)shape;
            ids.push_back(id);
        }
        return ids;
    }

    void add_selection(st_t& state, int id, const std::set<int>& items) {
        const auto position = std::lower_bound(
            state.sel.begin(), state.sel.end(), id,
            [](const selection_item_t& selection, int shape_id) {
                return selection.first < shape_id;
            });
        if (position != state.sel.end() && position->first == id) {
            position->second = items;
        }
        else {
            state.sel.insert(position, selection_item_t{ id, items });
        }
    }

    st_t toggle_list(const std::vector<int>& ids, const st_t& original) {
        st_t state = original;
        state.saved = false;
        for (int id : ids) {
            state = MeshEdge_objects::toggle_visibility(id, state);
        }
        return state;
    }
}

st_t MeshEdge_objects::toggle_visibility(int id, const st_t& original) {
    st_t state = original;
    const auto visible = state.shapes.find(id);
    if (visible != state.shapes.end()) {
        if (state.hidden.count(id) != 0) {
            throw std::logic_error("object is both visible and hidden");
        }
        state.hidden.emplace(id, visible->second);
        state.shapes.erase(visible);

        const auto selection = std::find_if(
            state.sel.begin(), state.sel.end(),
            [id](const selection_item_t& item) { return item.first == id; });
        if (selection != state.sel.end()) {
            state.hsel[id] = { state.selmode, selection->second };
            state.sel.erase(selection);
        }
    }
    else {
        const auto hidden = state.hidden.find(id);
        if (hidden == state.hidden.end()) {
            throw std::out_of_range("object id does not exist");
        }
        if (state.shapes.count(id) != 0) {
            throw std::logic_error("object is both visible and hidden");
        }
        state.shapes.emplace(id, hidden->second);
        state.hidden.erase(hidden);

        const auto saved_selection = state.hsel.find(id);
        if (saved_selection != state.hsel.end()) {
            if (saved_selection->second.first == state.selmode) {
                add_selection(state, id, saved_selection->second.second);
            }
            state.hsel.erase(saved_selection);
        }
    }
    state.saved = false;
    return state;
}

st_t MeshEdge_objects::show_all(const st_t& state) {
    return toggle_list(object_ids(state.hidden), state);
}

st_t MeshEdge_objects::hide_all(const st_t& state) {
    return toggle_list(object_ids(state.shapes), state);
}

st_t MeshEdge_objects::toggle_all(const st_t& state) {
    std::vector<int> ids = object_ids(state.shapes);
    const std::vector<int> hidden_ids = object_ids(state.hidden);
    ids.insert(ids.end(), hidden_ids.begin(), hidden_ids.end());
    return toggle_list(ids, state);
}

st_t MeshEdge_objects::hide_selected(const st_t& state) {
    std::vector<int> ids;
    ids.reserve(state.sel.size());
    for (const selection_item_t& selection : state.sel) {
        ids.push_back(selection.first);
    }
    return toggle_list(ids, state);
}

st_t MeshEdge_objects::hide_unselected(const st_t& state) {
    std::vector<int> ids;
    ids.reserve(state.shapes.size());
    for (const auto& [id, shape] : state.shapes) {
        (void)shape;
        const bool selected = std::any_of(
            state.sel.begin(), state.sel.end(),
            [id](const selection_item_t& selection) {
                return selection.first == id;
            });
        if (!selected) ids.push_back(id);
    }
    return toggle_list(ids, state);
}