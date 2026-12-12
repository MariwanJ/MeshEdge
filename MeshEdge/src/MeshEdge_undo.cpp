// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_undo.h"

#include <algorithm>
#include <stdexcept>

bool same_edge(const edge_t& a, const edge_t& b) {
    return a.vs == b.vs && a.ve == b.ve && a.lf == b.lf && a.rf == b.rf &&
        a.ltpr == b.ltpr && a.ltsu == b.ltsu &&
        a.rtpr == b.rtpr && a.rtsu == b.rtsu;
}

bool same_vertex(const vtx_t& a, const vtx_t& b) {
    return a.edge == b.edge && a.pos == b.pos;
}

bool same_face(const face_t& a, const face_t& b) {
    return a.edge == b.edge && a.mat == b.mat;
}

template <class Map, class Equal>
bool same_map(const Map& a, const Map& b, Equal equal) {
    if (a.size() != b.size()) return false;
    auto left = a.begin();
    auto right = b.begin();
    for (; left != a.end(); ++left, ++right) {
        if (left->first != right->first || !equal(left->second, right->second)) return false;
    }
    return true;
}

bool same_mesh(const we_t& a, const we_t& b) {
    return a.he == b.he && a.first_id == b.first_id && a.next_id == b.next_id &&
        same_map(a.es, b.es, same_edge) &&
        same_map(a.vs, b.vs, same_vertex) &&
        same_map(a.fs, b.fs, same_face);
}

bool same_shape(const shape_t& a, const shape_t& b) {
    return a.id == b.id && a.name == b.name && a.matrix == b.matrix &&
        same_mesh(a.sh, b.sh);
}

bool same_shapes(const std::map<int, shape_t>& a, const std::map<int, shape_t>& b) {
    return same_map(a, b, same_shape);
}

undo_t MeshEdge_undo::create(int max_levels) {
    if (max_levels <= 0) {
        throw std::invalid_argument("undo history must allow at least one level");
    }
    undo_t undo;
    undo.max_levels = max_levels;
    return undo;
}

undo_snapshot_t MeshEdge_undo::snapshot(const st_t& state) {
    return { state.shapes, state.hidden, state.selmode, state.sel, state.hsel,
             state.sselmode, state.ssel, state.onext };
}

st_t MeshEdge_undo::restore(const st_t& current, const undo_snapshot_t& saved) {
    st_t restored = current;
    restored.shapes = saved.shapes;
    restored.hidden = saved.hidden;
    restored.selmode = saved.selmode;
    restored.sel = saved.sel;
    restored.hsel = saved.hsel;
    restored.sselmode = saved.sselmode;
    restored.ssel = saved.ssel;
    restored.onext = saved.onext;
    return restored;
}

undo_change_t MeshEdge_undo::compare_states(const undo_snapshot_t& old_state,
                                         const undo_snapshot_t& new_state) {
    if (old_state.selmode != new_state.selmode ||
        old_state.sselmode != new_state.sselmode ||
        old_state.onext != new_state.onext) {
        return undo_change_t::state;
    }
    if (same_shapes(old_state.shapes, new_state.shapes) &&
        same_shapes(old_state.hidden, new_state.hidden) &&
        old_state.hsel == new_state.hsel &&
        old_state.ssel == new_state.ssel && old_state.sel != new_state.sel) {
        return undo_change_t::selection;
    }
    return undo_change_t::state;
}

undo_t MeshEdge_undo::push(const undo_t& original, const st_t& state) {
    undo_t undo = original;
    if (undo.top.empty() && !undo.bottom.empty()) {
        undo.top.assign(undo.bottom.rbegin(), undo.bottom.rend());
        undo.bottom.clear();
    }

    undo_snapshot_t current = snapshot(state);
    if (undo.top.empty()) {
        undo.top.push_front(std::move(current));
        ++undo.levels;
        return undo;
    }

    const undo_change_t change = compare_states(undo.top.front(), current);
    if (change == undo_change_t::selection) {
        undo.top.front().sel = std::move(current.sel);
    }
    else {
        undo.top.push_front(std::move(current));
        ++undo.levels;
    }
    return undo;
}

std::optional<undo_snapshot_t> MeshEdge_undo::pop(undo_t& undo) {
    if (undo.top.empty() && !undo.bottom.empty()) {
        undo.top.assign(undo.bottom.rbegin(), undo.bottom.rend());
        undo.bottom.clear();
    }
    if (undo.top.empty()) return std::nullopt;

    undo_snapshot_t saved = std::move(undo.top.front());
    undo.top.pop_front();
    --undo.levels;
    return saved;
}

bool MeshEdge_undo::shift(undo_t& undo) {
    if (undo.bottom.empty()) {
        if (undo.top.empty()) return false;
        undo.bottom.assign(undo.top.rbegin(), undo.top.rend());
        undo.top.clear();
    }
    undo.bottom.pop_front();
    --undo.levels;
    return true;
}

std::pair<st_t, undo_t> MeshEdge_undo::save(const st_t& state, const undo_t& original) {
    undo_t undo = original;
    while (undo.levels >= undo.max_levels) {
        if (!shift(undo)) {
            throw std::logic_error("undo history level count is inconsistent");
        }
    }
    undo = push(undo, state);
    undo.undone.clear();
    undo.next_is_undo = true;
    return { state, std::move(undo) };
}

std::pair<st_t, undo_t> MeshEdge_undo::undo(const st_t& state, const undo_t& original) {
    undo_t undo = original;
    const std::optional<undo_snapshot_t> saved = pop(undo);
    if (!saved) return { state, original };

    undo.undone.push_front(snapshot(state));
    undo.next_is_undo = false;
    return { restore(state, *saved), std::move(undo) };
}

std::pair<st_t, undo_t> MeshEdge_undo::undo_toggle(const st_t& state,
                                                const undo_t& original) {
    if (original.next_is_undo) return undo(state, original);
    if (original.undone.empty()) return { state, original };

    undo_t undo = push(original, state);
    const undo_snapshot_t saved = std::move(undo.undone.front());
    undo.undone.pop_front();
    undo.next_is_undo = true;
    return { restore(state, saved), std::move(undo) };
}

std::pair<st_t, undo_t> MeshEdge_undo::redo(const st_t& state, const undo_t& original) {
    if (original.undone.empty()) return { state, original };

    undo_t undo = push(original, state);
    const undo_snapshot_t saved = std::move(undo.undone.front());
    undo.undone.pop_front();
    undo.next_is_undo = true;
    return { restore(state, saved), std::move(undo) };
}