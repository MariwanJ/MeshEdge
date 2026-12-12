// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_UNDO_H
#define MESHEDGE_UNDO_H

#include "MeshEdge.h"

#include <deque>
#include <optional>
#include <utility>

struct undo_snapshot_t {
    std::map<int, shape_t> shapes;
    std::map<int, shape_t> hidden;
    std::string selmode;
    std::vector<selection_item_t> sel;
    hidden_selection_t hsel;
    std::string sselmode;
    std::vector<selection_item_t> ssel;
    int onext = 0;
};

struct undo_t {
    int max_levels = 32;
    int levels = 0;
    std::deque<undo_snapshot_t> top;
    std::deque<undo_snapshot_t> bottom;
    std::deque<undo_snapshot_t> undone;
    bool next_is_undo = true;
};

enum class undo_change_t {
    state,
    selection
};

struct MeshEdge_undo {
    static undo_t create(int max_levels);
    static std::pair<st_t, undo_t> save(const st_t& state, const undo_t& undo);
    static std::pair<st_t, undo_t> undo_toggle(const st_t& state, const undo_t& undo);
    static std::pair<st_t, undo_t> undo(const st_t& state, const undo_t& undo);
    static std::pair<st_t, undo_t> redo(const st_t& state, const undo_t& undo);
    static undo_change_t compare_states(const undo_snapshot_t& old_state,
                                        const undo_snapshot_t& new_state);

private:
    static undo_snapshot_t snapshot(const st_t& state);
    static st_t restore(const st_t& current, const undo_snapshot_t& snapshot);
    static undo_t push(const undo_t& undo, const st_t& state);
    static std::optional<undo_snapshot_t> pop(undo_t& undo);
    static bool shift(undo_t& undo);
};

#endif // MESHEDGE_UNDO_H
