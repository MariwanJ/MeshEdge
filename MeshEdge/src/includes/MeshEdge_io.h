// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.
#ifndef MESHEDGE_IO_H
#define MESHEDGE_IO_H

#include "MeshEdge.h"
#include "MeshEdge_menu.h"
#include <SDL.h>
#include <SDL_render.h>
#include <deque>
#include <memory>
#include <optional>
#include <unordered_map>
#include <array>

constexpr glm::vec3 AXIS_LENGTH(15.0f, 15.0f, 15.0f);

enum class io_action_kind_t {
    none,
    quit,
    camera_start,
    camera_motion,
    camera_stop,
    camera_zoom,
    select_mode,
    select_item,
    toggle_view,
    menu_command
};

struct io_action_t {
    io_action_kind_t kind = io_action_kind_t::none;
    std::string value;
    int shape_id = -1;
    int item_id = -1;
    int delta_x = 0;
    int delta_y = 0;
};

struct io_menu_item_t {
    std::string label;
    std::string action;
};

struct io_icon_t {
    std::string name;
    int x = 0;
};

struct Triangle {
    std::array<SDL_Vertex, 3> vertices{};
    float depth = 0.0f;
};

struct line_t {
    projected_point_t start;
    projected_point_t end;
    SDL_Color color;
};

struct MeshEdge_io {
    void init(SDL_Renderer* renderer, int width, int height);
    void resize(int width, int height);
    void set_menubar(std::vector<io_menu_item_t> items);
    void set_info(std::string text);
    void set_message(std::string text);
    void clear_message();
    void clear_menu_selection();

    io_action_t handle_event(const SDL_Event& event, const st_t& state);
    void putback_event(const SDL_Event& event);
    std::optional<SDL_Event> get_event();
    void flush_events();
    void update(const st_t& state);
    void draw(const st_t& state, SDL_Window* window, SDL_GLContext context);

private:
    using icon_texture_ptr_t = std::unique_ptr<SDL_Texture, decltype(&SDL_DestroyTexture)>;

    static constexpr int menu_margin = 8;
    static constexpr int icon_size = 32;

    SDL_Renderer* renderer_ = nullptr;
    int width_ = 0;
    int height_ = 0;
    glm::mat4 view_projection_matrix;
    std::vector<io_menu_item_t> menubar_;
    std::vector<io_icon_t> icons_;
    std::unordered_map<std::string, icon_texture_ptr_t> icon_textures_;
    std::optional<size_t> selected_menu_;
    std::shared_ptr<menu_state_t> active_menu_;
    bool camera_dragging_ = false;
    std::string info_;
    std::string message_;
    std::deque<SDL_Event> events_;

    io_action_t button_action(int x, int y, const st_t& state);
    menu_definition_t make_menu_definition(const std::string& name,
                                           const st_t& state) const;
    void open_menu(const std::string& name, int x, int y, const st_t& state);
    io_action_t handle_menu_event(const SDL_Event& event);
    void draw_scene(const st_t& state);
    void draw_panel(const SDL_Rect& rect, bool raised);
    void draw_text(int x, int y, const std::string& text);
    void draw_icon(const io_icon_t& icon, const st_t& state);
    void draw_menu(const menu_state_t& menu);
    void draw_menu_tree(const menu_state_t& menu);
    icon_texture_ptr_t load_icon_texture(const std::string& name);
    static void init_materials();
};

#endif // MESHEDGE_IO_H
