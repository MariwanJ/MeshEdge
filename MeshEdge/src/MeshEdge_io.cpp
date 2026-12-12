// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge_io.h"
#include "MeshEdge_view.h"
#include "glad/glad.h"
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <glm/gtc/matrix_inverse.hpp>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <utility>

void set_color(SDL_Renderer* renderer, Uint8 red, Uint8 green, Uint8 blue) {
    if (SDL_SetRenderDrawColor(renderer, red, green, blue, SDL_ALPHA_OPAQUE) != 0) {
        throw std::runtime_error(std::string("SDL_SetRenderDrawColor failed: ") + SDL_GetError());
    }
}

void draw_line(SDL_Renderer* renderer, int x1, int y1, int x2, int y2) {
    if (SDL_RenderDrawLine(renderer, x1, y1, x2, y2) != 0) {
        throw std::runtime_error(std::string("SDL_RenderDrawLine failed: ") + SDL_GetError());
    }
}

void fill_rect(SDL_Renderer* renderer, const SDL_Rect& rect) {
    if (SDL_RenderFillRect(renderer, &rect) != 0) {
        throw std::runtime_error(std::string("SDL_RenderFillRect failed: ") + SDL_GetError());
    }
}

std::optional<projected_point_t> project_point(const glm::mat4& transform,
                                               const glm::vec3& point,
                                               const SDL_Rect& viewport) {
    const glm::vec4 clip = transform * glm::vec4(point, 1.0f);
    if (!std::isfinite(clip.w) || clip.w <= 1.0e-6f) return std::nullopt;
    const glm::vec3 ndc = glm::vec3(clip) / clip.w;
    if (!std::isfinite(ndc.x) || !std::isfinite(ndc.y) ||
        !std::isfinite(ndc.z) || ndc.z < -1.0f || ndc.z > 1.0f) {
        return std::nullopt;
    }

    return projected_point_t{
        viewport.x + static_cast<int>((ndc.x + 1.0f) * 0.5f * viewport.w),
        viewport.y + static_cast<int>((1.0f - ndc.y) * 0.5f * viewport.h),
        ndc.z
    };
}

static std::vector<int> ordered_face_vertices(int face_id, const we_t& mesh) {
    const face_t& face = mesh.fs.at(face_id);
    std::vector<int> vertices;
    std::set<int> visited_edges;
    int edge_id = face.edge;

    for (;;) {
        if (!visited_edges.insert(edge_id).second) {
            throw std::logic_error("face traversal did not return to its starting edge");
        }
        const edge_t& edge = mesh.es.at(edge_id);
        int next_edge;
        if (edge.lf == face_id) {
            vertices.push_back(edge.ve);
            next_edge = edge.ltsu;
        }
        else if (edge.rf == face_id) {
            vertices.push_back(edge.vs);
            next_edge = edge.rtsu;
        }
        else {
            throw std::logic_error("face traversal reached an unrelated edge");
        }
        if (next_edge == face.edge) return vertices;
        edge_id = next_edge;
    }
}

namespace {
    struct selection_ray_t {
        glm::vec3 origin;
        glm::vec3 direction;
        float max_distance = 0.0f;
    };

    struct selection_hit_t {
        int shape_id = -1;
        int item_id = -1;
        float depth = std::numeric_limits<float>::infinity();
        float screen_distance = std::numeric_limits<float>::infinity();
    };

    std::optional<selection_ray_t> make_selection_ray(
        const glm::mat4& inverse_view_projection, const SDL_Rect& viewport,
        float x, float y) {
        if (x < viewport.x || x >= viewport.x + viewport.w ||
            y < viewport.y || y >= viewport.y + viewport.h) {
            return std::nullopt;
        }

        const float ndc_x = 2.0f * (x + 0.5f - viewport.x) / viewport.w - 1.0f;
        const float ndc_y = 1.0f - 2.0f * (y + 0.5f - viewport.y) / viewport.h;
        glm::vec4 near_point = inverse_view_projection * glm::vec4(ndc_x, ndc_y, -1.0f, 1.0f);
        glm::vec4 far_point = inverse_view_projection * glm::vec4(ndc_x, ndc_y, 1.0f, 1.0f);
        if (std::abs(near_point.w) <= 1.0e-6f || std::abs(far_point.w) <= 1.0e-6f) {
            return std::nullopt;
        }

        const glm::vec3 origin = glm::vec3(near_point) / near_point.w;
        const glm::vec3 far_position = glm::vec3(far_point) / far_point.w;
        const glm::vec3 direction = far_position - origin;
        const float max_distance = glm::length(direction);
        if (!std::isfinite(max_distance) || max_distance <= 1.0e-6f) {
            return std::nullopt;
        }
        return selection_ray_t{ origin, direction / max_distance, max_distance };
    }

    bool intersect_triangle(const selection_ray_t& ray, const glm::vec3& first,
                            const glm::vec3& second, const glm::vec3& third,
                            float& distance) {
        const glm::vec3 edge_a = second - first;
        const glm::vec3 edge_b = third - first;
        const glm::vec3 cross_direction = glm::cross(ray.direction, edge_b);
        const float determinant = glm::dot(edge_a, cross_direction);
        if (std::abs(determinant) <= 1.0e-7f) return false;

        const float inverse_determinant = 1.0f / determinant;
        const glm::vec3 from_first = ray.origin - first;
        const float u = glm::dot(from_first, cross_direction) * inverse_determinant;
        if (u < 0.0f || u > 1.0f) return false;

        const glm::vec3 cross_from_first = glm::cross(from_first, edge_a);
        const float v = glm::dot(ray.direction, cross_from_first) * inverse_determinant;
        if (v < 0.0f || u + v > 1.0f) return false;

        distance = glm::dot(edge_b, cross_from_first) * inverse_determinant;
        return distance >= 0.0f && distance <= ray.max_distance;
    }

    void consider_hit(selection_hit_t& best, int shape_id, int item_id,
                      float depth, float screen_distance = 0.0f) {
        if (depth < best.depth - 1.0e-6f ||
            (std::abs(depth - best.depth) <= 1.0e-6f &&
             screen_distance < best.screen_distance)) {
            best = { shape_id, item_id, depth, screen_distance };
        }
    }

    float point_segment_distance_squared(float x, float y,
                                         const projected_point_t& start,
                                         const projected_point_t& end,
                                         float& fraction) {
        const float dx = static_cast<float>(end.x - start.x);
        const float dy = static_cast<float>(end.y - start.y);
        const float length_squared = dx * dx + dy * dy;
        fraction = length_squared <= 1.0e-6f
            ? 0.0f
            : std::clamp(((x - start.x) * dx + (y - start.y) * dy) /
                         length_squared, 0.0f, 1.0f);
        const float offset_x = x - (start.x + fraction * dx);
        const float offset_y = y - (start.y + fraction * dy);
        return offset_x * offset_x + offset_y * offset_y;
    }

    std::optional<selection_hit_t> pick_scene_item(
        int x, int y, const st_t& state, int width, int height) {
        const int top = LINE_HEIGHT + 7;
        const int bottom = height - 4 * LINE_HEIGHT - 4;
        const SDL_Rect viewport{ 0, top, width, std::max(0, bottom - top) };
        if (viewport.w <= 0 || viewport.h <= 0) return std::nullopt;

        const glm::mat4 view_projection =
            MeshEdge_view::projection(state, viewport.w, viewport.h) *
            MeshEdge_view::model_transformations(state, viewport.w, viewport.h);
        selection_hit_t best;

        if (state.selmode == "body" || state.selmode == "face") {
            const glm::mat4 inverse_view_projection = glm::inverse(view_projection);
            std::vector<selection_ray_t> rays;
            rays.reserve(25);
            for (int offset_y = -4; offset_y <= 4; offset_y += 2) {
                for (int offset_x = -4; offset_x <= 4; offset_x += 2) {
                    const auto ray = make_selection_ray(
                        inverse_view_projection, viewport,
                        static_cast<float>(x + offset_x),
                        static_cast<float>(y + offset_y));
                    if (ray) rays.push_back(*ray);
                }
            }
            if (rays.empty()) return std::nullopt;

            for (const auto& [shape_id, shape] : state.shapes) {
                const glm::mat4 transform = view_projection * shape.matrix;
                std::map<int, glm::vec3> world_positions;
                std::map<int, std::optional<projected_point_t>> screen_positions;
                for (const auto& [vertex_id, vertex] : shape.sh.vs) {
                    const glm::vec4 transformed =
                        shape.matrix * glm::vec4(vertex.pos, 1.0f);
                    if (std::abs(transformed.w) <= 1.0e-6f) continue;
                    world_positions.emplace(
                        vertex_id, glm::vec3(transformed) / transformed.w);
                    screen_positions.emplace(
                        vertex_id, project_point(transform, vertex.pos, viewport));
                }

                for (const auto& [face_id, face] : shape.sh.fs) {
                    (void)face;
                    const std::vector<int> vertices =
                        ordered_face_vertices(face_id, shape.sh);
                    if (vertices.size() < 3) continue;
                    if (std::any_of(vertices.begin(), vertices.end(),
                                    [&screen_positions](int vertex_id) {
                                        const auto point = screen_positions.find(vertex_id);
                                        return point == screen_positions.end() ||
                                            !point->second;
                                    })) {
                        continue;
                    }

                    for (size_t corner = 1; corner + 1 < vertices.size(); ++corner) {
                        const projected_point_t& screen_first =
                            *screen_positions.at(vertices[0]);
                        const projected_point_t& screen_second =
                            *screen_positions.at(vertices[corner]);
                        const projected_point_t& screen_third =
                            *screen_positions.at(vertices[corner + 1]);
                        const float min_x = static_cast<float>(
                            std::min({ screen_first.x, screen_second.x, screen_third.x }));
                        const float max_x = static_cast<float>(
                            std::max({ screen_first.x, screen_second.x, screen_third.x }));
                        const float min_y = static_cast<float>(
                            std::min({ screen_first.y, screen_second.y, screen_third.y }));
                        const float max_y = static_cast<float>(
                            std::max({ screen_first.y, screen_second.y, screen_third.y }));
                        if (max_x < x - 4.0f || min_x > x + 4.0f ||
                            max_y < y - 4.0f || min_y > y + 4.0f) {
                            continue;
                        }

                        const auto first = world_positions.find(vertices[0]);
                        const auto second = world_positions.find(vertices[corner]);
                        const auto third = world_positions.find(vertices[corner + 1]);
                        if (first == world_positions.end() ||
                            second == world_positions.end() ||
                            third == world_positions.end()) {
                            continue;
                        }

                        for (const selection_ray_t& ray : rays) {
                            float distance;
                            if (!intersect_triangle(ray, first->second, second->second,
                                                    third->second, distance)) {
                                continue;
                            }
                            const glm::vec3 world_hit =
                                ray.origin + ray.direction * distance;
                            const glm::vec4 clip_hit =
                                view_projection * glm::vec4(world_hit, 1.0f);
                            if (std::abs(clip_hit.w) <= 1.0e-6f) continue;
                            const float depth = clip_hit.z / clip_hit.w;
                            consider_hit(best, shape_id,
                                         state.selmode == "body" ? 0 : face_id, depth);
                        }
                    }
                }
            }
        }
        else if (state.selmode == "edge" || state.selmode == "vertex") {
            for (const auto& [shape_id, shape] : state.shapes) {
                const glm::mat4 transform = view_projection * shape.matrix;
                std::map<int, std::optional<projected_point_t>> points;
                for (const auto& [vertex_id, vertex] : shape.sh.vs) {
                    points.emplace(vertex_id, project_point(
                        transform, vertex.pos, viewport));
                }

                if (state.selmode == "vertex") {
                    for (const auto& [vertex_id, point] : points) {
                        if (!point) continue;
                        const float dx = static_cast<float>(x - point->x);
                        const float dy = static_cast<float>(y - point->y);
                        if (std::abs(dx) > 14.0f || std::abs(dy) > 14.0f) continue;
                        consider_hit(best, shape_id, vertex_id,
                                     point->depth, dx * dx + dy * dy);
                    }
                }
                else {
                    for (const auto& [edge_id, edge] : shape.sh.es) {
                        const auto start = points.find(edge.vs);
                        const auto end = points.find(edge.ve);
                        if (start == points.end() || end == points.end() ||
                            !start->second || !end->second) {
                            continue;
                        }
                        float fraction;
                        const float distance_squared = point_segment_distance_squared(
                            static_cast<float>(x), static_cast<float>(y),
                            *start->second, *end->second, fraction);
                        if (distance_squared > 64.0f) continue;
                        const float depth = start->second->depth +
                            fraction * (end->second->depth - start->second->depth);
                        consider_hit(best, shape_id, edge_id, depth, distance_squared);
                    }
                }
            }
        }

        if (best.shape_id < 0) return std::nullopt;
        return best;
    }
}

SDL_Color to_sdl_color(const glm::vec3& color) {
    const auto channel = [](float value) {
        return static_cast<Uint8>(std::clamp(value, 0.0f, 1.0f) * 255.0f);
        };
    return { channel(color.r), channel(color.g), channel(color.b), SDL_ALPHA_OPAQUE };
}

bool selection_contains(const st_t& state, int shape_id, int item_id) {
    for (const selection_item_t& selection : state.sel) {
        if (selection.first == shape_id && selection.second.count(item_id) != 0) return true;
    }
    return false;
}

menu_item_t command_item(std::string label, std::string action,
                         std::string shortcut = {}) {
    menu_item_t item;
    item.label = std::move(label);
    item.secondary_label = std::move(shortcut);
    item.action = std::move(action);
    return item;
}

menu_item_t submenu_item(std::string label, menu_definition_t submenu,
                         std::string shortcut = {}) {
    menu_item_t item;
    item.label = std::move(label);
    item.secondary_label = std::move(shortcut);
    item.submenu = std::make_shared<menu_definition_t>(std::move(submenu));
    return item;
}

menu_item_t separator_item() {
    menu_item_t item;
    item.separator = true;
    return item;
}

menu_item_t heading_item(std::string label) {
    menu_item_t item;
    item.label = std::move(label);
    return item;
}

menu_definition_t menu_definition(std::string name,
                                  std::vector<menu_item_t> items) {
    return { std::move(name), std::move(items) };
}

std::array<Uint8, 7> glyph(char value) {
    switch (static_cast<char>(std::toupper(static_cast<unsigned char>(value)))) {
    case 'A': return { 14, 17, 17, 31, 17, 17, 17 };
    case 'B': return { 30, 17, 17, 30, 17, 17, 30 };
    case 'C': return { 14, 17, 16, 16, 16, 17, 14 };
    case 'D': return { 30, 17, 17, 17, 17, 17, 30 };
    case 'E': return { 31, 16, 16, 30, 16, 16, 31 };
    case 'F': return { 31, 16, 16, 30, 16, 16, 16 };
    case 'G': return { 14, 17, 16, 23, 17, 17, 15 };
    case 'H': return { 17, 17, 17, 31, 17, 17, 17 };
    case 'I': return { 14, 4, 4, 4, 4, 4, 14 };
    case 'J': return { 7, 2, 2, 2, 18, 18, 12 };
    case 'K': return { 17, 18, 20, 24, 20, 18, 17 };
    case 'L': return { 16, 16, 16, 16, 16, 16, 31 };
    case 'M': return { 17, 27, 21, 21, 17, 17, 17 };
    case 'N': return { 17, 25, 25, 21, 19, 19, 17 };
    case 'O': return { 14, 17, 17, 17, 17, 17, 14 };
    case 'P': return { 30, 17, 17, 30, 16, 16, 16 };
    case 'Q': return { 14, 17, 17, 17, 21, 18, 13 };
    case 'R': return { 30, 17, 17, 30, 20, 18, 17 };
    case 'S': return { 15, 16, 16, 14, 1, 1, 30 };
    case 'T': return { 31, 4, 4, 4, 4, 4, 4 };
    case 'U': return { 17, 17, 17, 17, 17, 17, 14 };
    case 'V': return { 17, 17, 17, 17, 17, 10, 4 };
    case 'W': return { 17, 17, 17, 21, 21, 21, 10 };
    case 'X': return { 17, 17, 10, 4, 10, 17, 17 };
    case 'Y': return { 17, 17, 10, 4, 4, 4, 4 };
    case 'Z': return { 31, 1, 2, 4, 8, 16, 31 };
    case '0': return { 14, 17, 19, 21, 25, 17, 14 };
    case '1': return { 4, 12, 4, 4, 4, 4, 14 };
    case '2': return { 14, 17, 1, 2, 4, 8, 31 };
    case '3': return { 30, 1, 1, 14, 1, 1, 30 };
    case '4': return { 2, 6, 10, 18, 31, 2, 2 };
    case '5': return { 31, 16, 16, 30, 1, 1, 30 };
    case '6': return { 14, 16, 16, 30, 17, 17, 14 };
    case '7': return { 31, 1, 2, 4, 8, 8, 8 };
    case '8': return { 14, 17, 17, 14, 17, 17, 14 };
    case '9': return { 14, 17, 17, 15, 1, 1, 14 };
    case '-': return { 0, 0, 0, 31, 0, 0, 0 };
    case ':': return { 0, 4, 4, 0, 4, 4, 0 };
    case '.': return { 0, 0, 0, 0, 0, 6, 6 };
    case '+': return { 0, 4, 4, 31, 4, 4, 0 };
    case '/': return { 1, 1, 2, 4, 8, 16, 16 };
    case '(': return { 2, 4, 8, 8, 8, 4, 2 };
    case ')': return { 8, 4, 2, 2, 2, 4, 8 };
    case '%': return { 17, 2, 4, 8, 16, 17, 0 };
    case '>': return { 16, 8, 4, 2, 4, 8, 16 };
    case '<': return { 1, 2, 4, 8, 4, 2, 1 };
    default: return {};
    }
}

void MeshEdge_io::init(SDL_Renderer* renderer, int width, int height) {
    if (renderer == nullptr) throw std::invalid_argument("MeshEdge_io requires an SDL renderer");
    renderer_ = renderer;
    resize(width, height);

    // Initialize view projection matrix (default identity for now)
    view_projection_matrix = glm::mat4(1.0f);
    icons_ = {
        { "vertex", 10 },{ "edge", 43 },{ "face", 76 },{ "body", 109 },
        { "groundplane", 152 },{ "axes", 185 },{ "wire", 220 },
        { "smooth", 253 },{ "perspective", 286 }
    };
    for (const io_icon_t& icon : icons_) {
        icon_textures_.emplace(icon.name, load_icon_texture(icon.name));
    }
    menubar_ = {
        { "File", "file" },{ "Edit", "edit" },{ "View", "view" },
        { "Select", "select" },{ "Tools", "tools" },
        { "Objects", "objects" },{ "Help", "help" }
    };
}

void MeshEdge_io::resize(int width, int height) {
    if (width <= 0 || height <= 0) {
        throw std::invalid_argument("MeshEdge_io dimensions must be positive");
    }
    width_ = width;
    height_ = height;
}

void MeshEdge_io::set_menubar(std::vector<io_menu_item_t> items) {
    menubar_ = std::move(items);
    selected_menu_.reset();
    active_menu_.reset();
}

menu_definition_t MeshEdge_io::make_menu_definition(const std::string& name,
                                                 const st_t& state) const {
    const auto directions = [](const std::string& command, bool normal,
                               bool free, bool uniform) {
                                   std::vector<menu_item_t> items;
                                   if (normal) items.push_back(command_item("Normal", command + ".normal"));
                                   if (free) items.push_back(command_item("Free", command + ".free"));
                                   if (uniform) items.push_back(command_item("Uniform", command + ".uniform"));
                                   items.push_back(command_item("X", command + ".x"));
                                   items.push_back(command_item("Y", command + ".y"));
                                   items.push_back(command_item("Z", command + ".z"));
                                   return menu_definition("directions", std::move(items));
        };
    const auto axes = [] {
        return menu_definition("axes", {
            command_item("+X", "view.along.x", "x"),
            command_item("+Y", "view.along.y", "y"),
            command_item("+Z", "view.along.z", "z"),
            command_item("-X", "view.along.negative_x", "X"),
            command_item("-Y", "view.along.negative_y", "Y"),
            command_item("-Z", "view.along.negative_z", "Z")
                               });
        };
    const auto primitive_menu = [] {
        return menu_definition("shape", {
            command_item("Tetrahedron", "shape.tetrahedron"),
            command_item("Octahedron", "shape.octahedron"),
            command_item("Dodecahedron", "shape.dodecahedron"),
            command_item("Icosahedron", "shape.icosahedron"),
            separator_item(),
            command_item("Cube", "shape.cube"),
            separator_item(),
            command_item("Cylinder", "shape.cylinder"),
            command_item("Cone", "shape.cone"),
            command_item("Sphere", "shape.sphere"),
            command_item("Torus", "shape.torus"),
            separator_item(),
            command_item("Grid", "shape.grid")
                               });
        };

    if (name == "file") {
        return menu_definition(name, {
            command_item("New", "file.new", "Ctrl-N"),
            command_item("Open 3D Model", "file.open", "Ctrl-O"),
            command_item("Merge", "file.merge", "Ctrl-L"),
            separator_item(),
            command_item("Save", "file.save", "Ctrl-S"),
            command_item("Save As", "file.save_as"),
            separator_item(),
            submenu_item("Import", menu_definition("import",{
                command_item("Wavefront OBJ", "file.import.obj"),
                command_item("3D Studio", "file.import.tds")
            })),
            submenu_item("Export", menu_definition("export",{
                command_item("Wavefront OBJ", "file.export.obj"),
                command_item("3D Studio", "file.export.tds"),
                command_item("RenderMan RIB", "file.export.rib")
            })),
            separator_item(),
            command_item("Delete File", "file.delete"),
            separator_item(),
            command_item("Exit", "app.quit", "Ctrl-Q")
                               });
    }
    if (name == "edit") {
        std::string repeat_label = "(Can't repeat)";
        if (!state.last_command.empty()) {
            std::string command_name;
            bool capitalize = true;
            for (char character : state.last_command) {
                if (character == '.') {
                    command_name += "->";
                    capitalize = true;
                }
                else {
                    command_name += capitalize
                        ? static_cast<char>(std::toupper(
                            static_cast<unsigned char>(character)))
                        : character;
                    capitalize = false;
                }
            }
            repeat_label = state.sel.empty() ||
                state.selmode != state.last_command_mode
                ? "(Can't repeat \"" + command_name + "\")"
                : "Repeat \"" + command_name + "\"";
        }

        std::vector<menu_item_t> material_items;
        for (const auto& [material_name, material] : state.mat) {
            std::string label = material_name;
            if (!label.empty()) {
                label.front() = static_cast<char>(std::toupper(
                    static_cast<unsigned char>(label.front())));
            }
            material_items.push_back(command_item(
                std::move(label),
                "edit.material." + std::to_string(material.id)));
        }
        return menu_definition(name, {
            command_item("Undo / Redo", "edit.undo_toggle", "Ctrl-Z"),
            command_item("Redo", "edit.redo", "Shift-Ctrl-Z"),
            command_item("Undo", "edit.undo", "Alt-Ctrl-Z"),
            separator_item(),
            command_item(repeat_label, "edit.repeat", "D"),
            separator_item(),
            submenu_item("Material", menu_definition(
                "edit_material", std::move(material_items)))
                               });
    }
    if (name == "view") {
        return menu_definition(name, {
            command_item(state.opts.ground ? "Hide Ground Plane" : "Show Ground Plane",
                         "view.ground"),
            command_item(state.opts.axes ? "Hide Axes" : "Show Axes", "view.axes"),
            separator_item(),
            command_item(state.opts.wire ? "Filled" : "Wireframe", "view.wire", "w"),
            command_item(state.opts.smooth ? "Flat Appearance" : "Smooth Preview",
                         "view.smooth", "Tab"),
            separator_item(),
            command_item("Reset View", "view.reset", "r"),
            command_item("Aim", "view.aim", "a"),
            command_item(state.opts.ortho ? "Perspective View" : "Orthographic View",
                         "view.ortho", "o"),
            separator_item(),
            submenu_item("View Along", axes()),
            separator_item(),
            command_item("Align to Selection", "view.align")
                               });
    }
    if (name == "select") {
        std::vector<menu_item_t> material_items;
        for (const auto& [material_name, material] : state.mat) {
            material_items.push_back(command_item(
                material_name, "select.material." + std::to_string(material.id)));
        }
        return menu_definition(name, {
            command_item("Deselect", "select.deselect", "Space"),
            separator_item(),
            command_item("More", "select.more", "+"),
            command_item("Less", "select.less", "-"),
            command_item("Edge Loop", "select.edge_loop", "L"),
            command_item("Similar", "select.similar", "I"),
            separator_item(),
            command_item("Adjacent Vertices", "select.mode.vertex", "V"),
            command_item("Adjacent Edges", "select.mode.edge", "E"),
            command_item("Adjacent Faces", "select.mode.face", "F"),
            separator_item(),
            submenu_item("Select All", menu_definition("select_all",{
                command_item("Vertices", "select.all.vertex"),
                command_item("Edges", "select.all.edge"),
                command_item("Faces", "select.all.face"),
                command_item("Objects", "select.all.body")
            })),
            separator_item(),
            command_item("Hard Edges", "select.hard_edges"),
            submenu_item("Vertices with", menu_definition("vertices_with",{
                command_item("2 edges", "select.vertices_with.2"),
                command_item("3 edges", "select.vertices_with.3"),
                command_item("4 edges", "select.vertices_with.4"),
                command_item("5 edges", "select.vertices_with.5")
            })),
            submenu_item("Faces with", menu_definition("faces_with",{
                command_item("2 edges", "select.faces_with.2"),
                command_item("3 edges", "select.faces_with.3"),
                command_item("4 edges", "select.faces_with.4"),
                command_item("5 edges", "select.faces_with.5")
            })),
            submenu_item("Random", menu_definition("select_random",{
                command_item("10%", "select.random.10"),
                command_item("20%", "select.random.20"),
                command_item("30%", "select.random.30"),
                command_item("40%", "select.random.40"),
                command_item("50%", "select.random.50"),
                command_item("60%", "select.random.60"),
                command_item("70%", "select.random.70"),
                command_item("80%", "select.random.80"),
                command_item("90%", "select.random.90")
            })),
            submenu_item("By Material", menu_definition("select_material",
                std::move(material_items))),
            separator_item(),
            command_item("Inverse", "select.inverse", "Ctrl-Shift-I"),
            separator_item(),
            submenu_item("Saved Selection", menu_definition("saved_selection",{
                command_item("Save", "select.save"),
                command_item("Load", "select.load"),
                command_item("Exchange", "select.exchange"),
                separator_item(),
                command_item("Union", "select.union"),
                command_item("Subtract", "select.subtract"),
                command_item("Intersection", "select.intersection")
            }))
                               });
    }
    if (name == "tools") {
        const auto axis_menu = [](const std::string& name,
                                  const std::string& command,
                                  bool include_radial) {
                                      std::vector<menu_item_t> items = {
                                          command_item("All", command + ".all"),
                                          command_item("X", command + ".x"),
                                          command_item("Y", command + ".y"),
                                          command_item("Z", command + ".z")
                                      };
                                      if (include_radial) {
                                          items.push_back(command_item("Radial X (YZ)", command + ".radial_x"));
                                          items.push_back(command_item("Radial Y (XZ)", command + ".radial_y"));
                                          items.push_back(command_item("Radial Z (XY)", command + ".radial_z"));
                                      }
                                      return menu_definition(name, std::move(items));
            };
        return menu_definition(name, {
            submenu_item("Align", axis_menu("align", "tools.align", true)),
            submenu_item("Center", axis_menu("center", "tools.center", true)),
            separator_item(),
            command_item("Save Bounding Box", "tools.save_bb"),
            submenu_item("Scale to Saved Bounding Box",
                         axis_menu("scale_to_bb", "tools.scale_to_bb", true)),
            submenu_item("Scale to Saved Bounding Box Proportionally",
                         axis_menu("scale_to_bb_prop", "tools.scale_to_bb_prop", true)),
            submenu_item("Move to Saved Bounding Box",
                         axis_menu("move_to_bb", "tools.move_to_bb", false))
                               });
    }
    if (name == "objects") {
        std::vector<menu_item_t> items = {
            command_item("Show All", "objects.show_all"),
            command_item("Hide All", "objects.hide_all"),
            command_item("Toggle Visibility", "objects.toggle_all"),
            separator_item(),
            command_item("Hide Selected", "objects.hide_selected"),
            command_item("Hide Unselected", "objects.hide_unselected")
        };
        std::vector<menu_item_t> rename_items;
        if (!state.shapes.empty()) {
            items.push_back(separator_item());
            for (const auto& [shape_id, shape] : state.shapes) {
                items.push_back(command_item("Hide " + shape.name,
                                             "objects.toggle." + std::to_string(shape_id)));
                rename_items.push_back(command_item("Rename " + shape.name,
                                                    "objects.rename." + std::to_string(shape_id)));
            }
        }
        if (!state.hidden.empty()) {
            if (state.shapes.empty()) items.push_back(separator_item());
            for (const auto& [shape_id, shape] : state.hidden) {
                items.push_back(command_item("Show " + shape.name,
                                             "objects.toggle." + std::to_string(shape_id)));
            }
        }
        if (!rename_items.empty()) {
            items.push_back(separator_item());
            items.push_back(submenu_item("Rename Object",
                                         menu_definition("rename_objects", std::move(rename_items))));
        }
        return menu_definition(name, std::move(items));
    }
    if (name == "help") {
        return menu_definition(name, {
            command_item("About", "help.about")
                               });
    }
    if (name == "shape") return primitive_menu();
    if (name == "vertex") {
        return menu_definition(name, {
            heading_item("Vertex Operations"),
            separator_item(),
            submenu_item("Move", directions("transform.move", true, true, false)),
            submenu_item("Rotate", directions("transform.rotate", true, false, false)),
            submenu_item("Scale", directions("transform.scale", false, false, true)),
            separator_item(),
            submenu_item("Extrude", directions("vertex.extrude", true, true, false)),
            command_item("Flatten X", "vertex.flatten.x"),
            command_item("Flatten Y", "vertex.flatten.y"),
            command_item("Flatten Z", "vertex.flatten.z"),
            command_item("Connect", "vertex.connect", "C"),
            command_item("Tighten", "vertex.tighten"),
            command_item("Bevel", "vertex.bevel"),
            command_item("Collapse", "vertex.collapse", "Bksp"),
            separator_item(),
            submenu_item("Magnet", menu_definition("magnet",{
                submenu_item("Gaussian", directions("magnet.gaussian", true, true, false)),
                submenu_item("Linear", directions("magnet.linear", true, true, false))
            })),
            submenu_item("Deform", menu_definition("deform",{
                command_item("Crumple", "vertex.deform.crumple"),
                command_item("Inflate", "vertex.deform.inflate"),
                submenu_item("Taper", menu_definition("taper_axes",{
                    heading_item("Along"),
                    separator_item(),
                    submenu_item("X", menu_definition("taper_x",{
                        heading_item("Effect"),
                        separator_item(),
                        command_item("YZ", "vertex.deform.taper.x.yz"),
                        command_item("Y", "vertex.deform.taper.x.y"),
                        command_item("Z", "vertex.deform.taper.x.z")
                    })),
                    submenu_item("Y", menu_definition("taper_y",{
                        heading_item("Effect"),
                        separator_item(),
                        command_item("XZ", "vertex.deform.taper.y.xz"),
                        command_item("X", "vertex.deform.taper.y.x"),
                        command_item("Z", "vertex.deform.taper.y.z")
                    })),
                    submenu_item("Z", menu_definition("taper_z",{
                        heading_item("Effect"),
                        separator_item(),
                        command_item("XY", "vertex.deform.taper.z.xy"),
                        command_item("X", "vertex.deform.taper.z.x"),
                        command_item("Y", "vertex.deform.taper.z.y")
                    }))
                })),
                submenu_item("Twist",
                    directions("vertex.deform.twist", false, false, false))
            }))
                               });
    }
    if (name == "edge") {
        return menu_definition(name, {
            heading_item("Edge Operations"),
            separator_item(),
            submenu_item("Move", directions("transform.move", true, true, false)),
            submenu_item("Rotate", directions("transform.rotate", true, false, false)),
            submenu_item("Scale", directions("transform.scale", false, false, true)),
            separator_item(),
            submenu_item("Extrude", directions("edge.extrude", true, true, false)),
            submenu_item("Cut", menu_definition("cut",{
                command_item("2", "edge.cut.2"),
                command_item("3", "edge.cut.3"),
                command_item("4", "edge.cut.4"),
                command_item("5", "edge.cut.5")
            })),
            command_item("Connect", "edge.connect", "C"),
            command_item("Bevel", "edge.bevel"),
            separator_item(),
            command_item("Dissolve", "edge.dissolve", "Bksp"),
            command_item("Collapse", "edge.collapse"),
            submenu_item("Hardness", menu_definition("hardness",{
                command_item("Hard", "edge.hardness.hard"),
                command_item("Soft", "edge.hardness.soft")
            })),
            separator_item(),
            command_item("Loop Cut", "edge.loop_cut")
                               });
    }
    if (name == "face") {
        std::vector<menu_item_t> material_items;
        for (const auto& [material_name, material] : state.mat) {
            material_items.push_back(command_item(
                material_name, "face.set_material." + std::to_string(material.id)));
        }
        return menu_definition(name, {
            heading_item("Face Operations"),
            separator_item(),
            submenu_item("Move", directions("transform.move", true, true, false)),
            submenu_item("Rotate", directions("transform.rotate", true, false, false)),
            submenu_item("Scale", directions("transform.scale", false, false, true)),
            separator_item(),
            submenu_item("Extrude", directions("face.extrude", true, true, false)),
            submenu_item("Extrude Region", directions("face.extrude_region", true, true, false)),
            submenu_item("Extract Region", directions("face.extract_region", true, true, false)),
            submenu_item("Flatten", menu_definition("flatten",{
                command_item("Normal", "face.flatten.normal"),
                command_item("X", "face.flatten.x"),
                command_item("Y", "face.flatten.y"),
                command_item("Z", "face.flatten.z")
            })),
            separator_item(),
            command_item("Inset", "face.inset"),
            command_item("Intrude", "face.intrude"),
            command_item("Bevel", "face.bevel"),
            command_item("Bridge", "face.bridge"),
            separator_item(),
            command_item("Mirror", "face.mirror"),
            command_item("Dissolve", "face.dissolve", "Bksp"),
            command_item("Collapse", "face.collapse"),
            command_item("Smooth", "face.smooth"),
            submenu_item("Set Material", menu_definition("face_material",
                std::move(material_items)))
                               });
    }
    if (name == "body") {
        return menu_definition(name, {
            heading_item("Object Operations"),
            separator_item(),
            submenu_item("Move", directions("transform.move", false, true, false)),
            submenu_item("Rotate", directions("transform.rotate", false, false, false)),
            submenu_item("Scale", directions("transform.scale", false, false, true)),
            submenu_item("Flip", menu_definition("body_flip",{
                command_item("X", "body.flip.x"),
                command_item("Y", "body.flip.y"),
                command_item("Z", "body.flip.z")
            })),
            separator_item(),
            command_item("Invert", "body.invert"),
            command_item("Tighten", "body.tighten"),
            command_item("Smooth", "body.smooth"),
            command_item("Combine", "body.combine"),
            command_item("Separate", "body.separate"),
            command_item("Cleanup", "body.cleanup"),
            command_item("Auto-Smooth", "body.auto_smooth"),
            separator_item(),
            submenu_item("Duplicate", directions("body.duplicate", false, true, false)),
            command_item("Delete", "body.delete", "Bksp")
                               });
    }
    return menu_definition(name, {
        command_item("Unavailable", "menu.unavailable")
                           });
}

void MeshEdge_io::set_info(std::string text) {
    info_ = std::move(text);
}

void MeshEdge_io::set_message(std::string text) {
    message_ = std::move(text);
}

void MeshEdge_io::clear_message() {
    message_.clear();
}

void MeshEdge_io::clear_menu_selection() {
    selected_menu_.reset();
    active_menu_.reset();
}

void MeshEdge_io::open_menu(const std::string& name, int x, int y, const st_t& state) {
    const menu_definition_t definition = make_menu_definition(name, state);
    active_menu_ = std::make_shared<menu_state_t>(
        MeshEdge_menu::menu(x, y, definition, width_, height_));
}

io_action_t MeshEdge_io::handle_menu_event(const SDL_Event& event) {
    if (!active_menu_) return {};
    if (event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_ESCAPE) {
        active_menu_.reset();
        selected_menu_.reset();
        return {};
    }

    menu_event_t menu_event;
    if (event.type == SDL_MOUSEMOTION) {
        menu_event.kind = menu_event_t::kind_t::motion;
        menu_event.x = event.motion.x;
        menu_event.y = event.motion.y;
    }
    else if (event.type == SDL_MOUSEBUTTONUP) {
        menu_event.kind = menu_event_t::kind_t::button_release;
        menu_event.x = event.button.x;
        menu_event.y = event.button.y;
        menu_event.button = static_cast<int>(event.button.button);
    }
    else {
        return {};
    }

    const menu_result_t result = MeshEdge_menu::handle_event(*active_menu_, menu_event);
    if (result.kind == menu_result_t::kind_t::submenu) {
        active_menu_ = result.menu;
    }
    else if (result.kind == menu_result_t::kind_t::action) {
        active_menu_.reset();
        selected_menu_.reset();
        if (const auto* action = std::get_if<std::string>(&result.action)) {
            return { io_action_kind_t::menu_command, *action };
        }
        throw std::logic_error("menu action is not a command string");
    }
    else if (result.kind == menu_result_t::kind_t::ignore) {
        const auto previous = active_menu_->previous;
        if (previous && event.type == SDL_MOUSEBUTTONUP) {
            const menu_result_t reactivated =
                MeshEdge_menu::reactivate(event.button.x, event.button.y, active_menu_);
            active_menu_ = reactivated.menu;
        }
        else {
            active_menu_.reset();
            selected_menu_.reset();
        }
    }
    return {};
}

io_action_t MeshEdge_io::handle_event(const SDL_Event& event, const st_t& state) {
    switch (event.type) {
    case SDL_QUIT:
        if (camera_dragging_) {
            camera_dragging_ = false;
            if (SDL_SetRelativeMouseMode(SDL_FALSE) != 0) {
                throw std::runtime_error(std::string("SDL_SetRelativeMouseMode failed: ") +
                                         SDL_GetError());
            }
        }
        return { io_action_kind_t::quit,{} };
    case SDL_KEYDOWN:
        if (active_menu_) {
            return handle_menu_event(event);
        }
        if (event.key.repeat == 0) {
            const Uint16 modifiers = event.key.keysym.mod;
            const bool control = (modifiers & KMOD_CTRL) != 0;
            const bool alt = (modifiers & KMOD_ALT) != 0;
            const bool shift = (modifiers & KMOD_SHIFT) != 0;
            if (alt && event.key.keysym.sym == SDLK_c) {
                return { io_action_kind_t::menu_command, "tools.save_bb" };
            }
            if (control && !alt && shift && event.key.keysym.sym == SDLK_i) {
                return { io_action_kind_t::menu_command, "select.inverse" };
            }
            if (control && !alt && !shift && event.key.keysym.sym == SDLK_a) {
                return { io_action_kind_t::menu_command, "select.all" };
            }
            if (control && event.key.keysym.sym == SDLK_o) {
                return { io_action_kind_t::menu_command, "file.open" };
            }
            if (control && event.key.keysym.sym == SDLK_n) {
                return { io_action_kind_t::menu_command, "file.new" };
            }
            if (control && event.key.keysym.sym == SDLK_l) {
                return { io_action_kind_t::menu_command, "file.merge" };
            }
            if (control && event.key.keysym.sym == SDLK_s) {
                return { io_action_kind_t::menu_command, "file.save" };
            }
            if (control && event.key.keysym.sym == SDLK_q) {
                return { io_action_kind_t::menu_command, "app.quit" };
            }
            if (control && event.key.keysym.sym == SDLK_z) {
                if ((modifiers & KMOD_ALT) != 0) {
                    return { io_action_kind_t::menu_command, "edit.undo" };
                }
                if ((modifiers & KMOD_SHIFT) != 0) {
                    return { io_action_kind_t::menu_command, "edit.redo" };
                }
                return { io_action_kind_t::menu_command, "edit.undo_toggle" };
            }
            if (event.key.keysym.sym == SDLK_d &&
                (modifiers & (KMOD_CTRL | KMOD_ALT)) == 0) {
                return { io_action_kind_t::menu_command, "edit.repeat" };
            }
            if (!control && !alt &&
                (event.key.keysym.sym == SDLK_PLUS ||
                 event.key.keysym.sym == SDLK_KP_PLUS ||
                 (shift && event.key.keysym.sym == SDLK_EQUALS))) {
                return { io_action_kind_t::menu_command, "select.more" };
            }
            if (!control && !alt && !shift &&
                (event.key.keysym.sym == SDLK_MINUS ||
                 event.key.keysym.sym == SDLK_KP_MINUS)) {
                return { io_action_kind_t::menu_command, "select.less" };
            }
            if (!control && !alt && !shift &&
                event.key.keysym.sym == SDLK_BACKSPACE) {
                if (state.selmode == "vertex") {
                    return { io_action_kind_t::menu_command, "vertex.collapse" };
                }
                if (state.selmode == "edge" || state.selmode == "face") {
                    return { io_action_kind_t::menu_command,
                             state.selmode + ".dissolve" };
                }
                if (state.selmode == "body") {
                    return { io_action_kind_t::menu_command, "body.delete" };
                }
            }
            if (!control && !alt && !shift) {
                if (event.key.keysym.sym >= SDLK_2 &&
                    event.key.keysym.sym <= SDLK_9) {
                    return { io_action_kind_t::menu_command,
                             "edge.cut." + std::to_string(
                                 event.key.keysym.sym - SDLK_0) };
                }
                if (event.key.keysym.sym == SDLK_0) {
                    return { io_action_kind_t::menu_command, "edge.cut.10" };
                }
                if (event.key.keysym.sym == SDLK_SPACE) {
                    return { io_action_kind_t::menu_command, "select.deselect" };
                }
                if (event.key.keysym.sym == SDLK_b) {
                    return { io_action_kind_t::menu_command, "select.mode.body" };
                }
                if (event.key.keysym.sym == SDLK_e) {
                    return { io_action_kind_t::menu_command, "select.mode.edge" };
                }
                if (event.key.keysym.sym == SDLK_f) {
                    return { io_action_kind_t::menu_command, "select.mode.face" };
                }
                if (event.key.keysym.sym == SDLK_i) {
                    return { io_action_kind_t::menu_command, "select.similar" };
                }
                if (event.key.keysym.sym == SDLK_l) {
                    return { io_action_kind_t::menu_command, "select.edge_loop" };
                }
                if (event.key.keysym.sym == SDLK_v) {
                    return { io_action_kind_t::menu_command, "select.mode.vertex" };
                }
                if (event.key.keysym.sym == SDLK_a) {
                    return { io_action_kind_t::menu_command, "view.aim" };
                }
                if (event.key.keysym.sym == SDLK_o) {
                    return { io_action_kind_t::menu_command, "view.ortho" };
                }
                if (event.key.keysym.sym == SDLK_p) {
                    return { io_action_kind_t::menu_command, "view.info" };
                }
                if (event.key.keysym.sym == SDLK_r) {
                    return { io_action_kind_t::menu_command, "view.reset" };
                }
                if (event.key.keysym.sym == SDLK_u) {
                    return { io_action_kind_t::menu_command, "view.flyaround" };
                }
                if (event.key.keysym.sym == SDLK_w) {
                    return { io_action_kind_t::menu_command, "view.wire" };
                }
                if (event.key.keysym.sym == SDLK_x) {
                    return { io_action_kind_t::menu_command, "view.along.x" };
                }
                if (event.key.keysym.sym == SDLK_y) {
                    return { io_action_kind_t::menu_command, "view.along.y" };
                }
                if (event.key.keysym.sym == SDLK_z) {
                    return { io_action_kind_t::menu_command, "view.along.z" };
                }
                if (event.key.keysym.sym == SDLK_TAB) {
                    return { io_action_kind_t::menu_command, "view.smooth" };
                }
            }
            if (!control && !alt && shift) {
                if (event.key.keysym.sym == SDLK_x) {
                    return { io_action_kind_t::menu_command, "view.along.negative_x" };
                }
                if (event.key.keysym.sym == SDLK_y) {
                    return { io_action_kind_t::menu_command, "view.along.negative_y" };
                }
                if (event.key.keysym.sym == SDLK_z) {
                    return { io_action_kind_t::menu_command, "view.along.negative_z" };
                }
            }
        }
        break;
    case SDL_WINDOWEVENT:
        if (event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED) {
            resize(event.window.data1, event.window.data2);
        }
        else if (event.window.event == SDL_WINDOWEVENT_FOCUS_LOST &&
                 camera_dragging_) {
            camera_dragging_ = false;
            if (SDL_SetRelativeMouseMode(SDL_FALSE) != 0) {
                throw std::runtime_error(std::string("SDL_SetRelativeMouseMode failed: ") +
                                         SDL_GetError());
            }
            return { io_action_kind_t::camera_stop,{} };
        }
        break;
    case SDL_MOUSEMOTION:
        if (camera_dragging_) {
            return { io_action_kind_t::camera_motion,{}, -1, -1,
                     event.motion.xrel, event.motion.yrel };
        }
        if (active_menu_) return handle_menu_event(event);
        break;
    case SDL_MOUSEWHEEL:
        if (!active_menu_) {
            int amount = event.wheel.y;
            if (event.wheel.direction == SDL_MOUSEWHEEL_FLIPPED) {
                amount = -amount;
            }
            if (amount != 0) {
                return { io_action_kind_t::camera_zoom,{}, -1, -1, 0, amount };
            }
        }
        break;
    case SDL_MOUSEBUTTONDOWN:
        if (event.button.button == SDL_BUTTON_MIDDLE && !active_menu_) {
            const int scene_top = LINE_HEIGHT + 7;
            const int scene_bottom = height_ - 4 * LINE_HEIGHT - 4;
            if (scene_top <= event.button.y && event.button.y < scene_bottom) {
                if (SDL_SetRelativeMouseMode(SDL_TRUE) != 0) {
                    throw std::runtime_error(
                        std::string("SDL_SetRelativeMouseMode failed: ") +
                        SDL_GetError());
                }
                camera_dragging_ = true;
                return { io_action_kind_t::camera_start,{} };
            }
        }
        break;
    case SDL_MOUSEBUTTONUP:
        if (event.button.button == SDL_BUTTON_MIDDLE && camera_dragging_) {
            camera_dragging_ = false;
            if (SDL_SetRelativeMouseMode(SDL_FALSE) != 0) {
                throw std::runtime_error(std::string("SDL_SetRelativeMouseMode failed: ") +
                                         SDL_GetError());
            }
            return { io_action_kind_t::camera_stop,{} };
        }
        if (active_menu_) return handle_menu_event(event);
        if (event.button.button == SDL_BUTTON_LEFT) {
            if (event.button.y <= LINE_HEIGHT + 6) {
                int left = menu_margin;
                for (size_t i = 0; i < menubar_.size(); ++i) {
                    const int item_width =
                        CHAR_WIDTH * (3 + static_cast<int>(menubar_[i].label.size()));
                    if (left <= event.button.x && event.button.x < left + item_width) {
                        selected_menu_ = i;
                        open_menu(menubar_[i].action, left, LINE_HEIGHT + 6, state);
                        return {};
                    }
                    left += item_width + CHAR_WIDTH * 3;
                }
            }
            return button_action(event.button.x, event.button.y, state);
        }
        if (event.button.button == SDL_BUTTON_RIGHT &&
            event.button.y > LINE_HEIGHT + 6 &&
            event.button.y < height_ - 4 * LINE_HEIGHT - 4) {
            selected_menu_.reset();
            const std::string context = state.sel.empty() ? "shape" : state.selmode;
            open_menu(context, event.button.x, event.button.y, state);
            return {};
        }
        break;
    default:
        break;
    }
    return {};
}

void MeshEdge_io::putback_event(const SDL_Event& event) {
    events_.push_front(event);
}

std::optional<SDL_Event> MeshEdge_io::get_event() {
    if (!events_.empty()) {
        const SDL_Event event = events_.front();
        events_.pop_front();
        return event;
    }

    SDL_Event event;
    if (SDL_PollEvent(&event) == 1) return event;
    return std::nullopt;
}

void MeshEdge_io::flush_events() {
    events_.clear();
    SDL_FlushEvents(SDL_FIRSTEVENT, SDL_LASTEVENT);
}

void MeshEdge_io::update(const st_t& state) {
    if (renderer_ == nullptr) throw std::logic_error("MeshEdge_io has not been initialized");

    set_color(renderer_, 48, 51, 56);
    if (SDL_RenderClear(renderer_) != 0) {
        throw std::runtime_error(std::string("SDL_RenderClear failed: ") + SDL_GetError());
    }

    draw_scene(state);
    draw_panel({ 0, 0, width_, LINE_HEIGHT + 6 }, false);
    draw_panel({ -1, height_ - 2 * LINE_HEIGHT, width_ + 2, 4 * LINE_HEIGHT + 1 }, false);
    draw_panel({ 6, height_ - 2 * LINE_HEIGHT + 5, width_ - 10, 2 * LINE_HEIGHT - 8 }, true);
    draw_panel({ -1, height_ - 4 * LINE_HEIGHT - 4, width_ + 2, 2 * LINE_HEIGHT + 3 }, false);

    int menu_x = menu_margin;
    for (size_t i = 0; i < menubar_.size(); ++i) {
        const int item_width = CHAR_WIDTH * (3 + static_cast<int>(menubar_[i].label.size()));
        if (selected_menu_ == i) draw_panel({ menu_x, 3, item_width, LINE_HEIGHT }, true);
        draw_text(menu_x + 4, 5, menubar_[i].label);
        menu_x += item_width + CHAR_WIDTH * 3;
    }

    for (const io_icon_t& icon : icons_) draw_icon(icon, state);

    set_color(renderer_, 20, 22, 24);
    draw_text(10, height_ - LINE_HEIGHT + 5, message_.empty() ? info_ : message_);
    if (active_menu_) draw_menu_tree(*active_menu_);
}

io_action_t MeshEdge_io::button_action(int x, int y, const st_t& state) {
    const int icon_y = height_ - 4 * LINE_HEIGHT - 2;
    if (icon_y <= y && y < icon_y + icon_size) {
        for (const io_icon_t& icon : icons_) {
            if (icon.x <= x && x < icon.x + icon_size) {
                if (icon.name == "vertex" || icon.name == "edge" ||
                    icon.name == "face" || icon.name == "body") {
                    return { io_action_kind_t::select_mode, icon.name };
                }
                if (icon.name == "groundplane") return { io_action_kind_t::toggle_view, "ground" };
                if (icon.name == "axes") return { io_action_kind_t::toggle_view, "axes" };
                if (icon.name == "wire") return { io_action_kind_t::toggle_view, "wire" };
                if (icon.name == "smooth") return { io_action_kind_t::toggle_view, "smooth" };
                if (icon.name == "perspective") return { io_action_kind_t::toggle_view, "ortho" };
            }
        }
    }
    const int scene_top = LINE_HEIGHT + 7;
    const int scene_bottom = height_ - 4 * LINE_HEIGHT - 4;
    if (scene_top <= y && y < scene_bottom) {
        const auto hit = pick_scene_item(x, y, state, width_, height_);
        if (hit) {
            return { io_action_kind_t::select_item,{}, hit->shape_id, hit->item_id };
        }
    }
    return {};
}

void MeshEdge_io::draw_scene(const st_t& state) {
    const int top = LINE_HEIGHT + 7;
    const int bottom = height_ - 4 * LINE_HEIGHT - 4;
    const SDL_Rect viewport{ 0, top, width_, std::max(0, bottom - top) };
    if (viewport.w <= 0 || viewport.h <= 0) return;
    if (SDL_RenderSetClipRect(renderer_, &viewport) != 0) {
        throw std::runtime_error(std::string("SDL_RenderSetClipRect failed: ") + SDL_GetError());
    }

    const glm::mat4 projection =
        MeshEdge_view::projection(state, viewport.w, viewport.h);
    const glm::mat4 view =
        MeshEdge_view::model_transformations(state, viewport.w, viewport.h);
    const glm::mat4 view_projection = projection * view;

    const auto draw_world_line = [&](const glm::mat4& transform,
                                     const glm::vec3& start,
                                     const glm::vec3& end,
                                     const SDL_Color& color) {
                                         const auto first = project_point(transform, start, viewport);
                                         const auto second = project_point(transform, end, viewport);
                                         if (!first || !second) return;
                                         set_color(renderer_, color.r, color.g, color.b);
                                         draw_line(renderer_, first->x, first->y, second->x, second->y);
        };

    if (state.opts.ground) {
        const SDL_Color grid{ 76, 80, 85, SDL_ALPHA_OPAQUE };
        for (int coordinate = -10; coordinate <= 10; ++coordinate) {
            if (coordinate == 0) continue;
            draw_world_line(view_projection, { -10.0f, 0.0f, static_cast<float>(coordinate) },
                            { 10.0f, 0.0f, static_cast<float>(coordinate) }, grid);
            draw_world_line(view_projection, { static_cast<float>(coordinate), 0.0f, -10.0f },
                            { static_cast<float>(coordinate), 0.0f, 10.0f }, grid);
        }
    }

    std::vector<Triangle> triangles;
    std::vector<line_t> lines;
    std::vector<projected_point_t> selected_vertices;

    for (const auto& [shape_id, shape] : state.shapes) {
        const glm::mat4 transform = view_projection * shape.matrix;
        std::map<int, glm::vec3> world_positions;
        std::map<int, std::optional<projected_point_t>> screen_positions;
        for (const auto& [vertex_id, vertex] : shape.sh.vs) {
            const glm::vec4 world = shape.matrix * glm::vec4(vertex.pos, 1.0f);
            if (std::abs(world.w) <= 1.0e-6f) continue;
            const glm::vec3 position = glm::vec3(world) / world.w;
            world_positions.emplace(vertex_id, position);
            screen_positions.emplace(vertex_id,
                                     project_point(transform, vertex.pos, viewport));
        }

        std::map<int, std::vector<int>> face_vertices_by_id;
        std::map<int, glm::vec3> face_normals;
        std::map<int, std::map<int, std::vector<int>>> soft_face_adjacency;
        for (const auto& [face_id, face] : shape.sh.fs) {
            std::vector<int> face_vertices =
                ordered_face_vertices(face_id, shape.sh);
            face_vertices_by_id.emplace(face_id, face_vertices);
            if (face_vertices.size() < 3) continue;

            const auto first = world_positions.find(face_vertices[0]);
            const auto second = world_positions.find(face_vertices[1]);
            const auto third = world_positions.find(face_vertices[2]);
            if (first == world_positions.end() || second == world_positions.end() ||
                third == world_positions.end()) {
                continue;
            }
            const glm::vec3 normal =
                glm::cross(second->second - first->second, third->second - first->second);
            const float length = glm::length(normal);
            if (length <= 1.0e-6f) continue;
            face_normals.emplace(face_id, normal / length);
            for (int vertex_id : face_vertices) {
                soft_face_adjacency[vertex_id][face_id];
            }
        }

        std::map<std::pair<int, int>, glm::vec3> smooth_corner_normals;
        if (state.opts.smooth) {
            for (const auto& [edge_id, edge] : shape.sh.es) {
                if (shape.sh.he.count(edge_id) != 0 ||
                    face_normals.count(edge.lf) == 0 ||
                    face_normals.count(edge.rf) == 0) {
                    continue;
                }
                for (int vertex_id : { edge.vs, edge.ve }) {
                    soft_face_adjacency[vertex_id][edge.lf].push_back(edge.rf);
                    soft_face_adjacency[vertex_id][edge.rf].push_back(edge.lf);
                }
            }

            for (const auto& [vertex_id, adjacent_faces] : soft_face_adjacency) {
                for (const auto& [face_id, neighbors] : adjacent_faces) {
                    std::set<int> reached;
                    std::vector<int> pending{ face_id };
                    glm::vec3 normal_sum(0.0f);
                    while (!pending.empty()) {
                        const int current = pending.back();
                        pending.pop_back();
                        if (!reached.insert(current).second) continue;
                        normal_sum += face_normals.at(current);
                        const auto current_neighbors = adjacent_faces.find(current);
                        if (current_neighbors == adjacent_faces.end()) continue;
                        pending.insert(pending.end(), current_neighbors->second.begin(),
                                       current_neighbors->second.end());
                    }
                    const float length = glm::length(normal_sum);
                    smooth_corner_normals.emplace(
                        std::make_pair(face_id, vertex_id),
                        length <= 1.0e-6f
                        ? face_normals.at(face_id)
                        : normal_sum / length);
                }
            }
        }

        const bool selected_body =
            state.selmode == "body" && selection_contains(state, shape_id, 0);
        std::set<int> selected_faces;
        if (state.selmode == "face") {
            for (const selection_item_t& selection : state.sel) {
                if (selection.first == shape_id) selected_faces = selection.second;
            }
        }

        if (!state.opts.wire || state.opts.smooth) {
            for (const auto& [face_id, face] : shape.sh.fs) {
                const std::vector<int>& face_vertices =
                    face_vertices_by_id.at(face_id);
                if (face_vertices.size() < 3) continue;

                std::vector<projected_point_t> projected;
                projected.reserve(face_vertices.size());
                bool visible = true;
                for (int vertex_id : face_vertices) {
                    const auto point = screen_positions.find(vertex_id);
                    if (point == screen_positions.end() || !point->second ||
                        world_positions.count(vertex_id) == 0) {
                        visible = false;
                        break;
                    }
                    projected.push_back(*point->second);
                }
                if (!visible) continue;

                const auto face_normal = face_normals.find(face_id);
                if (face_normal == face_normals.end()) continue;

                glm::vec3 base_color(0.68f);
                for (const auto& [material_name, material] : state.mat) {
                    (void)material_name;
                    if (material.id == face.mat) {
                        base_color = material.diffuse;
                        break;
                    }
                }
                const bool selected_face = selected_body || selected_faces.count(face_id) != 0;
                if (selected_body) {
                    base_color = glm::mix(base_color, glm::vec3(1.0f, 0.58f, 0.12f), 0.55f);
                }
                else if (selected_face) {
                    base_color = glm::mix(base_color, glm::vec3(1.0f, 0.58f, 0.12f), 0.12f);
                }
                const glm::vec3 light = glm::normalize(glm::vec3(-0.4f, 0.8f, 0.6f));

                for (size_t corner = 1; corner + 1 < projected.size(); ++corner) {
                    const projected_point_t points[] = {
                        projected[0], projected[corner], projected[corner + 1]
                    };
                    Triangle triangle{};
                    triangle.depth =
                        (points[0].depth + points[1].depth + points[2].depth) / 3.0f;
                    for (size_t i = 0; i < 3; ++i) {
                        triangle.vertices[i].position = {
                            static_cast<float>(points[i].x),
                            static_cast<float>(points[i].y)
                        };
                        const size_t face_corner =
                            i == 0 ? 0 : (i == 1 ? corner : corner + 1);
                        const glm::vec3& normal = state.opts.smooth
                            ? smooth_corner_normals.at(
                                std::make_pair(face_id, face_vertices[face_corner]))
                            : face_normal->second;
                        const float brightness =
                            0.28f + 0.72f * std::abs(glm::dot(normal, light));
                        triangle.vertices[i].color =
                            to_sdl_color(base_color * brightness);
                        triangle.vertices[i].tex_coord = { 0.0f, 0.0f };
                    }
                    triangles.push_back(std::move(triangle));
                }
            }
        }

        for (const auto& [edge_id, edge] : shape.sh.es) {
            const auto start = screen_positions.find(edge.vs);
            const auto end = screen_positions.find(edge.ve);
            if (start == screen_positions.end() || end == screen_positions.end() ||
                !start->second || !end->second) {
                continue;
            }

            const bool selected_edge =
                state.selmode == "edge" && selection_contains(state, shape_id, edge_id);
            if (state.opts.smooth && !selected_edge) continue;
            const bool adjacent_to_selected_face =
                selected_faces.count(edge.lf) != 0 || selected_faces.count(edge.rf) != 0;
            const SDL_Color edge_color =
                selected_edge || adjacent_to_selected_face
                ? SDL_Color{ 255, 170, 45, SDL_ALPHA_OPAQUE }
                : (selected_body
                   ? SDL_Color{ 50, 37, 28, SDL_ALPHA_OPAQUE }
            : SDL_Color{ 28, 31, 35, SDL_ALPHA_OPAQUE });
            lines.push_back({ *start->second, *end->second, edge_color });
        }

        if (state.selmode == "vertex") {
            for (const selection_item_t& selection : state.sel) {
                if (selection.first != shape_id) continue;
                for (int vertex_id : selection.second) {
                    const auto point = screen_positions.find(vertex_id);
                    if (point == screen_positions.end() || !point->second) continue;
                    selected_vertices.push_back(*point->second);
                }
            }
        }
    }

    if (!triangles.empty()) {
        std::stable_sort(triangles.begin(), triangles.end(),
                         [](const Triangle& left, const Triangle& right) {
                             return left.depth > right.depth;
                         });
        if (triangles.size() > static_cast<size_t>(std::numeric_limits<int>::max() / 3)) {
            throw std::length_error("scene contains too many triangles to render");
        }
        std::vector<SDL_Vertex> vertices;
        vertices.reserve(triangles.size() * 3);
        for (const Triangle& triangle : triangles) {
            vertices.insert(vertices.end(), triangle.vertices.begin(), triangle.vertices.end());
        }
        if (SDL_RenderGeometry(renderer_, nullptr, vertices.data(),
                               static_cast<int>(vertices.size()), nullptr, 0) != 0) {
            throw std::runtime_error(std::string("SDL_RenderGeometry failed: ") + SDL_GetError());
        }
    }

    for (const line_t& line : lines) {
        set_color(renderer_, line.color.r, line.color.g, line.color.b);
        draw_line(renderer_, line.start.x, line.start.y, line.end.x, line.end.y);
    }
    set_color(renderer_, 255, 190, 65);
    for (const projected_point_t& point : selected_vertices) {
        draw_line(renderer_, point.x - 3, point.y, point.x + 3, point.y);
        draw_line(renderer_, point.x, point.y - 3, point.x, point.y + 3);
    }
    //Axis drawing RED GREEN BLUE
    if (state.opts.axes) {
        draw_world_line(view_projection, { 0.0f, 0.0f, 0.0f }, { AXIS_LENGTH.x, 0.0f, 0.0f },
                        { 235, 70, 65, SDL_ALPHA_OPAQUE });
        draw_world_line(view_projection, { 0.0f, 0.0f, 0.0f }, { 0.0f, AXIS_LENGTH.y, 0.0f },
                        { 80, 220, 100, SDL_ALPHA_OPAQUE });
        draw_world_line(view_projection, { 0.0f, 0.0f, 0.0f }, { 0.0f, 0.0f, AXIS_LENGTH.z },
                        { 80, 145, 245, SDL_ALPHA_OPAQUE });
    }

    if (SDL_RenderSetClipRect(renderer_, nullptr) != 0) {
        throw std::runtime_error(std::string("SDL_RenderSetClipRect failed: ") + SDL_GetError());
    }
}

void MeshEdge_io::draw(const st_t& state, SDL_Window* window, SDL_GLContext context) {
    // Set up OpenGL viewport and clear buffers
    glViewport(0, 0, width_, height_);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // Get current model-view-projection matrix
    glm::mat4 view_projection = view_projection_matrix;

    // Draw the scene
    draw_scene(state);
}

void MeshEdge_io::draw_panel(const SDL_Rect& rect, bool raised) {
    SDL_Rect fill = rect;
    fill.x = std::max(0, fill.x);
    fill.y = std::max(0, fill.y);
    fill.w = std::min(width_ - fill.x, rect.w);
    fill.h = std::min(height_ - fill.y, rect.h);
    if (fill.w <= 0 || fill.h <= 0) return;

    set_color(renderer_, 112, 115, 120);
    fill_rect(renderer_, fill);

    const auto light = raised ? SDL_Color{ 220, 222, 225, SDL_ALPHA_OPAQUE }
    : SDL_Color{ 58, 60, 64, SDL_ALPHA_OPAQUE };
    const auto dark = raised ? SDL_Color{ 58, 60, 64, SDL_ALPHA_OPAQUE }
    : SDL_Color{ 220, 222, 225, SDL_ALPHA_OPAQUE };
    set_color(renderer_, light.r, light.g, light.b);
    draw_line(renderer_, fill.x, fill.y, fill.x + fill.w - 1, fill.y);
    draw_line(renderer_, fill.x, fill.y, fill.x, fill.y + fill.h - 1);
    set_color(renderer_, dark.r, dark.g, dark.b);
    draw_line(renderer_, fill.x, fill.y + fill.h - 1, fill.x + fill.w - 1, fill.y + fill.h - 1);
    draw_line(renderer_, fill.x + fill.w - 1, fill.y, fill.x + fill.w - 1, fill.y + fill.h - 1);
}

void MeshEdge_io::draw_text(int x, int y, const std::string& text) {
    for (char value : text) {
        const std::array<Uint8, 7> rows = glyph(value);
        for (int row = 0; row < 7; ++row) {
            for (int column = 0; column < 5; ++column) {
                if ((rows[row] & (1u << (4 - column))) == 0) continue;
                if (SDL_RenderDrawPoint(renderer_, x + column, y + row) != 0) {
                    throw std::runtime_error(std::string("SDL_RenderDrawPoint failed: ") + SDL_GetError());
                }
            }
        }
        x += 6;
        if (x >= width_) break;
    }
}

void MeshEdge_io::draw_icon(const io_icon_t& icon, const st_t& state) {
    const int y = height_ - 4 * LINE_HEIGHT - 2;
    const bool selected =
        (icon.name == state.selmode) ||
        (icon.name == "groundplane" && state.opts.ground) ||
        (icon.name == "axes" && state.opts.axes) ||
        (icon.name == "wire" && state.opts.wire) ||
        (icon.name == "smooth" && state.opts.smooth) ||
        (icon.name == "perspective" && !state.opts.ortho);
    draw_panel({ icon.x, y, icon_size, icon_size }, !selected);

    const auto texture = icon_textures_.find(icon.name);
    if (texture == icon_textures_.end()) {
        throw std::logic_error("Missing SDL texture for icon: " + icon.name);
    }
    const SDL_Rect source{ 1, 1, icon_size - 2, icon_size - 2 };
    const SDL_Rect destination{ icon.x + 1, y + 1, icon_size - 2, icon_size - 2 };
    if (SDL_RenderCopy(renderer_, texture->second.get(), &source, &destination) != 0) {
        throw std::runtime_error(std::string("SDL_RenderCopy failed for icon ") +
                                 icon.name + ": " + SDL_GetError());
    }
}

void MeshEdge_io::draw_menu_tree(const menu_state_t& menu) {
    if (menu.previous) draw_menu_tree(*menu.previous);
    draw_menu(menu);
}

void MeshEdge_io::draw_menu(const menu_state_t& menu) {
    if (!menu.menu) throw std::logic_error("active menu has no definition");

    SDL_Rect bounds{ menu.xleft, menu.ytop, menu.width, menu.height + LINE_HEIGHT / 3 };
    set_color(renderer_, 205, 205, 205);
    fill_rect(renderer_, bounds);
    set_color(renderer_, 45, 45, 45);
    if (SDL_RenderDrawRect(renderer_, &bounds) != 0) {
        throw std::runtime_error(std::string("SDL_RenderDrawRect failed: ") + SDL_GetError());
    }

    for (size_t i = 0; i < menu.menu->items.size(); ++i) {
        const menu_item_t& item = menu.menu->items[i];
        const int row_y = menu.ytop + static_cast<int>(i) * LINE_HEIGHT;
        if (item.separator) {
            set_color(renderer_, 120, 120, 120);
            draw_line(renderer_, menu.xleft + 3, row_y + LINE_HEIGHT / 2,
                      menu.xleft + menu.width - 4, row_y + LINE_HEIGHT / 2);
            continue;
        }

        const bool selected = menu.selected_item && *menu.selected_item == i;
        if (selected) {
            SDL_Rect highlight{ menu.xleft + 1, row_y, menu.width - 2, LINE_HEIGHT };
            set_color(renderer_, 60, 105, 160);
            fill_rect(renderer_, highlight);
        }

        set_color(renderer_, selected ? 255 : 25, selected ? 255 : 25,
                  selected ? 255 : 25);
        draw_text(menu.xleft + 3 * CHAR_WIDTH, row_y + 5, item.label);
        if (!item.secondary_label.empty()) {
            const int shortcut_x =
                menu.xleft + menu.shortcut * CHAR_WIDTH;
            draw_text(shortcut_x, row_y + 5, item.secondary_label);
        }
        if (item.submenu || item.wrapped_action) {
            draw_text(menu.xleft + menu.width - 2 * CHAR_WIDTH, row_y + 5, ">");
        }
    }
}

MeshEdge_io::icon_texture_ptr_t MeshEdge_io::load_icon_texture(const std::string& name) {
    std::unique_ptr<char, decltype(&SDL_free)> base_path(SDL_GetBasePath(), &SDL_free);
    if (!base_path) {
        throw std::runtime_error(std::string("SDL_GetBasePath failed: ") + SDL_GetError());
    }

    const std::filesystem::path file =
        std::filesystem::path(base_path.get()) / "icons" / (name + ".bmp");
    std::unique_ptr<SDL_Surface, decltype(&SDL_FreeSurface)> surface(
        SDL_LoadBMP(file.string().c_str()), &SDL_FreeSurface);
    if (!surface) {
        throw std::runtime_error("Unable to load icon " + file.string() + ": " + SDL_GetError());
    }

    std::unique_ptr<SDL_Texture, decltype(&SDL_DestroyTexture)> texture(
        SDL_CreateTextureFromSurface(renderer_, surface.get()), &SDL_DestroyTexture);
    if (!texture) {
        throw std::runtime_error("Unable to create texture for icon " + file.string() +
                                 ": " + SDL_GetError());
    }
    if (SDL_SetTextureBlendMode(texture.get(), SDL_BLENDMODE_NONE) != 0) {
        throw std::runtime_error("Unable to set blend mode for icon " + file.string() +
                                 ": " + SDL_GetError());
    }
    return texture;
}