// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge.h"
#include "e3d_obj.h"
#include "e3d_tds.h"
#include "e3d_rib.h"
#include "MeshEdge_ff_wings.h"
#include "MeshEdge_align.h"
#include "MeshEdge_body.h"
#include "MeshEdge_deform.h"
#include "MeshEdge_edge.h"
#include "MeshEdge_extrude_edge.h"
#include "MeshEdge_face_cmd.h"
#include "MeshEdge_io.h"
#include "MeshEdge_move.h"
#include "MeshEdge_material.h"
#include "MeshEdge_magnet.h"
#include "MeshEdge_objects.h"
#include "MeshEdge_rotate.h"
#include "MeshEdge_shape.h"
#include "MeshEdge_scale.h"
#include "MeshEdge_undo.h"
#include "MeshEdge_sel.h"
#include "MeshEdge_shapes.h"
#include "MeshEdge_subdiv.h"
#include "MeshEdge_view.h"
#include "MeshEdge_vertex_cmd.h"
#include "MeshEdge_vertex.h"
#include "MeshEdge_we.h"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <SDL.h>
#include <SDL_syswm.h>
#include <objbase.h>
#include <shobjidl.h>
#include <wrl/client.h>

 // ============================================================================
 // File operation helper functions
 // ============================================================================

 /**
  * Create a new empty model with default cube
  */
void file_new(st_t& state, const char* title) {
    // Clear all shapes and selection
    state.shapes.clear();
    state.hidden.clear();
    state.faces.clear();
    state.sel.clear();
    state.ssel.clear();
    state.hsel.clear();
    state.file = "new";
    state.saved = false;
    state.drag = "undefined";

    // Create default cube
    try {
        state = MeshEdge_shapes::cube(state);
    }
    catch (const std::exception& error) {
        throw std::runtime_error("Failed to create new model: " + std::string(error.what()));
    }
}

struct input_dialog_state_t {
    std::wstring prompt;
    std::wstring initial_value;
    std::wstring value;
    HWND edit = nullptr;
    bool accepted = false;
    bool creation_failed = false;
};

constexpr wchar_t input_dialog_class_name[] = L"WingsObjectInputDialog";
constexpr int input_dialog_ok_id = IDOK;
constexpr int input_dialog_cancel_id = IDCANCEL;
constexpr int input_dialog_edit_id = 1003;
#define MESHEDGE_STRINGIFY_INNER(value) #value
#define MESHEDGE_STRINGIFY(value) MESHEDGE_STRINGIFY_INNER(value)
constexpr char MeshEdge_version_text[] = MESHEDGE_STRINGIFY(MESHEDGE_VERSION);
#undef MESHEDGE_STRINGIFY
#undef MESHEDGE_STRINGIFY_INNER

LRESULT CALLBACK input_dialog_window_proc(HWND window, UINT message,
                                          WPARAM wparam, LPARAM lparam) {
    if (message == WM_NCCREATE) {
        const auto* create = reinterpret_cast<const CREATESTRUCTW*>(lparam);
        SetWindowLongPtrW(window, GWLP_USERDATA,
                          reinterpret_cast<LONG_PTR>(create->lpCreateParams));
    }

    auto* state = reinterpret_cast<input_dialog_state_t*>(
        GetWindowLongPtrW(window, GWLP_USERDATA));
    if (message == WM_CREATE && state) {
        const HFONT font = reinterpret_cast<HFONT>(GetStockObject(DEFAULT_GUI_FONT));
        const HWND prompt = CreateWindowExW(0, L"STATIC", state->prompt.c_str(),
                                            WS_CHILD | WS_VISIBLE, 14, 14, 390, 22, window, nullptr,
                                            GetModuleHandleW(nullptr), nullptr);
        state->edit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT",
                                      state->initial_value.c_str(),
                                      WS_CHILD | WS_VISIBLE | WS_TABSTOP | ES_AUTOHSCROLL,
                                      14, 42, 390, 25, window,
                                      reinterpret_cast<HMENU>(static_cast<INT_PTR>(input_dialog_edit_id)),
                                      GetModuleHandleW(nullptr), nullptr);
        const HWND accept = CreateWindowExW(0, L"BUTTON", L"OK",
                                            WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_DEFPUSHBUTTON,
                                            226, 86, 84, 27, window,
                                            reinterpret_cast<HMENU>(static_cast<INT_PTR>(input_dialog_ok_id)),
                                            GetModuleHandleW(nullptr), nullptr);
        const HWND cancel = CreateWindowExW(0, L"BUTTON", L"Cancel",
                                            WS_CHILD | WS_VISIBLE | WS_TABSTOP,
                                            320, 86, 84, 27, window,
                                            reinterpret_cast<HMENU>(static_cast<INT_PTR>(input_dialog_cancel_id)),
                                            GetModuleHandleW(nullptr), nullptr);
        if (!prompt || !state->edit || !accept || !cancel) {
            state->creation_failed = true;
            return -1;
        }
        SendMessageW(prompt, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        SendMessageW(state->edit, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        SendMessageW(accept, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        SendMessageW(cancel, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        SendMessageW(state->edit, EM_SETSEL, 0, -1);
        SetFocus(state->edit);
        return 0;
    }
    if (message == WM_COMMAND && state) {
        const int command_id = LOWORD(wparam);
        if (command_id == input_dialog_ok_id) {
            const int length = GetWindowTextLengthW(state->edit);
            std::wstring value(static_cast<size_t>(length) + 1, L'\0');
            const int copied = GetWindowTextW(state->edit, value.data(), length + 1);
            value.resize(static_cast<size_t>(copied));
            state->value = std::move(value);
            state->accepted = true;
            DestroyWindow(window);
            return 0;
        }
        if (command_id == input_dialog_cancel_id) {
            DestroyWindow(window);
            return 0;
        }
    }
    if (message == WM_CLOSE) {
        DestroyWindow(window);
        return 0;
    }
    if (message == WM_NCDESTROY) {
        SetWindowLongPtrW(window, GWLP_USERDATA, 0);
    }
    return DefWindowProcW(window, message, wparam, lparam);
}

std::wstring utf8_to_wide(const std::string& value) {
    if (value.empty()) return {};
    const int size = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
                                         value.data(), static_cast<int>(value.size()), nullptr, 0);
    if (size == 0) throw std::invalid_argument("invalid UTF-8 object name");
    std::wstring result(static_cast<size_t>(size), L'\0');
    if (MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, value.data(),
                            static_cast<int>(value.size()), result.data(), size) == 0) {
        throw std::runtime_error("could not convert object name to UTF-16");
    }
    return result;
}

std::string wide_to_utf8(const std::wstring& value) {
    if (value.empty()) return {};
    const int size = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS,
                                         value.data(), static_cast<int>(value.size()), nullptr, 0, nullptr, nullptr);
    if (size == 0) throw std::runtime_error("could not convert object name to UTF-8");
    std::string result(static_cast<size_t>(size), '\0');
    if (WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, value.data(),
                            static_cast<int>(value.size()), result.data(), size, nullptr, nullptr) == 0) {
        throw std::runtime_error("could not convert object name to UTF-8");
    }
    return result;
}

std::optional<std::string> input_dialog(SDL_Window* window, const char* title,
                                        const char* prompt,
                                        const std::string& default_value) {
    const HINSTANCE instance = GetModuleHandleW(nullptr);
    WNDCLASSEXW window_class{};
    window_class.cbSize = sizeof(window_class);
    window_class.lpfnWndProc = input_dialog_window_proc;
    window_class.hInstance = instance;
    window_class.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    window_class.hbrBackground = reinterpret_cast<HBRUSH>(COLOR_BTNFACE + 1);
    window_class.lpszClassName = input_dialog_class_name;
    if (!RegisterClassExW(&window_class) &&
        GetLastError() != ERROR_CLASS_ALREADY_EXISTS) {
        throw std::runtime_error("could not register input dialog window class");
    }

    HWND owner = nullptr;
    SDL_SysWMinfo window_info{};
    SDL_VERSION(&window_info.version);
    if (window && SDL_GetWindowWMInfo(window, &window_info) == SDL_TRUE &&
        window_info.subsystem == SDL_SYSWM_WINDOWS) {
        owner = window_info.info.win.window;
    }

    input_dialog_state_t state{
        utf8_to_wide(prompt),
        utf8_to_wide(default_value)
    };
    struct owner_guard_t {
        HWND owner;
        bool disabled;
        ~owner_guard_t() {
            if (disabled && IsWindow(owner)) {
                EnableWindow(owner, TRUE);
                SetForegroundWindow(owner);
            }
        }
    } owner_guard{ owner, owner && IsWindowEnabled(owner) };
    if (owner_guard.disabled) EnableWindow(owner, FALSE);

    HWND dialog = CreateWindowExW(WS_EX_DLGMODALFRAME, input_dialog_class_name,
                                  utf8_to_wide(title).c_str(), WS_POPUP | WS_CAPTION | WS_SYSMENU,
                                  CW_USEDEFAULT, CW_USEDEFAULT, 420, 155, owner, nullptr, instance, &state);
    if (!dialog) throw std::runtime_error("could not create input dialog");
    struct dialog_guard_t {
        HWND window;
        ~dialog_guard_t() {
            if (IsWindow(window)) DestroyWindow(window);
        }
    } dialog_guard{ dialog };

    RECT bounds{};
    if (owner && GetWindowRect(owner, &bounds)) {
        const int x = bounds.left + ((bounds.right - bounds.left) - 420) / 2;
        const int y = bounds.top + ((bounds.bottom - bounds.top) - 155) / 2;
        if (!SetWindowPos(dialog, HWND_TOP, x, y, 420, 155, SWP_SHOWWINDOW)) {
            throw std::runtime_error("could not position input dialog");
        }
    }
    else {
        ShowWindow(dialog, SW_SHOWNORMAL);
    }
    UpdateWindow(dialog);
    SetFocus(state.edit);

    MSG event{};
    while (IsWindow(dialog)) {
        const BOOL result = GetMessageW(&event, nullptr, 0, 0);
        if (result == -1) throw std::runtime_error("input dialog message loop failed");
        if (result == 0) {
            PostQuitMessage(static_cast<int>(event.wParam));
            break;
        }
        if (!IsDialogMessageW(dialog, &event)) {
            TranslateMessage(&event);
            DispatchMessageW(&event);
        }
    }
    if (state.creation_failed) {
        throw std::runtime_error("could not create input dialog controls");
    }
    if (!state.accepted) return std::nullopt;
    return wide_to_utf8(state.value);
}

/**
 * Open an OBJ file and load it into the state
 */
void file_open(const char* filename, st_t& state, MeshEdge_io& io) {
    try {
        auto destroy_imported_file = [](e3d_file_t* file) {
            if (!file) return;
            for (e3d_object_t& object : file->objs) {
                delete object.obj;
                object.obj = nullptr;
            }
            delete file;
            };
        auto [success, imported] = e3d_obj::import(filename);
        std::unique_ptr<e3d_file_t, decltype(destroy_imported_file)> file(
            imported, destroy_imported_file);
        if (!success || !file) {
            throw std::runtime_error("Failed to open OBJ file: " + std::string(filename));
        }

        if (file->objs.empty()) {
            throw std::invalid_argument("OBJ file contains no objects");
        }
        const e3d_object_t& object = file->objs.front();
        if (object.v.empty() || object.f.empty()) {
            throw std::invalid_argument("OBJ file contains no polygon mesh");
        }

        faces_t faces;
        faces.reserve(object.f.size());
        for (const e3d_face_t& face : object.f) {
            if (face.vs.size() < 3) {
                throw std::invalid_argument("OBJ face contains fewer than three vertices");
            }
            const int material = face.mat.empty() ? MAT_DEFAULT : face.mat.front();
            faces.emplace_back(material, face.vs);
        }

        const we_t mesh = MeshEdge_we::build(faces, object.v);
        st_t loaded;
        std::string shape_name = object.name;
        if (shape_name.empty()) {
            shape_name = std::filesystem::path(filename).stem().string();
        }
        loaded = MeshEdge_shape::new_shape(shape_name, mesh, loaded);
        loaded.selmode = "body";
        loaded.sel.emplace_back(loaded.onext - 1, std::set<int>{ 0 });
        loaded.file = filename;
        loaded.saved = false;
        state = std::move(loaded);
    }
    catch (const std::exception& error) {
        io.set_message("Failed to open file: " + std::string(error.what()));
        throw;
    }
}

/**
 * Convert our shape_t to e3d_object_t for saving
 */
e3d_mesh_t convert_shape_to_e3d(const shape_t& shape,
                                const std::map<int, int>& material_indices) {
    e3d_mesh_t result{};
    result.name = shape.name;
    result.type = "polygon";
    result.matrix = shape.matrix;

    std::map<int, int> vertex_indices;
    for (const auto& [id, v] : shape.sh.vs) {
        vertex_indices.emplace(id, static_cast<int>(result.vs.size()));
        result.vs.push_back(v.pos);
    }

    for (const auto& [id, e] : shape.sh.es) {
        e3d_edge_t ee{};
        ee.edge = id;
        ee.v1 = vertex_indices.at(e.vs);
        ee.v2 = vertex_indices.at(e.ve);
        result.es.push_back(ee);
    }

    for (const auto& [face_id, face] : shape.sh.fs) {
        e3d_face_t converted{};
        converted.face = face_id;
        converted.vis = -1;
        const auto material = material_indices.find(face.mat);
        if (material != material_indices.end()) {
            converted.mat.push_back(material->second);
        }
        for (int vertex_id : MeshEdge_face_cmd::ordered_face_vertices(face_id, shape.sh)) {
            converted.vs.push_back(vertex_indices.at(vertex_id));
        }
        result.fs.push_back(std::move(converted));
    }

    for (int he_id : shape.sh.he) {
        e3d_he_t heh{};
        heh.he = he_id;
        result.hehs.push_back(heh);
    }

    return result;
}

struct export_model_t {
    e3d_file_t file;
    std::vector<std::unique_ptr<e3d_mesh_t>> mesh_storage;
};

export_model_t make_export_model(const st_t& state) {
    export_model_t model;
    model.file.creator = "Wings 3D C++";
    model.mesh_storage.reserve(state.shapes.size());

    std::map<int, int> material_indices;
    for (const auto& [name, material] : state.mat) {
        e3d_material_t exported{};
        exported.name = name;
        exported.ambient = material.ambient;
        exported.diffuse = material.diffuse;
        exported.specular = material.specular;
        exported.shininess = material.shininess;
        exported.opacity = material.opacity;
        exported.twosided = material.twosided;
        material_indices.emplace(material.id, static_cast<int>(model.file.mat.size()));
        model.file.mat.push_back(std::move(exported));
    }

    for (const auto& [shape_id, shape] : state.shapes) {
        (void)shape_id;
        e3d_object_t object{};
        object.name = shape.name;
        model.mesh_storage.push_back(std::make_unique<e3d_mesh_t>(
            convert_shape_to_e3d(shape, material_indices)));
        object.obj = model.mesh_storage.back().get();
        model.file.objs.push_back(std::move(object));
    }
    return model;
}

/**
 * Save the current state as a 3DS file
 */
void file_save(const char* filename, st_t& state, MeshEdge_io& io) {
    try {
        if (!filename || filename[0] == '\0') {
            throw std::invalid_argument("empty filename");
        }
        std::string extension = std::filesystem::path(filename).extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (extension == ".wings") {
            MeshEdge_ff_wings::export_file(filename, state);
        }
        else if (extension == ".obj" || extension == ".3ds") {
            export_model_t model = make_export_model(state);
            if (extension == ".obj") {
                const auto result = e3d_obj::export_file(filename, &model.file);
                if (!result.first) throw std::runtime_error(result.second);
            }
            else {
                e3d_tds::write(filename, std::make_shared<e3d_file_t>(model.file));
            }
        }
        else {
            throw std::invalid_argument("Save supports Wings, OBJ, and 3DS files");
        }

        state.file = std::string(filename);
        state.saved = true;
    }
    catch (const std::exception& error) {
        io.set_message("Failed to save file: " + std::string(error.what()));
        throw;
    }
}

struct drag_session_t {
    st_t original_state;
    st_t undo_state;
    int start_x = 0;
    int start_y = 0;
    std::function<st_t(int, int)> preview;
    std::function<st_t(const st_t&)> commit;
};

st_t apply_move_delta(const move_setup_t& setup, double delta, const glm::vec3& free_delta, const st_t& original_state) {
    if (!std::isfinite(delta)) {
        throw std::invalid_argument("move drag delta must be finite");
    }
    double constrained_delta = delta;
    if (setup.constraint.kind == move_constraint_kind_t::range) {
        constrained_delta = std::clamp(delta, setup.constraint.minimum,
                                       setup.constraint.maximum);
    }

    st_t updated = original_state;
    for (const shape_move_targets_t& shape_setup : setup.shapes) {
        shape_t& shape = updated.shapes.at(shape_setup.shape_id);
        const shape_t& original = original_state.shapes.at(shape_setup.shape_id);
        if (shape_setup.transform_shape) {
            const glm::vec3 offset = setup.type == move_type_t::free
                ? free_delta
                : setup.axis * static_cast<float>(constrained_delta);
            shape.matrix = glm::translate(glm::mat4(1.0f), offset) * original.matrix;
            continue;
        }

        for (const move_target_t& target : shape_setup.targets) {
            const glm::vec3 offset = setup.type == move_type_t::free
                ? free_delta
                : target.vector * static_cast<float>(constrained_delta);
            for (int vertex_id : target.vertices) {
                shape.sh.vs.at(vertex_id).pos =
                    original.sh.vs.at(vertex_id).pos + offset;
            }
        }
    }
    updated.saved = false;
    return updated;
}

bevel_face_selection_t bevel_edges_for_selection(const st_t& state) {
    bevel_face_selection_t result;
    for (const selection_item_t& selection : state.sel) {
        const we_t& mesh = state.shapes.at(selection.first).sh;
        auto& selected_faces = result[selection.first];
        for (int face_id : selection.second) {
            const face_t& face = mesh.fs.at(face_id);
            int edge_id = face.edge;
            std::set<int>& edges = selected_faces[face_id];
            std::set<int> visited_edges;
            do {
                if (!visited_edges.insert(edge_id).second) {
                    throw std::logic_error("face bevel traversal did not close");
                }
                const edge_t& edge = mesh.es.at(edge_id);
                int next_edge;
                int adjacent_face;
                if (edge.lf == face_id) {
                    adjacent_face = edge.rf;
                    next_edge = edge.ltsu;
                }
                else if (edge.rf == face_id) {
                    adjacent_face = edge.lf;
                    next_edge = edge.rtsu;
                }
                else {
                    throw std::logic_error("face bevel reached an unrelated edge");
                }
                if (selection.second.count(adjacent_face) == 0) {
                    edges.insert(edge_id);
                }
                edge_id = next_edge;
            } while (edge_id != face.edge);
        }
    }
    return result;
}

void start_drag(MeshEdge_io& io, std::optional<drag_session_t>& active_drag,
                const st_t& original_state,
                std::function<st_t(int, int)> preview,
                std::function<st_t(const st_t&)> commit,
                const st_t* undo_state = nullptr) {
    if (active_drag) throw std::logic_error("a drag operation is already active");
    drag_session_t drag;
    drag.original_state = original_state;
    drag.undo_state = undo_state == nullptr ? original_state : *undo_state;
    SDL_GetMouseState(&drag.start_x, &drag.start_y);
    drag.preview = std::move(preview);
    drag.commit = std::move(commit);
    active_drag = std::move(drag);
    io.set_message("Move mouse to adjust; left-click to accept, right-click or Esc to cancel");
}

std::function<st_t(int, int)> make_move_preview(move_setup_t setup,
                                                st_t original_state) {
    const glm::mat4 inverse_rotation =
        glm::rotate(glm::mat4(1.0f),
                    glm::radians(static_cast<float>(-original_state.camera.azimuth)),
                    glm::vec3(0.0f, 1.0f, 0.0f)) *
        glm::rotate(glm::mat4(1.0f),
                    glm::radians(static_cast<float>(-original_state.camera.elevation)),
                    glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 right =
        glm::vec3(inverse_rotation * glm::vec4(1.0f, 0.0f, 0.0f, 0.0f));
    const glm::vec3 up =
        glm::vec3(inverse_rotation * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f));
    const float world_per_pixel =
        static_cast<float>(std::max(0.1, original_state.distance)) * 0.00414f;

    return [setup = std::move(setup), original_state = std::move(original_state),
        right, up, world_per_pixel](int dx, int dy) {
        const double delta = -static_cast<double>(dy) / 100.0;
        const glm::vec3 free_delta =
            (right * static_cast<float>(dx) -
             up * static_cast<float>(dy)) * world_per_pixel;
        return apply_move_delta(setup, delta, free_delta, original_state);
        };
}

std::function<st_t(int, int)> make_scale_preview(scale_setup_t setup,
                                                 st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int, int dy) {
        return MeshEdge_scale::apply_delta(
            setup, -static_cast<double>(dy) / 100.0, original_state);
        };
}

std::function<st_t(int, int)> make_rotate_preview(rotate_setup_t setup,
                                                  st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int dx, int) {
        return MeshEdge_rotate::apply_delta(
            setup, static_cast<double>(dx) / 20.0, original_state);
        };
}

std::function<st_t(int, int)> make_magnet_preview(magnet_setup_t setup,
                                                  st_t original_state) {
    const glm::mat4 inverse_rotation =
        glm::rotate(glm::mat4(1.0f),
                    glm::radians(static_cast<float>(-original_state.camera.azimuth)),
                    glm::vec3(0.0f, 1.0f, 0.0f)) *
        glm::rotate(glm::mat4(1.0f),
                    glm::radians(static_cast<float>(-original_state.camera.elevation)),
                    glm::vec3(1.0f, 0.0f, 0.0f));
    const glm::vec3 right =
        glm::vec3(inverse_rotation * glm::vec4(1.0f, 0.0f, 0.0f, 0.0f));
    const glm::vec3 up =
        glm::vec3(inverse_rotation * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f));
    const float world_per_pixel =
        static_cast<float>(std::max(0.1, original_state.distance)) * 0.00414f;

    return [setup = std::move(setup), original_state = std::move(original_state),
        right, up, world_per_pixel](int dx, int dy) {
        const glm::vec3 delta = setup.view_dependent
            ? (right * static_cast<float>(dx) - up * static_cast<float>(dy)) *
            world_per_pixel
            : glm::vec3(-static_cast<float>(dy) / 100.0f, 0.0f, 0.0f);
        return MeshEdge_magnet::apply_delta(setup, delta, original_state);
        };
}

std::function<st_t(int, int)> make_tighten_preview(tighten_setup_t setup,
                                                   st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int dx, int) {
        return MeshEdge_vertex_cmd::apply_tighten_delta(
            setup, static_cast<double>(dx) / 5.0, original_state);
        };
}

std::function<st_t(int, int)> make_bevel_preview(bevel_setup_t setup,
                                                 st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int dx, int) {
        return MeshEdge_vertex_cmd::apply_bevel_delta(
            setup, static_cast<double>(dx) / 5.0, original_state);
        };
}

std::function<st_t(int, int)> make_edge_bevel_preview(
    edge_bevel_setup_t setup, st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int dx, int) {
        return MeshEdge_extrude_edge::apply_bevel_delta(
            setup, static_cast<double>(dx) / 5.0, original_state);
        };
}

std::function<st_t(int, int)> make_deform_preview(deform_setup_t setup,
                                                  st_t original_state) {
    return [setup = std::move(setup), original_state = std::move(original_state)]
    (int dx, int) {
        return MeshEdge_deform::apply_delta(
            setup, static_cast<double>(dx) / 5.0, original_state);
        };
}

std::string hresult_message(const char* operation, HRESULT result) {
    return std::string(operation) + " failed (HRESULT " +
        std::to_string(static_cast<unsigned long>(result)) + ")";
}

std::optional<std::filesystem::path> choose_model_file(SDL_Window* window) {
    const HRESULT initialize_result = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool uninitialize_com = SUCCEEDED(initialize_result);
    if (FAILED(initialize_result) && initialize_result != RPC_E_CHANGED_MODE) {
        throw std::runtime_error(hresult_message("COM initialization", initialize_result));
    }

    struct com_uninitializer_t {
        bool active;
        ~com_uninitializer_t() {
            if (active) CoUninitialize();
        }
    } com_uninitializer{ uninitialize_com };

    Microsoft::WRL::ComPtr<IFileOpenDialog> dialog;
    HRESULT result = CoCreateInstance(CLSID_FileOpenDialog, nullptr, CLSCTX_INPROC_SERVER,
                                      IID_PPV_ARGS(&dialog));
    if (FAILED(result)) throw std::runtime_error(hresult_message("File dialog creation", result));

    const COMDLG_FILTERSPEC filters[] = {
        { L"Supported models (*.wings;*.obj;*.3ds)", L"*.wings;*.obj;*.3ds" },
        { L"Wings scene (*.wings)", L"*.wings" },
        { L"Wavefront OBJ (*.obj)", L"*.obj" },
        { L"3D Studio (*.3ds)", L"*.3ds" }
    };
    result = dialog->SetFileTypes(static_cast<UINT>(std::size(filters)), filters);
    if (FAILED(result)) throw std::runtime_error(hresult_message("File filter setup", result));
    result = dialog->SetDefaultExtension(L"obj");
    if (FAILED(result)) throw std::runtime_error(hresult_message("File extension setup", result));
    result = dialog->SetOptions(FOS_FILEMUSTEXIST | FOS_PATHMUSTEXIST | FOS_FORCEFILESYSTEM);
    if (FAILED(result)) throw std::runtime_error(hresult_message("File dialog setup", result));

    HWND parent = nullptr;
    SDL_SysWMinfo window_info{};
    SDL_VERSION(&window_info.version);
    if (SDL_GetWindowWMInfo(window, &window_info) == SDL_TRUE &&
        window_info.subsystem == SDL_SYSWM_WINDOWS) {
        parent = window_info.info.win.window;
    }

    result = dialog->Show(parent);
    if (result == HRESULT_FROM_WIN32(ERROR_CANCELLED)) return std::nullopt;
    if (FAILED(result)) throw std::runtime_error(hresult_message("File selection", result));

    Microsoft::WRL::ComPtr<IShellItem> selected_item;
    result = dialog->GetResult(&selected_item);
    if (FAILED(result)) throw std::runtime_error(hresult_message("Selected file lookup", result));

    PWSTR selected_path = nullptr;
    result = selected_item->GetDisplayName(SIGDN_FILESYSPATH, &selected_path);
    if (FAILED(result)) throw std::runtime_error(hresult_message("Selected path lookup", result));
    std::filesystem::path path(selected_path);
    CoTaskMemFree(selected_path);
    return path;
}

std::optional<std::filesystem::path> choose_save_file(SDL_Window* window,
                                                      const wchar_t* description,
                                                      const wchar_t* extension) {
    const HRESULT initialize_result = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    const bool uninitialize_com = SUCCEEDED(initialize_result);
    if (FAILED(initialize_result) && initialize_result != RPC_E_CHANGED_MODE) {
        throw std::runtime_error(hresult_message("COM initialization", initialize_result));
    }

    struct com_uninitializer_t {
        bool active;
        ~com_uninitializer_t() {
            if (active) CoUninitialize();
        }
    } com_uninitializer{ uninitialize_com };

    Microsoft::WRL::ComPtr<IFileSaveDialog> dialog;
    HRESULT result = CoCreateInstance(CLSID_FileSaveDialog, nullptr, CLSCTX_INPROC_SERVER,
                                      IID_PPV_ARGS(&dialog));
    if (FAILED(result)) throw std::runtime_error(hresult_message("File dialog creation", result));

    const std::wstring pattern = std::wstring(L"*.") + extension;
    const COMDLG_FILTERSPEC filter = { description, pattern.c_str() };
    result = dialog->SetFileTypes(1, &filter);
    if (FAILED(result)) throw std::runtime_error(hresult_message("File filter setup", result));
    result = dialog->SetDefaultExtension(extension);
    if (FAILED(result)) throw std::runtime_error(hresult_message("File extension setup", result));
    result = dialog->SetOptions(FOS_PATHMUSTEXIST | FOS_FORCEFILESYSTEM | FOS_OVERWRITEPROMPT);
    if (FAILED(result)) throw std::runtime_error(hresult_message("File dialog setup", result));

    HWND parent = nullptr;
    SDL_SysWMinfo window_info{};
    SDL_VERSION(&window_info.version);
    if (SDL_GetWindowWMInfo(window, &window_info) == SDL_TRUE &&
        window_info.subsystem == SDL_SYSWM_WINDOWS) {
        parent = window_info.info.win.window;
    }

    result = dialog->Show(parent);
    if (result == HRESULT_FROM_WIN32(ERROR_CANCELLED)) return std::nullopt;
    if (FAILED(result)) throw std::runtime_error(hresult_message("File selection", result));

    Microsoft::WRL::ComPtr<IShellItem> selected_item;
    result = dialog->GetResult(&selected_item);
    if (FAILED(result)) throw std::runtime_error(hresult_message("Selected file lookup", result));

    PWSTR selected_path = nullptr;
    result = selected_item->GetDisplayName(SIGDN_FILESYSPATH, &selected_path);
    if (FAILED(result)) throw std::runtime_error(hresult_message("Selected path lookup", result));
    std::filesystem::path path(selected_path);
    CoTaskMemFree(selected_path);
    return path;
}

int confirm_save_changes(SDL_Window* window) {
    const SDL_MessageBoxButtonData buttons[] = {
        { SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, 1, "Save" },
        { 0, 2, "Discard" },
        { SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "Cancel" }
    };
    SDL_MessageBoxData dialog{};
    dialog.flags = SDL_MESSAGEBOX_WARNING;
    dialog.window = window;
    dialog.title = "Unsaved changes";
    dialog.message = "Save changes before continuing?";
    dialog.numbuttons = static_cast<int>(std::size(buttons));
    dialog.buttons = buttons;

    int selected = 0;
    if (SDL_ShowMessageBox(&dialog, &selected) != 0) {
        throw std::runtime_error(std::string("Could not display save confirmation: ") +
                                 SDL_GetError());
    }
    return selected;
}

bool confirm_delete_file(SDL_Window* window, const std::string& filename) {
    const SDL_MessageBoxButtonData buttons[] = {
        { SDL_MESSAGEBOX_BUTTON_RETURNKEY_DEFAULT, 1, "Delete" },
        { SDL_MESSAGEBOX_BUTTON_ESCAPEKEY_DEFAULT, 0, "Cancel" }
    };
    const std::string message = "Delete file \"" + filename + "\"?";
    SDL_MessageBoxData dialog{};
    dialog.flags = SDL_MESSAGEBOX_WARNING;
    dialog.window = window;
    dialog.title = "Delete file";
    dialog.message = message.c_str();
    dialog.numbuttons = static_cast<int>(std::size(buttons));
    dialog.buttons = buttons;

    int selected = 0;
    if (SDL_ShowMessageBox(&dialog, &selected) != 0) {
        throw std::runtime_error(std::string("Could not display delete confirmation: ") +
                                 SDL_GetError());
    }
    return selected == 1;
}

bool save_current_state(st_t& state, MeshEdge_io& io, SDL_Window* window) {
    if (state.saved && !state.file.empty() && state.file != "new") {
        return true;
    }
    if (!state.file.empty() && state.file != "new") {
        std::string extension = std::filesystem::path(state.file).extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (extension == ".wings" || extension == ".obj" || extension == ".3ds") {
            file_save(state.file.c_str(), state, io);
            return true;
        }
    }

    const auto path = choose_save_file(window, L"Wings scene (*.wings)", L"wings");
    if (!path) {
        return false;
    }
    file_save(path->string().c_str(), state, io);
    return true;
}

st_t load_obj_file(const std::filesystem::path& path, const st_t& current_state,
                   bool replace_scene = true) {
    const auto destroy_imported_file = [](e3d_file_t* file) {
        if (!file) return;
        for (e3d_object_t& object : file->objs) {
            delete object.obj;
            object.obj = nullptr;
        }
        delete file;
        };
    auto [success, imported] = e3d_obj::import(path.string());
    std::unique_ptr<e3d_file_t, decltype(destroy_imported_file)> file(
        imported, destroy_imported_file);
    if (!success || !file || file->objs.empty()) {
        throw std::runtime_error("could not import " + path.string() + " as an OBJ file");
    }

    const e3d_object_t& object = file->objs.front();
    if (!object.obj || object.obj->vs.empty() || object.obj->fs.empty()) {
        throw std::invalid_argument("OBJ file contains no polygon mesh");
    }

    st_t loaded = current_state;
    if (replace_scene) {
        loaded.shapes.clear();
        loaded.hidden.clear();
        loaded.faces.clear();
        loaded.sel.clear();
        loaded.ssel.clear();
        loaded.hsel.clear();
        loaded.selmode = "body";
        loaded.onext = 100;
    }

    std::vector<int> material_ids;
    material_ids.reserve(file->mat.size());
    for (size_t i = 0; i < file->mat.size(); ++i) {
        const e3d_material_t& source = file->mat[i];
        const std::string base_name = source.name.empty()
            ? "Material" + std::to_string(i + 1)
            : source.name;
        std::string name = base_name;
        for (size_t suffix = 1; loaded.mat.count(name) != 0; ++suffix) {
            name = base_name + "_imported" + std::to_string(suffix);
        }

        material_t material{};
        material.id = next_material_id(loaded.mat);
        material.name = name;
        material.ambient = source.ambient;
        material.diffuse = source.diffuse;
        material.specular = source.specular;
        material.shininess = source.shininess;
        material.opacity = source.opacity;
        material.twosided = source.twosided;
        material.diffuse_map = source.diffuse_map;
        loaded.mat.emplace(name, material);
        material_ids.push_back(material.id);
    }

    faces_t faces;
    faces.reserve(object.obj->fs.size());
    for (const e3d_face_t& face : object.obj->fs) {
        if (face.vs.size() < 3) {
            throw std::invalid_argument("OBJ face contains fewer than three vertices");
        }
        int material = MAT_DEFAULT;
        if (!face.mat.empty() && face.mat.front() >= 0 &&
            static_cast<size_t>(face.mat.front()) < material_ids.size()) {
            material = material_ids[face.mat.front()];
        }
        faces.emplace_back(material, face.vs);
    }

    const std::string name = object.name.empty()
        ? path.stem().string()
        : object.name;
    const we_t mesh = MeshEdge_we::build(faces, object.obj->vs);
    loaded = MeshEdge_shape::new_shape(name, mesh, loaded);
    loaded.sel.emplace_back(loaded.shapes.rbegin()->first, std::set<int> { 0 });
    loaded.file = replace_scene ? path.string() : current_state.file;
    loaded.saved = replace_scene;
    loaded.drag = "undefined";
    return loaded;
}

st_t load_tds_file(const std::filesystem::path& path, const st_t& current_state,
                   bool replace_scene = true) {
    const auto destroy_imported_file = [](e3d_file_t* file) {
        if (!file) return;
        for (e3d_object_t& object : file->objs) {
            delete object.obj;
            object.obj = nullptr;
        }
        delete file;
        };
    auto [success, imported] = e3d_tds::import(path.string());
    std::unique_ptr<e3d_file_t, decltype(destroy_imported_file)> file(
        imported, destroy_imported_file);
    if (!success || !file) {
        throw std::runtime_error("could not import " + path.string() + " as a 3DS file");
    }

    st_t loaded = current_state;
    if (replace_scene) {
        loaded.shapes.clear();
        loaded.hidden.clear();
        loaded.faces.clear();
        loaded.sel.clear();
        loaded.ssel.clear();
        loaded.hsel.clear();
        loaded.selmode = "body";
        loaded.onext = 100;
    }

    std::vector<int> material_ids;
    material_ids.reserve(file->mat.size());
    for (size_t i = 0; i < file->mat.size(); ++i) {
        const e3d_material_t& source = file->mat[i];
        const std::string base_name = source.name.empty()
            ? "Material" + std::to_string(i + 1)
            : source.name;
        std::string name = base_name;
        for (size_t suffix = 1; loaded.mat.count(name) != 0; ++suffix) {
            name = base_name + "_imported" + std::to_string(suffix);
        }

        material_t material{};
        material.id = next_material_id(loaded.mat);
        material.name = name;
        material.ambient = source.ambient;
        material.diffuse = source.diffuse;
        material.specular = source.specular;
        material.shininess = source.shininess;
        material.opacity = source.opacity;
        material.twosided = source.twosided;
        loaded.mat.emplace(name, material);
        material_ids.push_back(material.id);
    }

    size_t imported_shapes = 0;
    for (const e3d_object_t& object : file->objs) {
        if (!object.obj || object.obj->vs.empty() || object.obj->fs.empty()) {
            continue;
        }

        faces_t faces;
        faces.reserve(object.obj->fs.size());
        for (const e3d_face_t& face : object.obj->fs) {
            if (face.vs.size() < 3) {
                throw std::invalid_argument("3DS face contains fewer than three vertices");
            }
            int material = MAT_DEFAULT;
            if (!face.mat.empty() && face.mat.front() >= 0 &&
                static_cast<size_t>(face.mat.front()) < material_ids.size()) {
                material = material_ids[face.mat.front()];
            }
            faces.emplace_back(material, face.vs);
        }

        const we_t mesh = MeshEdge_we::build(faces, object.obj->vs, object.obj->he);
        const std::string name = object.name.empty()
            ? path.stem().string()
            : object.name;
        loaded = MeshEdge_shape::new_shape(name, mesh, loaded);
        const int shape_id = loaded.onext - 1;
        loaded.shapes.at(shape_id).matrix = object.obj->matrix;
        loaded.sel.emplace_back(shape_id, std::set<int>{ 0 });
        ++imported_shapes;
    }

    if (imported_shapes == 0) {
        throw std::invalid_argument("3DS file contains no polygon meshes");
    }
    loaded.file = replace_scene ? path.string() : current_state.file;
    loaded.saved = replace_scene;
    loaded.drag = "undefined";
    return loaded;
}

st_t load_model_file(const std::filesystem::path& path, const st_t& current_state,
                     bool replace_scene) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (extension == ".3ds") {
        return load_tds_file(path, current_state, replace_scene);
    }
    if (extension == ".wings") {
        return MeshEdge_ff_wings::import_file(path, current_state, replace_scene);
    }
    if (extension == ".obj") {
        return load_obj_file(path, current_state, replace_scene);
    }
    throw std::invalid_argument("unsupported 3D file extension: " + extension);
}

glm::vec3 axis_from_command(const std::string& axis) {
    if (axis == "x") return { 1.0f, 0.0f, 0.0f };
    if (axis == "y") return { 0.0f, 1.0f, 0.0f };
    if (axis == "z") return { 0.0f, 0.0f, 1.0f };
    if (axis == "normal") return glm::vec3(0.0f);
    throw std::invalid_argument("unknown axis: " + axis);
}

void invert_selection(st_t& state) {
    const std::string mode = state.selmode;
    std::map<int, std::set<int>> current;
    for (const selection_item_t& selection : state.sel) {
        current.emplace(selection.first, selection.second);
    }

    state.sel.clear();
    for (const auto& [shape_id, shape] : state.shapes) {
        std::set<int> all;
        if (mode == "vertex") {
            for (const auto& [id, vertex] : shape.sh.vs) {
                (void)vertex;
                all.insert(id);
            }
        }
        else if (mode == "edge") {
            for (const auto& [id, edge] : shape.sh.es) {
                (void)edge;
                all.insert(id);
            }
        }
        else if (mode == "face") {
            for (const auto& [id, face] : shape.sh.fs) {
                (void)face;
                all.insert(id);
            }
        }
        else if (mode == "body") {
            all.insert(0);
        }
        else {
            throw std::invalid_argument("unknown selection mode: " + mode);
        }
        const auto selected = current.find(shape_id);
        if (selected != current.end()) {
            for (int id : selected->second) all.erase(id);
        }
        if (!all.empty()) state.sel.emplace_back(shape_id, std::move(all));
    }
}

void apply_menu_command(const std::string& command, st_t& state, MeshEdge_io& io,
                        SDL_Window* window, bool& running, undo_t& undo_history,
                        std::optional<drag_session_t>& active_drag,
                        bool& flyaround_enabled,
                        std::chrono::steady_clock::time_point& next_flyaround) {
    if (command == "app.quit") {
        running = false;
        return;
    }
    if (command == "edit.undo" || command == "edit.redo" ||
        command == "edit.undo_toggle") {
        if (active_drag) return;
        std::pair<st_t, undo_t> result;
        if (command == "edit.undo") result = MeshEdge_undo::undo(state, undo_history);
        else if (command == "edit.redo") result = MeshEdge_undo::redo(state, undo_history);
        else result = MeshEdge_undo::undo_toggle(state, undo_history);
        state = std::move(result.first);
        undo_history = std::move(result.second);
        return;
    }
    if (command == "edit.repeat") {
        if (active_drag || state.last_command.empty() || state.sel.empty() ||
            state.selmode != state.last_command_mode) {
            io.set_message("No repeatable command for the current selection");
            return;
        }
        apply_menu_command(state.last_command, state, io, window, running,
                           undo_history, active_drag, flyaround_enabled,
                           next_flyaround);
        return;
    }
    if (command == "file.new") {
        try {
            if (!state.saved) {
                const int choice = confirm_save_changes(window);
                if (choice == 0) return;
                if (choice == 1 && !save_current_state(state, io, window)) return;
            }
            state = st_t{};
            state.saved = true;
            undo_history = MeshEdge_undo::create(UNDO_LEVELS);
            io.set_message("New model");
        }
        catch (const std::exception& error) {
            io.set_message("New model failed: " + std::string(error.what()));
        }
        return;
    }
    if (command == "file.open") {
        try {
            if (!state.saved) {
                const int choice = confirm_save_changes(window);
                if (choice == 0) return;
                if (choice == 1 && !save_current_state(state, io, window)) return;
            }
            const std::optional<std::filesystem::path> path = choose_model_file(window);
            if (!path) return;
            std::string extension = path->extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            state = load_model_file(*path, state, true);
            io.set_message(extension == ".wings" ? "Opened Wings scene" :
                           extension == ".3ds" ? "Opened 3DS model" : "Opened OBJ model");
            undo_history = MeshEdge_undo::create(UNDO_LEVELS);
        }
        catch (const std::exception& error) {
            io.set_message("Open failed: " + std::string(error.what()));
        }
        return;
    }

    std::string command_mode;
    const size_t separator = command.find('.');
    if (separator != std::string::npos) {
        const std::string family = command.substr(0, separator);
        if (family == "vertex" || family == "edge" ||
            family == "face" || family == "body") {
            command_mode = family;
        }
        else if (family == "transform" &&
                 (state.selmode == "vertex" || state.selmode == "edge" ||
                  state.selmode == "face" || state.selmode == "body")) {
            command_mode = state.selmode;
        }
    }
    if (!command_mode.empty()) {
        state.last_command = command;
        state.last_command_mode = command_mode;
    }

    const st_t before = state;
    bool record_undo = false;
    try {
        if (command.starts_with("edit.material.")) {
            const int material_id = std::stoi(command.substr(14));
            const material_t& material =
                MeshEdge_material::get_material(material_id, state.mat);
            state = MeshEdge_material::edit(material.name, state, window);
        }
        else if (command.starts_with("vertex.deform.")) {
            const std::string specification =
                command.substr(std::string("vertex.deform.").size());
            std::string kind;
            std::string primary;
            std::string effect;
            if (specification == "crumple" || specification == "inflate") {
                kind = specification;
            }
            else if (specification.starts_with("twist.")) {
                kind = "twist";
                primary = specification.substr(6);
            }
            else if (specification.starts_with("taper.")) {
                kind = "taper";
                const size_t separator = specification.find('.', 6);
                if (separator == std::string::npos) {
                    throw std::invalid_argument(
                        "taper command requires primary and effect axes");
                }
                primary = specification.substr(6, separator - 6);
                effect = specification.substr(separator + 1);
            }
            else {
                throw std::invalid_argument("unsupported vertex deformer");
            }

            const deform_setup_t setup =
                MeshEdge_deform::setup(kind, primary, effect, state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument(
                    "deform requires a vertex selection");
            }
            start_drag(io, active_drag, state,
                       make_deform_preview(setup, state),
                       [](const st_t& preview) {
                           return MeshEdge_deform::commit(preview);
                       }, &before);
            return;
        }
        else if (command == "vertex.tighten") {
            const tighten_setup_t setup =
                MeshEdge_vertex_cmd::tighten_setup(state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument(
                    "tighten requires selected vertices with neighbors");
            }
            start_drag(io, active_drag, state,
                       make_tighten_preview(setup, state),
                       [](const st_t& preview) {
                           return MeshEdge_scale::commit(preview);
                       }, &before);
            return;
        }
        else if (command.starts_with("vertex.extrude.")) {
            const std::string direction = command.substr(15);
            st_t topology = MeshEdge_vertex_cmd::extrude(direction, state);
            const move_setup_t setup = MeshEdge_move::setup(direction, topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("vertex extrude requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command.starts_with("edge.extrude.")) {
            const std::string direction = command.substr(13);
            st_t topology = MeshEdge_extrude_edge::extrude(direction, state);
            const move_setup_t setup = MeshEdge_move::setup(direction, topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("edge extrusion requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) {
                           return MeshEdge_scale::commit(preview);
                       }, &before);
            return;
        }
        else if (command == "edge.bevel") {
            auto [bevel_state, setup] =
                MeshEdge_extrude_edge::bevel_setup(state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument(
                    "bevel requires selected edges with bevelable vertices");
            }
            state = std::move(bevel_state);
            start_drag(io, active_drag, state,
                       make_edge_bevel_preview(setup, state),
                       [](const st_t& preview) { return preview; }, &before);
            return;
        }
        else if (command.starts_with("face.extrude_region.")) {
            const std::string direction = command.substr(20);
            st_t topology = MeshEdge_face_cmd::extrude_region(direction, state);
            const move_setup_t setup = MeshEdge_move::setup(direction, topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("face extrusion requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command.starts_with("face.extract_region.")) {
            const std::string direction = command.substr(20);
            st_t topology = MeshEdge_face_cmd::extract_region(direction, state);
            const move_setup_t setup = MeshEdge_move::setup(direction, topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("face extraction requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command.starts_with("face.extrude.")) {
            const std::string direction = command.substr(13);
            st_t topology = MeshEdge_face_cmd::extrude(direction, state);
            const move_setup_t setup = MeshEdge_move::setup(direction, topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("face extrusion requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command == "face.intrude") {
            st_t topology = MeshEdge_face_cmd::intrude(state);
            const move_setup_t setup = MeshEdge_move::setup("intrude", topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("face intrude requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command == "face.inset") {
            st_t topology = MeshEdge_face_cmd::inset(state);
            const scale_setup_t setup = MeshEdge_scale::inset(topology);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("face inset requires a selection");
            }
            state = std::move(topology);
            start_drag(io, active_drag, state, make_scale_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command == "vertex.bevel") {
            auto [bevel_state, setup] =
                MeshEdge_vertex_cmd::bevel_setup(state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument(
                    "bevel requires non-winged selected vertices");
            }
            state = std::move(bevel_state);
            start_drag(io, active_drag, state,
                       make_bevel_preview(setup, state),
                       [](const st_t& preview) {
                           return MeshEdge_scale::commit(preview);
                       }, &before);
            return;
        }
        else if (command == "face.bevel") {
            st_t bevel_state = MeshEdge_face_cmd::bevel_faces(state);
            const bevel_face_selection_t edges =
                bevel_edges_for_selection(bevel_state);
            const scale_setup_t setup = MeshEdge_scale::bevel_face(edges, bevel_state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("bevel requires a selection");
            }
            state = std::move(bevel_state);
            start_drag(io, active_drag, state, make_scale_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command.starts_with("magnet.")) {
            const std::string specification = command.substr(7);
            const size_t separator = specification.find('.');
            if (separator == std::string::npos) {
                throw std::invalid_argument("magnet command requires a direction");
            }
            const std::string profile = specification.substr(0, separator);
            const std::string direction = specification.substr(separator + 1);
            const magnet_setup_t setup =
                MeshEdge_magnet::setup(profile, direction, state);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("magnet requires a vertex selection");
            }
            start_drag(io, active_drag, state, make_magnet_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_magnet::commit(preview); });
            return;
        }
        else if (command.starts_with("body.duplicate.")) {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("duplicate requires selected bodies");
            }
            const std::string direction = command.substr(15);
            st_t duplicated = state;
            std::vector<selection_item_t> copies;
            for (const selection_item_t& selection : state.sel) {
                const shape_t& source = state.shapes.at(selection.first);
                duplicated = MeshEdge_shape::insert(source, "copy", duplicated);
                const int copy_id = duplicated.onext - 1;
                copies.emplace_back(copy_id, std::set<int>{ 0 });
            }
            duplicated.sel = std::move(copies);
            const move_setup_t setup = MeshEdge_move::setup(direction, duplicated);
            if (setup.shapes.empty()) {
                throw std::invalid_argument("duplicate requires selected bodies");
            }
            state = std::move(duplicated);
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); },
                       &before);
            return;
        }
        else if (command.starts_with("transform.move.")) {
            const move_setup_t setup = MeshEdge_move::setup(command.substr(15), state);
            if (setup.shapes.empty()) throw std::invalid_argument("move requires a selection");
            start_drag(io, active_drag, state, make_move_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); });
            return;
        }
        else if (command.starts_with("transform.rotate.")) {
            const rotate_setup_t setup =
                MeshEdge_rotate::setup(command.substr(17), state);
            if (setup.shapes.empty()) throw std::invalid_argument("rotate requires a selection");
            start_drag(io, active_drag, state, make_rotate_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_rotate::commit(preview); });
            return;
        }
        else if (command.starts_with("transform.scale.")) {
            const scale_setup_t setup =
                MeshEdge_scale::setup(command.substr(16), state);
            if (setup.shapes.empty()) throw std::invalid_argument("scale requires a selection");
            start_drag(io, active_drag, state, make_scale_preview(setup, state),
                       [](const st_t& preview) { return MeshEdge_scale::commit(preview); });
            return;
        }
        else if (command == "select.deselect") state.sel.clear();
        else if (command == "select.more") state = MeshEdge_sel::select_more(state);
        else if (command == "select.less") state = MeshEdge_sel::select_less(state);
        else if (command == "select.edge_loop") state = MeshEdge_edge::select_loop(state);
        else if (command == "select.inverse") invert_selection(state);
        else if (command == "select.similar") state = MeshEdge_sel::select_similar(state);
        else if (command == "select.hard_edges") state = MeshEdge_sel::select_hard_edges(state);
        else if (command == "select.save") state = MeshEdge_sel::save_selection(state);
        else if (command == "select.load") state = MeshEdge_sel::load_selection(state);
        else if (command == "select.exchange") state = MeshEdge_sel::exchange_selection(state);
        else if (command == "select.union") {
            state = MeshEdge_sel::combine_saved_selection("union", state);
        }
        else if (command == "select.subtract") {
            state = MeshEdge_sel::combine_saved_selection("subtract", state);
        }
        else if (command == "select.intersection") {
            state = MeshEdge_sel::combine_saved_selection("intersection", state);
        }
        else if (command.starts_with("select.vertices_with.")) {
            state = MeshEdge_sel::select_vertices_with(
                std::stoi(command.substr(std::string("select.vertices_with.").size())), state);
        }
        else if (command.starts_with("select.faces_with.")) {
            state = MeshEdge_sel::select_faces_with(
                std::stoi(command.substr(std::string("select.faces_with.").size())), state);
        }
        else if (command.starts_with("select.random.")) {
            state = MeshEdge_sel::select_random(
                std::stoi(command.substr(std::string("select.random.").size())), state);
        }
        else if (command.starts_with("select.mode.")) {
            state = MeshEdge_sel::convert_selection(command.substr(12), state);
        }
        else if (command == "select.all") {
            state = MeshEdge_sel::select_all(state, state.selmode);
        }
        else if (command.starts_with("select.all.")) {
            state = MeshEdge_sel::select_all(state, command.substr(11));
        }
        else if (command.starts_with("select.material.")) {
            state = MeshEdge_face_cmd::select_material(std::stoi(command.substr(16)), state);
        }
        else if (command == "tools.save_bb") {
            state = MeshEdge_align::copy_bb(state);
        }
        else if (command.starts_with("tools.align.")) {
            state = MeshEdge_align::align(
                command.substr(std::string("tools.align.").size()), state);
        }
        else if (command.starts_with("tools.center.")) {
            state = MeshEdge_align::center(
                command.substr(std::string("tools.center.").size()), state);
        }
        else if (command.starts_with("tools.scale_to_bb_prop.")) {
            state = MeshEdge_align::scale_to_bb_prop(
                command.substr(std::string("tools.scale_to_bb_prop.").size()), state);
        }
        else if (command.starts_with("tools.scale_to_bb.")) {
            state = MeshEdge_align::scale_to_bb(
                command.substr(std::string("tools.scale_to_bb.").size()), state);
        }
        else if (command.starts_with("tools.move_to_bb.")) {
            state = MeshEdge_align::move_to_bb(
                command.substr(std::string("tools.move_to_bb.").size()), state);
        }
        else if (command == "view.flyaround") {
            flyaround_enabled = !flyaround_enabled;
            next_flyaround = flyaround_enabled
                ? std::chrono::steady_clock::now() + std::chrono::milliseconds(60)
                : std::chrono::steady_clock::time_point::max();
            io.set_message(flyaround_enabled ? "Fly Around started" :
                           "Fly Around stopped");
            return;
        }
        else if (command == "view.info") {
            for (const auto& [shape_id, shape] : state.shapes) {
                (void)shape_id;
                std::cout << shape.name << ": " << shape.sh.fs.size()
                    << " polygons, " << shape.sh.es.size() << " edges, "
                    << shape.sh.vs.size() << " vertices\n";
            }
            return;
        }
        else if (command == "view.ground") state.opts.ground = !state.opts.ground;
        else if (command == "view.axes") state.opts.axes = !state.opts.axes;
        else if (command == "view.wire") state.opts.wire = !state.opts.wire;
        else if (command == "view.smooth") state.opts.smooth = !state.opts.smooth;
        else if (command == "view.ortho") state.opts.ortho = !state.opts.ortho;
        else if (command == "view.reset") state = MeshEdge_view::default_view(state);
        else if (command == "view.aim") state = MeshEdge_view::aim(state);
        else if (command == "view.align") state = MeshEdge_view::align_to_selection(state);
        else if (command == "view.along.x") state = MeshEdge_view::along(view_axis_t::x, state);
        else if (command == "view.along.y") state = MeshEdge_view::along(view_axis_t::y, state);
        else if (command == "view.along.z") state = MeshEdge_view::along(view_axis_t::z, state);
        else if (command == "view.along.negative_x") state = MeshEdge_view::along(view_axis_t::negative_x, state);
        else if (command == "view.along.negative_y") state = MeshEdge_view::along(view_axis_t::negative_y, state);
        else if (command == "view.along.negative_z") state = MeshEdge_view::along(view_axis_t::negative_z, state);
        else if (command == "shape.tetrahedron") state = MeshEdge_shapes::tetrahedron(state);
        else if (command == "shape.octahedron") state = MeshEdge_shapes::octahedron(state);
        else if (command == "shape.dodecahedron") state = MeshEdge_shapes::dodecahedron(state);
        else if (command == "shape.icosahedron") state = MeshEdge_shapes::icosahedron(state);
        else if (command == "shape.cube") state = MeshEdge_shapes::cube(state);
        else if (command == "shape.cylinder") {
            const std::optional<std::string> input = input_dialog(
                window, "Create Cylinder", "Sections (minimum 3):", "16");
            if (!input) return;
            size_t parsed = 0;
            const int sections = std::stoi(*input, &parsed);
            if (parsed != input->size() || sections < 3) {
                throw std::invalid_argument(
                    "cylinder sections must be an integer of at least 3");
            }
            state = MeshEdge_shapes::cylinder(state, sections);
        }
        else if (command == "shape.cone") {
            const std::optional<std::string> input = input_dialog(
                window, "Create Cone", "Sections (minimum 3):", "16");
            if (!input) return;
            size_t parsed = 0;
            const int sections = std::stoi(*input, &parsed);
            if (parsed != input->size() || sections < 3) {
                throw std::invalid_argument(
                    "cone sections must be an integer of at least 3");
            }
            state = MeshEdge_shapes::cone(state, sections);
        }
        else if (command == "shape.sphere") {
            const std::optional<std::string> sections_input = input_dialog(
                window, "Create Sphere", "Sections (minimum 3):", "16");
            if (!sections_input) return;
            size_t parsed_sections = 0;
            const int sections = std::stoi(*sections_input, &parsed_sections);
            if (parsed_sections != sections_input->size() || sections < 3) {
                throw std::invalid_argument(
                    "sphere sections must be an integer of at least 3");
            }

            const std::optional<std::string> slices_input = input_dialog(
                window, "Create Sphere", "Slices (minimum 3):", "8");
            if (!slices_input) return;
            size_t parsed_slices = 0;
            const int slices = std::stoi(*slices_input, &parsed_slices);
            if (parsed_slices != slices_input->size() || slices < 3) {
                throw std::invalid_argument(
                    "sphere slices must be an integer of at least 3");
            }
            state = MeshEdge_shapes::sphere(state, sections, slices);
        }
        else if (command == "shape.torus") {
            const std::optional<std::string> sections_input = input_dialog(
                window, "Create Torus", "Sections (minimum 3):", "16");
            if (!sections_input) return;
            size_t parsed_sections = 0;
            const int sections = std::stoi(*sections_input, &parsed_sections);
            if (parsed_sections != sections_input->size() || sections < 3) {
                throw std::invalid_argument(
                    "torus sections must be an integer of at least 3");
            }

            const std::optional<std::string> slices_input = input_dialog(
                window, "Create Torus", "Slices (minimum 2):", "8");
            if (!slices_input) return;
            size_t parsed_slices = 0;
            const int slices = std::stoi(*slices_input, &parsed_slices);
            if (parsed_slices != slices_input->size() || slices < 2) {
                throw std::invalid_argument(
                    "torus slices must be an integer of at least 2");
            }
            state = MeshEdge_shapes::torus(state, sections, slices);
        }
        else if (command == "shape.grid") {
            const std::optional<std::string> input = input_dialog(
                window, "Create Grid", "Rows/cols (minimum 2):", "10");
            if (!input) return;
            size_t parsed = 0;
            const int size = std::stoi(*input, &parsed);
            if (parsed != input->size() || size < 2) {
                throw std::invalid_argument(
                    "grid rows/cols must be an integer of at least 2");
            }
            state = MeshEdge_shapes::grid(state, size);
        }
        else if (command == "body.delete") {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("delete requires selected bodies");
            }
            for (const selection_item_t& selection : state.sel) {
                state.shapes.erase(selection.first);
            }
            state.sel.clear();
        }
        else if (command.starts_with("body.flip.")) {
            state = MeshEdge_body::flip(
                command.substr(std::string("body.flip.").size()), state);
        }
        else if (command == "body.invert") {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("invert requires selected bodies");
            }
            for (const selection_item_t& selection : state.sel) {
                state.shapes.at(selection.first).sh =
                    MeshEdge_we::invert_normals(state.shapes.at(selection.first).sh);
            }
        }
        else if (command == "body.smooth") {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("smooth requires selected bodies");
            }
            for (const selection_item_t& selection : state.sel) {
                shape_t& shape = state.shapes.at(selection.first);
                shape.sh = MeshEdge_subdiv::smooth(shape.sh);
            }
        }
        else if (command == "body.tighten") {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("tighten requires selected bodies");
            }
            st_t vertex_state = state;
            vertex_state.selmode = "vertex";
            vertex_state.sel.clear();
            for (const selection_item_t& selection : state.sel) {
                std::set<int> vertices;
                for (const auto& [vertex_id, vertex] :
                     state.shapes.at(selection.first).sh.vs) {
                    (void)vertex;
                    vertices.insert(vertex_id);
                }
                if (!vertices.empty()) {
                    vertex_state.sel.emplace_back(selection.first, std::move(vertices));
                }
            }
            vertex_state = MeshEdge_vertex_cmd::tighten(vertex_state);
            vertex_state.selmode = "body";
            vertex_state.sel = state.sel;
            state = std::move(vertex_state);
        }
        else if (command == "body.cleanup") {
            state = MeshEdge_body::cleanup(state);
        }
        else if (command == "body.auto_smooth") {
            state = MeshEdge_body::auto_smooth(state);
        }
        else if (command == "body.combine") {
            if (!state.sel.empty() && state.selmode != "body") {
                throw std::invalid_argument("combine requires body selection mode");
            }
            if (state.sel.size() > 1) {
                std::vector<we_t> meshes;
                for (const selection_item_t& selection : state.sel) {
                    meshes.push_back(state.shapes.at(selection.first).sh);
                }
                const int combined_id = state.sel.front().first;
                state.shapes.at(combined_id).sh = MeshEdge_we::merge(meshes);
                for (size_t i = 1; i < state.sel.size(); ++i) {
                    state.shapes.erase(state.sel[i].first);
                }
                state.sel = { selection_item_t{ combined_id, std::set<int>{ 0 } } };
            }
        }
        else if (command == "body.separate") {
            if (state.selmode != "body" || state.sel.empty()) {
                throw std::invalid_argument("separate requires selected bodies");
            }
            const std::vector<selection_item_t> selected_bodies = state.sel;
            for (const selection_item_t& selection : selected_bodies) {
                const shape_t source = state.shapes.at(selection.first);
                const std::vector<we_t> components = MeshEdge_we::separate(source.sh);
                if (components.size() < 2) continue;
                state.shapes.at(selection.first).sh = components.front();
                for (size_t i = 1; i < components.size(); ++i) {
                    shape_t separated = source;
                    separated.sh = components[i];
                    state = MeshEdge_shape::insert(separated, "sep", state);
                }
            }
        }
        else if (command == "vertex.collapse")
            state = MeshEdge_vertex_cmd::collapse(state);
        else if (command == "edge.collapse")
            state = MeshEdge_edge::collapse(state);
        else if (command == "edge.connect") state = MeshEdge_edge::connect(state);
        else if (command == "edge.dissolve") state = MeshEdge_edge::dissolve(state);
        else if (command == "edge.loop_cut") state = MeshEdge_edge::loop_cut(state);
        else if (command == "edge.hardness.hard") state = MeshEdge_edge::hardness("hard", state);
        else if (command == "edge.hardness.soft") state = MeshEdge_edge::hardness("soft", state);
        else if (command.starts_with("edge.cut.")) {
            state = MeshEdge_edge::cut(std::stoi(command.substr(9)), state);
        }
        else if (command == "vertex.connect") state = MeshEdge_vertex_cmd::connect(state);
        else if (command.starts_with("vertex.flatten.")) {
            state = MeshEdge_vertex_cmd::flatten(axis_from_command(command.substr(15)), state);
        }
        else if (command == "face.mirror") state = MeshEdge_face_cmd::mirror(state);
        else if (command == "face.collapse") state = MeshEdge_face_cmd::collapse(state);
        else if (command == "face.dissolve") state = MeshEdge_face_cmd::dissolve(state);
        else if (command == "face.bridge") state = MeshEdge_face_cmd::bridge(state);
        else if (command == "face.smooth") state = MeshEdge_face_cmd::smooth(state);
        else if (command.starts_with("face.flatten.")) {
            state = MeshEdge_face_cmd::flatten(state, axis_from_command(command.substr(13)));
        }
        else if (command.starts_with("face.set_material.")) {
            state = MeshEdge_face_cmd::set_material(std::stoi(command.substr(18)), state);
        }
        else if (command == "file.merge" ||
                 command == "file.import.obj" ||
                 command == "file.import.tds") {
            const auto path = choose_model_file(window);
            if (!path) return;
            std::string extension = path->extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            if ((command == "file.import.obj" && extension != ".obj") ||
                (command == "file.import.tds" && extension != ".3ds")) {
                throw std::invalid_argument("selected file does not match the import format");
            }

            const st_t before = state;
            state = load_model_file(*path, state, false);
            state.saved = false;
            undo_history = MeshEdge_undo::save(before, undo_history).second;
            io.set_message(command == "file.merge"
                           ? "Merged " + path->filename().string()
                           : "Imported " + path->filename().string());
            return;
        }
        else if (command == "file.save") {
            if (state.saved && !state.file.empty() && state.file != "new") {
                io.set_message("No unsaved changes");
                return;
            }
            if (!save_current_state(state, io, window)) return;
            io.set_message("File saved: " + state.file);
            return;
        }
        else if (command == "file.save_as") {
            const auto path = choose_save_file(window, L"Wings scene (*.wings)", L"wings");
            if (!path) return;
            file_save(path->string().c_str(), state, io);
            io.set_message("File saved: " + path->string());
            return;
        }
        else if (command == "file.export.obj" ||
                 command == "file.export.tds" ||
                 command == "file.export.rib") {
            const wchar_t* description = command == "file.export.obj"
                ? L"Wavefront OBJ (*.obj)"
                : command == "file.export.rib"
                ? L"RenderMan RIB (*.rib)"
                : L"3D Studio (*.3ds)";
            const wchar_t* extension = command == "file.export.obj"
                ? L"obj"
                : command == "file.export.rib" ? L"rib" : L"3ds";
            const auto path = choose_save_file(window, description, extension);
            if (!path) return;

            export_model_t model = make_export_model(state);
            if (command == "file.export.obj") {
                const auto result = e3d_obj::export_file(path->string(), &model.file);
                if (!result.first) throw std::runtime_error(result.second);
            }
            else if (command == "file.export.tds") {
                const auto result = e3d_tds::export_file(path->string(), &model.file);
                if (!result.first) throw std::runtime_error(result.second);
            }
            else {
                e3d_rib::write(path->string().c_str(), &model.file);
            }
            io.set_message("Exported " + path->filename().string());
            return;
        }
        else if (command == "file.delete") {
            if (state.file.empty() || state.file == "new") {
                throw std::invalid_argument("the current model has no saved file");
            }
            if (!confirm_delete_file(window, state.file)) return;
            const bool removed = std::filesystem::remove(state.file);
            if (!removed) {
                throw std::runtime_error("the current file does not exist");
            }
            io.set_message("Deleted file: " + state.file);
            return;
        }
        else if (command == "objects.show_all") {
            state = MeshEdge_objects::show_all(state);
        }
        else if (command == "objects.hide_all") {
            state = MeshEdge_objects::hide_all(state);
        }
        else if (command == "objects.toggle_all") {
            state = MeshEdge_objects::toggle_all(state);
        }
        else if (command == "objects.hide_selected") {
            state = MeshEdge_objects::hide_selected(state);
        }
        else if (command == "objects.hide_unselected") {
            state = MeshEdge_objects::hide_unselected(state);
        }
        else if (command.starts_with("objects.toggle.")) {
            const std::string id_text = command.substr(
                std::string("objects.toggle.").size());
            size_t parsed = 0;
            const int id = std::stoi(id_text, &parsed);
            if (parsed != id_text.size()) {
                throw std::invalid_argument("invalid object id in visibility command");
            }
            state = MeshEdge_objects::toggle_visibility(id, state);
        }
        else if (command.starts_with("objects.rename.")) {
            const std::string id_text = command.substr(
                std::string("objects.rename.").size());
            size_t parsed = 0;
            const int id = std::stoi(id_text, &parsed);
            if (parsed != id_text.size()) {
                throw std::invalid_argument("invalid object id in rename command");
            }
            const auto shape = state.shapes.find(id);
            if (shape == state.shapes.end()) {
                throw std::invalid_argument("only visible objects can be renamed");
            }
            const std::optional<std::string> name = input_dialog(
                window, "Rename Object", "New name:", shape->second.name);
            if (!name) return;
            if (*name != shape->second.name) {
                shape->second.name = *name;
                state.saved = false;
                record_undo = true;
                io.set_message("Renamed object: " + *name);
            }
        }
        else if (command == "help.about") {
            const std::string message =
                std::string("MeshEdge a Wings3D in C++\nVersion ") + MeshEdge_version_text;
            if (SDL_ShowSimpleMessageBox(SDL_MESSAGEBOX_INFORMATION,
                                         "About MeshEdge", message.c_str(), window) != 0) {
                throw std::runtime_error(std::string("Could not display About dialog: ") +
                                         SDL_GetError());
            }
            return;
        }
        else if (command.starts_with("edit.") ||
                 command.starts_with("tools.") || command.starts_with("objects.") ||
                 command.starts_with("body.") || command.starts_with("help.") ||
                 command == "menu.unavailable" ||
                 command.starts_with("unsupported.")) {
            io.set_message("Command requires a ported backend: " + command);
            return;
        }
        else {
            io.set_message("Unknown menu command: " + command);
            return;
        }

        const bool tool_transform = command.starts_with("tools.align.") ||
            command.starts_with("tools.center.") ||
            command.starts_with("tools.scale_to_bb.") ||
            command.starts_with("tools.scale_to_bb_prop.") ||
            command.starts_with("tools.move_to_bb.");
        const bool scene_change = command.starts_with("shape.") ||
            command.starts_with("edge.") || command.starts_with("face.") ||
            command.starts_with("vertex.") || command.starts_with("body.");
        record_undo = record_undo || scene_change || tool_transform ||
            command.starts_with("select.");
        if (record_undo) {
            if (scene_change || tool_transform) state.saved = false;
            undo_history = MeshEdge_undo::save(before, undo_history).second;
        }
    }
    catch (const std::exception& error) {
        state = before;
        io.set_message("Command failed: " + std::string(error.what()));
    }
}

// ============================================================================
// Entry point
// ============================================================================

int main(int argc, char* argv[]) {
    // Initialize SDL and graphics

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::cerr << "SDL initialization failed: "
            << SDL_GetError() << std::endl;
        return 1;
    }

    // Create window
    const Uint32 window_flags = SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE;

    SDL_Window* window = SDL_CreateWindow("MeshEdge 3D",
                                          SDL_WINDOWPOS_CENTERED,
                                          SDL_WINDOWPOS_CENTERED,
                                          800, 600,
                                          window_flags);

    if (window == nullptr) {
        std::cerr << "Window creation failed: "
            << SDL_GetError() << std::endl;
        SDL_Quit();
        return 1;
    }

    // Create the SDL2 renderer used by the interface
    SDL_Renderer* renderer = SDL_CreateRenderer(
        window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);

    if (renderer == nullptr) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }

    if (renderer == nullptr) {
        std::cerr << "Renderer creation failed: "
            << SDL_GetError() << std::endl;
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    {
        MeshEdge_io io;
        io.init(renderer, 800, 600);
        st_t state;
        undo_t undo_history = MeshEdge_undo::create(UNDO_LEVELS);

        // Create default cube on startup
        try {
            state = MeshEdge_shapes::cube(state);
        }
        catch (const std::exception& error) {
            io.set_message("Failed to create default shape: " + std::string(error.what()));
        }

        // Main loop
        bool running = true;
        std::optional<drag_session_t> active_drag;
        bool flyaround_enabled = false;
        auto next_flyaround = std::chrono::steady_clock::time_point::max();
        while (running) {
            // Handle events
            SDL_Event event;

            while (SDL_PollEvent(&event)) {
                if (active_drag) {
                    if (event.type == SDL_MOUSEMOTION) {
                        try {
                            state = active_drag->preview(
                                event.motion.x - active_drag->start_x,
                                event.motion.y - active_drag->start_y);
                        }
                        catch (const std::exception& error) {
                            state = active_drag->undo_state;
                            active_drag.reset();
                            io.set_message("Transform failed: " +
                                           std::string(error.what()));
                        }
                        continue;
                    }
                    if (event.type == SDL_MOUSEBUTTONUP) {
                        if (event.button.button == SDL_BUTTON_RIGHT) {
                            state = active_drag->undo_state;
                            active_drag.reset();
                            io.clear_message();
                        }
                        else if (event.button.button == SDL_BUTTON_LEFT) {
                            try {
                                const st_t original = active_drag->undo_state;
                                state = active_drag->commit(state);
                                state.saved = false;
                                undo_history = MeshEdge_undo::save(
                                    original, undo_history).second;
                                io.clear_message();
                            }
                            catch (const std::exception& error) {
                                state = active_drag->undo_state;
                                io.set_message("Transform failed: " +
                                               std::string(error.what()));
                            }
                            active_drag.reset();
                        }
                        continue;
                    }
                    if (event.type == SDL_KEYDOWN &&
                        event.key.keysym.sym == SDLK_ESCAPE) {
                        state = active_drag->undo_state;
                        active_drag.reset();
                        io.clear_message();
                        continue;
                    }
                }

                const io_action_t action = io.handle_event(event, state);
                if (action.kind == io_action_kind_t::quit) {
                    running = false;
                    break;
                }
                if (action.kind == io_action_kind_t::camera_motion) {
                    const double dx = static_cast<double>(action.delta_x) / 5.0;
                    const double dy = static_cast<double>(action.delta_y) / 5.0;
                    const Uint16 modifiers = SDL_GetModState();
                    if ((modifiers & KMOD_SHIFT) != 0) {
                        state.pan_x += static_cast<float>(dx);
                        state.pan_y -= static_cast<float>(dy);
                    }
                    else if ((modifiers & KMOD_CTRL) != 0) {
                        state.distance = std::clamp(
                            state.distance - dy, 0.5, 500.0);
                    }
                    else {
                        state.camera.azimuth += dx;
                        state.camera.elevation = std::clamp(
                            state.camera.elevation +
                            static_cast<double>(action.delta_y) / 10.0,
                            15.0, 89.5);
                    }
                }
                else if (action.kind == io_action_kind_t::camera_zoom) {
                    state.distance = std::clamp(
                        state.distance * std::pow(0.85, action.delta_y),
                        0.5, 500.0);
                }
                else if (action.kind == io_action_kind_t::camera_start ||
                         action.kind == io_action_kind_t::camera_stop) {
                    // Camera drag lifetime is tracked by MeshEdge_io.
                }
                else if (action.kind == io_action_kind_t::select_mode) {
                    if (action.value == "deselect") {
                        state.sel.clear();
                    }
                    else {
                        state = MeshEdge_sel::convert_selection(action.value, state);
                    }
                }
                else if (action.kind == io_action_kind_t::select_item) {
                    const auto selected = std::lower_bound(
                        state.sel.begin(), state.sel.end(), action.shape_id,
                        [](const selection_item_t& entry, int shape_id) {
                            return entry.first < shape_id;
                        });
                    if (selected == state.sel.end() ||
                        selected->first != action.shape_id) {
                        state.sel.insert(
                            selected,
                            { action.shape_id, std::set<int>{ action.item_id } });
                    }
                    else if (selected->second.erase(action.item_id) == 0) {
                        selected->second.insert(action.item_id);
                    }
                    else if (selected->second.empty()) {
                        state.sel.erase(selected);
                    }
                }
                else if (action.kind == io_action_kind_t::toggle_view) {
                    if (action.value == "ground") state.opts.ground = !state.opts.ground;
                    else if (action.value == "axes") state.opts.axes = !state.opts.axes;
                    else if (action.value == "wire") state.opts.wire = !state.opts.wire;
                    else if (action.value == "smooth") state.opts.smooth = !state.opts.smooth;
                    else if (action.value == "ortho") state.opts.ortho = !state.opts.ortho;
                }
                else if (action.kind == io_action_kind_t::menu_command) {
                    apply_menu_command(action.value, state, io, window, running,
                                       undo_history, active_drag,
                                       flyaround_enabled, next_flyaround);
                }
            }
            if (!running) break;

            const auto now = std::chrono::steady_clock::now();
            if (flyaround_enabled && now >= next_flyaround) {
                state.camera.azimuth += 1.0;
                next_flyaround = now + std::chrono::milliseconds(60);
            }

            io.update(state);
            SDL_RenderPresent(renderer);
        }

        io.clear_message();
        io.clear_menu_selection();
    }
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}