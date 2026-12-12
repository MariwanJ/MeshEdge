// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#include "MeshEdge.h"
#include "MeshEdge_view.h"
#include "MeshEdge_io.h"
#include "MeshEdge_material.h"
#include <filesystem>
#include <stdexcept>
#include <iostream>
#include <SDL.h>
#include "../vendor/Glad2/include/glad/glad.h"

 // OpenGL core profile context flag (from SDL2/GLAD)
#define SDL_GL_CONTEXT_CORE 0x934C

// ============================================================================
// Main Application State and Initialization
// ============================================================================

struct app_state_t {
    SDL_Window* window = nullptr;
    SDL_GLContext gl_context = nullptr;
    we_t current_shape;
    st_t state;
    MeshEdge_io io;
    bool running = true;
};

app_state_t g_app_state;

// ============================================================================
// File Location
// ============================================================================

std::string locate(const char* name) {
    if (name == nullptr || *name == '\0') {
        return {};
    }

    const std::filesystem::path requested(name);
    if (std::filesystem::is_regular_file(requested)) {
        return requested.string();
    }

    const std::filesystem::path module_directory =
        std::filesystem::path(__FILE__).parent_path();
    const std::filesystem::path module_path = module_directory / requested;
    if (std::filesystem::is_regular_file(module_path)) {
        return module_path.string();
    }

    const std::filesystem::path source_path =
        module_directory / ".." / ".." / "src" / requested;
    if (std::filesystem::is_regular_file(source_path)) {
        return source_path.lexically_normal().string();
    }

    return {};
}

// ============================================================================
// OpenGL Initialization
// ============================================================================

bool init_opengl(int width, int height) {
    // Set up OpenGL attributes
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_CORE);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    // Create window (SDL2.0.18+)
    g_app_state.window = SDL_CreateWindow(
        "MeshEdge",
        0, 0,  // position at top-left
        width, height,
        SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE
    );
    if (!g_app_state.window) {
        throw std::runtime_error(std::string("SDL_CreateWindow failed: ") + SDL_GetError());
    }

    // Create OpenGL context
    g_app_state.gl_context = SDL_GL_CreateContext(g_app_state.window);
    if (!g_app_state.gl_context) {
        throw std::runtime_error(std::string("SDL_GL_CreateContext failed: ") + SDL_GetError());
    }

    // Load GLAD (OpenGL loader)
    auto gl_load_proc = reinterpret_cast<GLADloadproc>(SDL_GL_GetProcAddress);
    if (!gladLoadGLLoader(gl_load_proc)) {
        throw std::runtime_error("Failed to load OpenGL functions with GLAD");
    }

    // Enable base OpenGL extensions
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    return true;
}

void cleanup_opengl() {
    if (g_app_state.gl_context) {
        SDL_GL_DeleteContext(g_app_state.gl_context);
    }
    if (g_app_state.window) {
        SDL_DestroyWindow(g_app_state.window);
    }
}

// ============================================================================
// Helper Functions
// ============================================================================

// ============================================================================
// View Functions
// ============================================================================

std::string MeshEdge_caption(const std::string& filename) {
    if (filename.empty()) {
        return "MeshEdge";
    }

    return "MeshEdge - " + std::filesystem::path(filename).filename().string();
}