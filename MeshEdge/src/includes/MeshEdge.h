// Based on Wings 3D 0.8
// Copyright (c) Björn Gustavsson and the Wings 3D contributors.
// See LICENSE-WINGS3D for the original license terms.
//
// C++ port Copyright (c) 2026 Mariwan Jalal
// Licensed under the MIT License. See LICENSE for details.

#ifndef MESHEDGE_H_
#define MESHEDGE_H_

#include <vector>
#include <string>
#include <set>
#include <map>
#include <deque>
#include <cmath>
#include <cfloat>
#include <functional>
#include <memory>
#include <iostream>
#include <cstdint>
#include <optional>
#include <variant>

 // GLM includes
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_access.hpp>
#include <glm/gtc/matrix_transform.hpp>

// OpenGL constants (from esdl/gl.hrl)
#define GL_DEPTH_BUFFER_BIT 0x00000100
#define GL_COLOR_BUFFER_BIT 0x00004000
//#define GL_TRIANGLES 7176

// SDL includes (conditional - defined in premake5.lua)
#ifdef NEED_ESDL
#include "SDL.h"
#include "SDL_events.h"
#include "SDL_video.h"
#include "SDL_keyboard.h"
#endif

// OpenGL includes (from esdl/gl.hrl)
#ifdef NEED_OPENGL
extern "C" {
#include "gl.h"
#include "glu.h"
}
#endif

// Version and constants from wings.hrl
#define MESHEDGE_VERSION 1.0
#define CHAR_HEIGHT 14
#define CHAR_WIDTH 7
#define LINE_HEIGHT (CHAR_HEIGHT + 3)
#define GROUND_GRID_SIZE 1.0f
#define CAMERA_DIST (8.0f * GROUND_GRID_SIZE)
#define MOUSE_DIVIDER 500
#define UNDO_LEVELS 32
#define HIT_BUF_SIZE 2048

// Material IDs from wings.hrl
constexpr int MAT_DEFAULT = -1;
constexpr int MAT_HOLE = -2;

// ============================================================================
// Basic geometric types
// ============================================================================

struct projected_point_t {
    int x;
    int y;
    float depth;
};

// triangle_t removed - not in original Erlang code

struct edge_t {
    int vs = 0;                    // Start vertex
    int ve = 0;                    // End vertex
    int lf = 0;                    // Left face
    int rf = 0;                    // Right face
    int ltpr = 0;                  // Left traversal predecessor
    int ltsu = 0;                  // Left traversal successor
    int rtpr = 0;                  // Right traversal predecessor
    int rtsu = 0;                  // Right traversal successor
};

struct face_t {
    int edge = 0;                  // Incident edge
    int mat = MAT_DEFAULT;         // Material for face
};

struct vtx_t {
    int edge = 0;                  // Incident edge
    glm::vec3 pos;                 // Position (X, Y, Z)
};

struct half_edge_info_t {
    int start_vertex;
    int end_vertex;
    int left_face;
    int right_face;
    int left_neighbor;
    int right_neighbor;
};

struct face_loop_t {
    int id;
    std::vector<int> edges;
    std::vector<int> vertices;
};

struct face_input_t {
    int id;
    int material;
    std::vector<int> vertices;
};

// ============================================================================
// Winged-edge data structure
// ============================================================================

struct we_t {
    std::map<int, edge_t> es;      // gb_tree containing edges
    std::map<int, vtx_t> vs;       // gb_tree containing vertices
    std::map<int, face_t> fs;      // gb_tree containing faces
    std::set<int> he;              // gb_sets containing hard edges
    int first_id = 0;              // First ID used
    int next_id = 100;             // Next free ID for vertices, edges, and faces
};

// ============================================================================
// Shape (object) record
// ============================================================================

struct shape_t {
    int id = 0;                    // Shape id
    std::string name;              // Shape name
    glm::mat4 matrix = glm::mat4(1.0f);  // Transformation matrix
    we_t sh;                       // The shape itself: an 'we' record
};

using Shape = shape_t;
using We = we_t;

// ============================================================================
// Selection types
// ============================================================================

using selection_item_t = std::pair<int, std::set<int>>;  // {Id, GbSet}
using hidden_selection_t = std::map<int, std::pair<std::string, std::set<int>>>;

// ============================================================================
// Material system types
// ============================================================================

struct material_texture_t {
    int width = 0;
    int height = 0;
    std::vector<std::uint8_t> rgb{};
};

using material_value_t = std::variant<glm::vec3, float, bool, std::string, material_texture_t>;

struct material_attribute_t {
    std::string name;
    material_value_t value;
};

struct material_t {
    int id = MAT_DEFAULT;
    std::string name = "";  // Material name for identification
    glm::vec3 ambient = glm::vec3(0.0f);
    glm::vec3 diffuse = glm::vec3(1.0f);
    glm::vec3 specular = glm::vec3(1.0f);
    float shininess = 32.0f;
    float opacity = 1.0f;
    bool twosided = false;
    std::string diffuse_map;
    std::optional<material_texture_t> texture;
    std::vector<material_attribute_t> attr;
};

// ============================================================================
// Display options record
// ============================================================================

struct opt_t {
    bool wire = false;             // Wireframe model (true/false)
    bool ground = true;            // Show ground plane (true/false)
    bool axes = true;              // Show axes
    bool ortho = false;            // Orthogonal view
    bool smooth = false;           // Smooth preview
};

// ============================================================================
// Camera record
// ============================================================================

struct camera_t {
    glm::vec3 pos = { 0.0f, 0.0f, CAMERA_DIST };  // Camera position
    double azimuth = 45.0;         // Azimuth angle
    double elevation = 30.0;       // Elevation angle
};

// ============================================================================
// State record (comprehensive)
// ============================================================================

struct st_t {
    std::map<int, Shape> shapes;   // All visible shapes (map by id)
    std::map<int, Shape> hidden;   // Hidden shapes (map by id)
    std::map<int, face_t> faces;   // Faces map (for quick access)
    std::string selmode = "body";  // Current selection mode: vertex/edge/face/body
    std::vector<selection_item_t> sel;  // Current selection: [{Id,GbSet}]
    hidden_selection_t hsel;       // Selection saved for hidden shapes
    std::vector<selection_item_t> ssel;   // Saved selection
    std::string sselmode = "face"; // Mode associated with the saved selection
    std::vector<glm::vec3> bb;     // Saved bounding box as {minimum, maximum}
    std::map<std::string, material_t> mat;   // Defined materials (GbTree)
    int next_tx = 100;             // Next OpenGL texture ID
    std::string drag = "undefined"; // Current drag information
    camera_t camera;               // Camera information or 'undefined'
    opt_t opts;                    // Options record
    std::string file;              // Current filename
    bool saved = false;            // True if model has been saved
    int onext = 100;               // Next object id to use
    double inf_r = 0.0;            // Radius of influence (for magnet)
    std::string last_command;      // Last repeatable modeling command
    std::string last_command_mode; // Selection mode for the last command
    glm::vec3 origo = { 0.0f, 0.0f, 0.0f };  // View origin point
    double distance = CAMERA_DIST; // View distance from origo
    float pan_x = 0.0f;            // Panning in X direction
    float pan_y = 0.0f;            // Panning in Y direction

    st_t() {
        // Initialize default materials
        const auto add_default = [this](const std::string& name, int id, const glm::vec3& color) {
            material_t material;
            material.id = id;
            material.ambient = color;
            material.diffuse = color;
            material.specular = glm::vec3(1.0f);
            mat.emplace(name, std::move(material));
            };
        add_default("default", MAT_DEFAULT, glm::vec3(0.5f));
        add_default("hole", MAT_HOLE, { 0.5f, 0.5f, 0.0f });
        add_default("black", 0, glm::vec3(0.0f));
        add_default("red", 1, { 1.0f, 0.0f, 0.0f });
        add_default("green", 2, { 0.0f, 1.0f, 0.0f });
        add_default("blue", 3, { 0.0f, 0.0f, 1.0f });
        add_default("white", 4, glm::vec3(1.0f));
    }
};

// ============================================================================
// Helper types for MeshEdge_we.cpp (winged-edge operations)
// ============================================================================

struct mat_t {
    glm::mat4x4 m = glm::mat4x4(1.0f);  // Identity matrix
};

// ---- build-time helper types
typedef std::pair<int, int> edge_name_t;                           // {Va,Vb}, Va < Vb
typedef std::vector<std::pair<int, std::vector<int>>> faces_t;     // {Material,Vs}

struct half_edge_t {
    int face = 0;
    edge_name_t pred, succ;
    bool operator<(const half_edge_t& other) const;
};

enum side_t { SIDE_LEFT = 0, SIDE_RIGHT = 1, SIDE_SAME = 2 };

struct raw_edge_t { edge_name_t name; half_edge_t l, r; };
struct numbered_edge_t { edge_name_t name; int edge = 0; half_edge_t l, r; };
struct bad_edge_t { edge_name_t name; std::set<std::pair<int, half_edge_t>> halves; };

// ---- rootset used by renumber/3
enum root_kind_t { ROOT_VERTEX = 0, ROOT_EDGE = 1, ROOT_FACE = 2, ROOT_BODY = 3 };
struct root_item_t { root_kind_t kind; std::vector<int> ids; bool is_list = false; };
typedef std::vector<root_item_t> rootset_t;

// ---- normals
struct pos_normal_t { glm::vec3 pos, normal; };
struct face_normals_t { int mat = MAT_DEFAULT; std::vector<pos_normal_t> vs; };

enum item_kind_t { ITEM_VERTEX = 0, ITEM_EDGE = 1, ITEM_FACE = 2 };

// ============================================================================
// Global helper functions (declared here, defined in wings.cpp)
// ============================================================================

std::string MeshEdge_caption(const std::string& filename);
std::string locate(const char* name);

#endif // MESHEDGE_H_