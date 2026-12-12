// MeshEdge_util.cpp - Utility functions for Wings 3D
// Converted from MeshEdge_util.erl
//
#ifndef MESHEDGE_UTIL_H
#define MESHEDGE_UTIL_H

#include "MeshEdge.h"
#include <vector>
#include <map>
#include <set>
#include <algorithm>
#include <fstream>
#include <ctime>
#include <chrono>
#include <iostream>
#include <iterator>
#include <sstream>
#include <iomanip>
#include <utility>
#include <stdexcept>
#include <tuple>
#include <type_traits>

// Type aliases for convenience (matching wings.h definitions)
typedef shape_t Shape;
typedef we_t We;
typedef vtx_t Vertex;
typedef edge_t Edge;
typedef face_t Face;
typedef st_t MeshEdge_st;

// GLAD includes - vendor location: E:/Projects/MeshEdge_08/vendor/Glad2/
#include "../../vendor/Glad2/include/glad/glad.h"

struct MeshEdge_util {
    using ShareType = glm::vec3;

    // Internal iterator class to replace gb_trees:iterator
    template<typename Key, typename Value>
    class GbTreeIterator {
    public:
        using iterator_category = std::input_iterator_tag;
        using value_type = std::pair<const Key, Value>;
        using difference_type = std::ptrdiff_t;
        using pointer = const value_type*;
        using reference = const value_type&;

    private:
        GbTreeIterator(std::map<Key, Value>* tree, typename std::map<Key, Value>::iterator it)
            : m_tree(tree), m_it(it) {}

    public:
        bool operator==(const GbTreeIterator& other) const {
            return m_it == other.m_it;
        }

        bool operator!=(const GbTreeIterator& other) const {
            return !(*this == other);
        }

        reference operator*() const {
            return *m_it;
        }

        pointer operator->() const {
            return &*m_it;
        }

        GbTreeIterator& operator++() {
            if (m_it != m_tree->end()) {
                ++(m_it);
            }
            return *this;
        }

        GbTreeIterator operator++(int) {
            GbTreeIterator temp = *this;
            ++(*this);
            return temp;
        }

    private:
        std::map<Key, Value>* m_tree;
        typename std::map<Key, Value>::iterator m_it;
    };

    // Erlang's tuple sharing has no mutable-reference equivalent for glm values.
    inline glm::vec3 share(const glm::vec3& value) {
        return value;
    }

    inline glm::vec3 share(float x, float y, float z) {
        return { x, y, z };
    }

    // make_vector - create standard basis vectors or special types
    inline std::vector<float> make_vector(const std::string& type) {
        if (type == "x") return { 1.0f, 0.0f, 0.0f };
        else if (type == "y") return { 0.0f, 1.0f, 0.0f };
        else if (type == "z") return { 0.0f, 0.0f, 1.0f };
        else if (type == "free") return {}; // free vector
        else if (type == "normal") return {}; // normal vector
        else if (type == "intrude") return {}; // intruded vertex
        return {};
    }

    inline std::vector<float> ask(bool yes, const std::vector<std::tuple<std::string, float, float, float>>& questions) {
        std::vector<float> defaults;
        if (yes) {
            defaults = std::vector<float>(questions.size());
        }
        else {
            for (const auto& q : questions) {
                defaults.push_back(std::get<1>(q));
            }
        }

        // Simplified version - in real implementation would use MeshEdge_getline
        return defaults;
    }

    inline std::vector<float> ask(const std::vector<std::tuple<std::string, float, float, float>>& questions) {
        std::vector<float> results(questions.size());

        for (size_t i = 0; i < questions.size(); ++i) {
            const auto& q = questions[i];
            std::string prompt = std::get<0>(q);
            float default_val = std::get<1>(q);

            // Simplified - would use MeshEdge_getline in real implementation
            results[i] = default_val;
        }

        return results;
    }

    // fold_shape - iterate over all shapes
    template<typename Func, typename AccType>
    AccType fold_shape(Func f, AccType acc, const std::map<int, Shape>& shapes) {
        for (const auto& pair : shapes) {
            acc = f(pair.second, acc);
        }
        return acc;
    }

    // fold_face - iterate over all faces in a wing
    template<typename Func, typename AccType>
    AccType fold_face(Func f, AccType acc, const We& we) {
        for (const auto& pair : we.fs) {
            acc = f(pair.first, pair.second, acc);
        }
        return acc;
    }

    // fold_vertex - iterate over all vertices in a wing
    template<typename Func, typename AccType>
    AccType fold_vertex(Func f, AccType acc, const We& we) {
        for (const auto& pair : we.vs) {
            acc = f(pair.first, pair.second, acc);
        }
        return acc;
    }

    // fold_edge - iterate over all edges in a wing
    template<typename Func, typename AccType>
    AccType fold_edge(Func f, AccType acc, const We& we) {
        for (const auto& pair : we.es) {
            acc = f(pair.first, pair.second, acc);
        }
        return acc;
    }

    // foreach_shape - iterate over all shapes
    template<typename Func>
    void foreach_shape(Func f, const std::map<int, Shape>& shapes) {
        for (const auto& pair : shapes) {
            f(pair.first, pair.second);
        }
    }

    // foreach_face - iterate over all faces in a wing or shape containing a wing
    template<typename Func>
    void foreach_face(Func f, const We& we) {
        for (const auto& pair : we.fs) {
            f(pair.first, pair.second, we);
        }
    }

    // foreach_edge - iterate over all edges in a wing or shape containing a wing
    template<typename Func>
    void foreach_edge(Func f, const We& we) {
        for (const auto& pair : we.es) {
            f(pair.first, pair.second, we);
        }
    }

    // average_normals - compute averaged normals using sofs library
    inline std::vector<std::pair<float, std::vector<float>>> average_normals(const std::vector<float>& vertices) {
        // This would use the sofs library in Erlang
        // For now, return empty result - implementation depends on sofs availability
        return {};
    }

    // Timing utility
    template<typename Func>
    auto tc(Func&& f) -> std::pair<double, std::invoke_result_t<Func>> {
        auto start = std::chrono::high_resolution_clock::now();

        try {
            auto result = f();

            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            double time_ms = duration.count() / 1000.0;

            std::cout << "Time: " << time_ms << std::endl;

            return { time_ms, result };
        }
        catch (const std::exception& e) {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            double time_ms = duration.count() / 1000.0;

            std::cout << "Time: " << time_ms << std::endl;
            throw;
        }
    }

    // Crasch log writing functions

    using crash_frame = std::tuple<std::string, std::string, std::vector<float>>;

    inline std::string crasch_log(const std::vector<crash_frame>& backtrace) {
        std::string logName = "MeshEdge_crasch.dump";

        std::ofstream file(logName, std::ios::out);
        if (!file.is_open()) {
            throw std::runtime_error("Failed to open crash log: " + logName);
        }

        file << "Crashed in:\n";
        for (const auto& entry : backtrace) {
            const auto& [mod, fun, args] = entry;
            file << mod << ":" << fun << " [";
            for (std::size_t i = 0; i < args.size(); ++i) {
                if (i != 0) file << ", ";
                file << args[i];
            }
            file << "]\n";
        }
        file << "\n\n";
        if (!file) {
            throw std::runtime_error("Failed while writing crash log: " + logName);
        }
        return logName;
    }

    inline void open_log_file(const std::string& name) {
        std::ofstream file(name, std::ios::out);
        if (!file.is_open()) {
            throw std::runtime_error("Failed to open log file: " + name);
        }

        const auto now = std::time(nullptr);
        std::tm tinfo{};
        if (localtime_s(&tinfo, &now) != 0) {
            throw std::runtime_error("Failed to read local time");
        }
        std::ostringstream oss;
        oss << std::put_time(&tinfo, "%Y-%m-%d_%H-%M");
        file << "Dump written " << oss.str() << "\n";
    }

    inline void arg(std::ofstream& file, int num) {
        file << "Argument #" << num << ":\n";
    }

    inline void dump_we(std::ofstream& file, const We& we) {
        dump_vertices(file, we.vs);
        dump_edges(file, we.es);
        dump_faces(file, we.fs);
    }

    inline void dump_shape(std::ofstream& file, const Shape& shape) {
        dump_we(file, shape.sh);
    }

    inline void dump_vertices(std::ofstream& file, const std::map<int, Vertex>& vertices) {
        file << "\n";
        file << "Vertex table\n";
        file << "============\n\n";

        for (const auto& pair : vertices) {
            show_vertex(file, pair.first, pair.second);
        }
    }

    inline void show_vertex(std::ofstream& file, int id, const Vertex& vertex) {
        // Show vertex information in OBJ format
        file << "v " << static_cast<float>(vertex.pos[0]) << " "
            << static_cast<float>(vertex.pos[1]) << " "
            << static_cast<float>(vertex.pos[2]) << "\n";
    }

    inline void show_edge(std::ofstream& file, int id, const Edge& edge) {
        // Show edge information in OBJ format (simplified)
        // In full implementation would write proper edge data
        file << "# Edge " << id << ": vs=" << edge.vs << " ve=" << edge.ve << "\n";
    }

    inline void dump_edges(std::ofstream& file, const std::map<int, Edge>& edges) {
        file << "\n";
        file << "Edge table\n";
        file << "===========\n\n";

        for (const auto& pair : edges) {
            show_edge(file, pair.first, pair.second);
        }
    }

    inline void dump_faces(std::ofstream& file, const std::map<int, Face>& faces) {
        file << "\n";
        file << "Face table\n";
        file << "===========\n\n";

        for (const auto& pair : faces) {
            show_face(file, pair.first, pair.second);
        }
    }

    inline void show_face(std::ofstream& file, int id, const Face& face) {
        // Show face information in OBJ format
        file << "f ";
        for (int i = 0; i < 3; i++) {
            if (i > 0) file << " ";
            file << (i + 1); // Simplified - would use proper vertex indices
        }
        file << "\n";
    }

    inline std::vector<int> walk_face_cw(const Face& face, int edge_id, const We& we) {
        // Get the main edge of this face
        Edge main_edge = we.es.at(edge_id);  // Use explicit ID or get from face.edge

        // For clockwise traversal around a face, follow ltsu (left traversal successor)
        // Start from the current edge and traverse around the face
        std::vector<int> acc;
        int curr_edge = main_edge.ltsu;  // Start at left traversal successor

        do {
            acc.push_back(curr_edge);
            // Move to next edge in clockwise direction (follow ltsu)
            const Edge& curr = we.es.at(curr_edge);
            curr_edge = curr.ltsu;
        } while (curr_edge != main_edge.ltsu && !acc.empty());

        return acc;
    }

    inline std::vector<int> walk_face_ccw(const Face& face, int edge_id, const We& we) {
        // Get the main edge of this face
        Edge main_edge = we.es.at(edge_id);  // Use explicit ID or get from face.edge

        // For counter-clockwise traversal around a face, follow rtsu (right traversal successor)
        std::vector<int> acc;
        int curr_edge = main_edge.rtsu;  // Start at right traversal successor

        do {
            acc.push_back(curr_edge);
            // Move to next edge in counter-clockwise direction (follow rtsu)
            const Edge& curr = we.es.at(curr_edge);
            curr_edge = curr.rtsu;
        } while (curr_edge != main_edge.rtsu && !acc.empty());

        return acc;
    }

    inline void validate_vertex_tab(const We& we) {
        // Simplified validation - actual implementation would check vertex/edge consistency
        (void)we;
    }

    inline void validate_edge_rec(const Edge& edge, const We& we) {
        // Simplified validation - actual implementation would check edge consistency
        (void)edge;
        (void)we;
    }

    // Debug utilities - uses GL error checking from glad/SDL2

    inline void check_error(const std::string& mod, int line) {
        // Use OpenGL error checking via glad
        GLenum err = glGetError();

        if (err != GL_NO_ERROR) {
            const char* error_str;
            switch (err) {
            case GL_INVALID_VALUE:     error_str = "GL_INVALID_VALUE"; break;
            case GL_INVALID_ENUM:      error_str = "GL_INVALID_ENUM"; break;
            case GL_INVALID_OPERATION: error_str = "GL_INVALID_OPERATION"; break;
            case GL_STACK_OVERFLOW:    error_str = "GL_STACK_OVERFLOW"; break;
            case GL_STACK_UNDERFLOW:   error_str = "GL_STACK_UNDERFLOW"; break;
            case GL_OUT_OF_MEMORY:     error_str = "GL_OUT_OF_MEMORY"; break;
            default:                   error_str = "Unknown GL error"; break;
            }

            std::cerr << mod << ", line " << line << ": " << error_str << std::endl;

            // In production, would call erlang:fault(gl_error) equivalent
        }
    }

    inline std::vector<std::vector<int>> fill_holes(std::vector<std::pair<int, int>> bad_edges, const We& we) {
        // Build adjacency list from existing edges
        std::map<int, std::vector<int>> adj;
        for (const auto& [id, edge] : we.es) {
            // Add left and right traversal successors as neighbors
            int ltpr = edge.ltsu;  // left traversal predecessor
            int ltsu = edge.ltpr;   // left traversal successor
            int rtpr = edge.rtsu;   // right traversal predecessor
            int rtsu = edge.rtpr;   // right traversal successor

            adj[edge.vs].push_back(ltpr);
            adj[edge.ve].push_back(ltsu);
        }

        // Find holes using strong components (simplified - just return bad edges as holes)
        std::vector<std::vector<int>> holes;
        for (const auto& [id, edge] : we.es) {
            if (we.fs.find(id) == we.fs.end()) {
                // This edge is not part of any face - it's a hole
                std::vector<int> hole = { edge.vs, edge.ve };
                holes.push_back(hole);
            }
        }
        return holes;
    }
};

#endif