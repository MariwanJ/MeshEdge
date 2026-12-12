#include "e3d_obj.h"

#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <memory>
#include <filesystem>
#include <iomanip>
#include <cctype>
#include <algorithm>
#include <cmath>
#include <map>
#include <glm/gtc/matrix_inverse.hpp>
#include "e3d_mesh.h"

namespace {
    std::string trim_obj_text(std::string text) {
        const std::size_t first = text.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) return {};
        const std::size_t last = text.find_last_not_of(" \t\r\n");
        return text.substr(first, last - first + 1);
    }
}

int parse_obj_index(const std::string& text, std::size_t count) {
    std::size_t consumed = 0;
    const int raw_index = std::stoi(text, &consumed);
    if (consumed != text.size() || raw_index == 0) {
        throw std::invalid_argument("Invalid OBJ index: " + text);
    }

    const long long index = raw_index > 0
        ? static_cast<long long>(raw_index) - 1
        : static_cast<long long>(count) + raw_index;
    if (index < 0 || index >= static_cast<long long>(count)) {
        throw std::out_of_range("OBJ index is outside the data parsed so far: " + text);
    }
    return static_cast<int>(index);
}

std::vector<std::string> split_face_reference(const std::string& reference) {
    std::vector<std::string> fields;
    std::size_t start = 0;
    while (true) {
        const std::size_t slash = reference.find('/', start);
        fields.push_back(reference.substr(start, slash == std::string::npos
                                          ? std::string::npos
                                          : slash - start));
        if (slash == std::string::npos) {
            break;
        }
        start = slash + 1;
    }
    return fields;
}

e3d_object_t* e3d_obj::read(const char* filename) {
    if (!filename) {
        throw std::invalid_argument("OBJ filename cannot be null");
    }

    std::ifstream file(filename);
    if (!file.is_open()) {
        throw std::runtime_error(std::string("Failed to open OBJ file: ") + filename);
    }
    return read(file);
}

e3d_object_t* e3d_obj::read(std::ifstream& file) {
    auto object = std::make_unique<e3d_object_t>();
    std::string line;
    while (std::getline(file, line)) {
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#') {
            continue;
        }
        parse(line.substr(first), *object);
    }
    if (file.bad()) {
        throw std::runtime_error("Failed while reading OBJ file");
    }
    return object.release();
}

void e3d_obj::parse(const std::string& line, e3d_object_t& object) {
    std::istringstream input(line);
    std::string tag;
    input >> tag;

    if (tag == "v") {
        glm::vec3 vertex;
        if (!(input >> vertex.x >> vertex.y >> vertex.z)) {
            throw std::invalid_argument("Malformed OBJ vertex");
        }
        object.v.push_back(vertex);
    }
    else if (tag == "vt") {
        glm::vec2 texture;
        if (!(input >> texture.x >> texture.y)) {
            throw std::invalid_argument("Malformed OBJ texture coordinate");
        }
        object.vt.push_back(texture);
    }
    else if (tag == "vn") {
        glm::vec3 normal;
        if (!(input >> normal.x >> normal.y >> normal.z)) {
            throw std::invalid_argument("Malformed OBJ normal");
        }
        object.vn.push_back(normal);
    }
    else if (tag == "f") {
        e3d_face_t face{};
        face.vis = -1;
        bool has_all_texture_indices = true;
        std::string reference;
        while (input >> reference) {
            const auto fields = split_face_reference(reference);
            if (fields.empty() || fields[0].empty()) {
                throw std::invalid_argument("OBJ face reference has no vertex index");
            }

            face.vs.push_back(parse_obj_index(fields[0], object.v.size()));
            if (fields.size() > 1 && !fields[1].empty()) {
                face.tx.push_back(parse_obj_index(fields[1], object.vt.size()));
            }
            else {
                has_all_texture_indices = false;
            }
            if (fields.size() > 2 && !fields[2].empty()) {
                (void)parse_obj_index(fields[2], object.vn.size());
            }
        }

        if (face.vs.size() < 3) {
            throw std::invalid_argument("OBJ face must contain at least three vertices");
        }
        if (!has_all_texture_indices) {
            face.tx.clear();
        }
        object.f.push_back(std::move(face));
        object.face_material_names.push_back(object.current_material);
    }
    else if (tag == "g" && object.name.empty()) {
        input >> object.name;
    }
    else if (tag == "usemtl" || tag == "mtllib") {
        std::string value;
        std::getline(input, value);
        value = trim_obj_text(std::move(value));
        if (tag == "usemtl") {
            object.current_material = std::move(value);
        }
        else if (!value.empty()) {
            object.matlibs.push_back(std::move(value));
        }
    }
}

std::pair<bool, e3d_file_t*> e3d_obj::import(const std::string& name) {
    if (name.empty()) return { false, nullptr };

    std::ifstream input(name);
    if (!input.is_open()) return { false, nullptr };

    std::unique_ptr<e3d_object_t> parsed(read(input));
    if (parsed->name.empty()) {
        parsed->name = std::filesystem::path(name).stem().string();
    }

    auto file = std::make_unique<e3d_file_t>();
    const std::filesystem::path obj_path(name);
    std::map<std::string, int> material_indices;
    for (const std::string& library : parsed->matlibs) {
        std::unique_ptr<e3d_file_t> material_file(
            read_matlib(library, obj_path.parent_path().string()));
        if (!material_file) continue;
        for (e3d_material_t& material : material_file->mat) {
            const int index = static_cast<int>(file->mat.size());
            material_indices.emplace(material.name, index);
            file->mat.push_back(std::move(material));
        }
    }
    for (std::size_t i = 0; i < parsed->f.size() &&
         i < parsed->face_material_names.size(); ++i) {
        const auto material = material_indices.find(parsed->face_material_names[i]);
        if (material != material_indices.end()) {
            parsed->f[i].mat.push_back(material->second);
        }
    }

    auto mesh = std::make_unique<e3d_mesh_t>();
    mesh->name = parsed->name;
    mesh->type = "polygon";
    mesh->vs = parsed->v;
    mesh->fs = parsed->f;
    parsed->obj = mesh.release();

    file->objs.push_back(*parsed);
    parsed->obj = nullptr;
    return { true, file.release() };
}

glm::vec3 e3d_obj::parse_matlib_line(const std::string& line) {
    std::istringstream input(line);
    glm::vec3 color;
    if (!(input >> color.r >> color.g >> color.b)) {
        throw std::invalid_argument("Malformed MTL color");
    }
    return color;
}

e3d_file_t* e3d_obj::read_matlib(const std::string& name,
                                 const std::string& directory) {
    const std::filesystem::path path = std::filesystem::path(directory) / name;
    std::ifstream input(path);
    if (!input.is_open()) return nullptr;

    auto file = std::make_unique<e3d_file_t>();
    e3d_material_t* current = nullptr;
    std::string line;
    while (std::getline(input, line)) {
        const std::string content = trim_obj_text(std::move(line));
        if (content.empty() || content.front() == '#') continue;

        std::istringstream fields(content);
        std::string tag;
        fields >> tag;
        if (tag == "newmtl") {
            std::string material_name;
            std::getline(fields, material_name);
            material_name = trim_obj_text(std::move(material_name));
            if (material_name.empty()) {
                throw std::invalid_argument("MTL material has no name");
            }
            e3d_material_t material{};
            material.name = std::move(material_name);
            material.ambient = glm::vec3(0.0f);
            material.diffuse = glm::vec3(1.0f);
            material.specular = glm::vec3(1.0f);
            material.shininess = 0.8f;
            material.opacity = 1.0f;
            file->mat.push_back(std::move(material));
            current = &file->mat.back();
            continue;
        }
        if (!current) continue;

        if (tag == "Ka" || tag == "Kd" || tag == "Ks") {
            const glm::vec3 color = parse_matlib_line(content.substr(tag.size()));
            if (tag == "Ka") current->ambient = color;
            else if (tag == "Kd") current->diffuse = color;
            else current->specular = color;
        }
        else if (tag == "Ns") {
            float value = 0.0f;
            if (!(fields >> value)) throw std::invalid_argument("Malformed MTL shininess");
            current->shininess = std::clamp(value / 100.0f, 0.0f, 1.0f);
        }
        else if (tag == "d" || tag == "Tr") {
            float value = 0.0f;
            if (!(fields >> value)) throw std::invalid_argument("Malformed MTL opacity");
            current->opacity = std::clamp(tag == "Tr" ? 1.0f - value : value,
                                          0.0f, 1.0f);
        }
        else if (tag == "map_Kd") {
            std::getline(fields, current->diffuse_map);
            current->diffuse_map = trim_obj_text(std::move(current->diffuse_map));
        }
    }
    if (input.bad()) {
        throw std::runtime_error("Failed while reading MTL file: " + path.string());
    }
    return file.release();
}

std::pair<bool, std::string> e3d_obj::export_file(const std::string& name,
                                                  const e3d_file_t* file) {
    if (name.empty()) return { false, "empty filename" };
    if (!file) return { false, "null OBJ file" };

    try {
        const std::filesystem::path obj_path(name);
        std::filesystem::path mtl_path = obj_path;
        mtl_path.replace_extension(".mtl");

        std::vector<e3d_material_t> materials = file->mat;
        bool has_assigned_faces = false;
        bool has_unassigned_faces = false;
        for (const e3d_object_t& object : file->objs) {
            if (!object.obj) {
                throw std::invalid_argument("OBJ object has no mesh");
            }
            for (const e3d_face_t& face : object.obj->fs) {
                if (face.vs.size() < 3) {
                    throw std::invalid_argument("OBJ face has fewer than three vertices");
                }
                const int index = face.mat.empty() ? -1 : face.mat.front();
                if (index >= 0 && static_cast<size_t>(index) < file->mat.size()) {
                    has_assigned_faces = true;
                }
                else {
                    has_unassigned_faces = true;
                }
            }
        }

        int default_material_index = -1;
        if (has_assigned_faces && has_unassigned_faces) {
            e3d_material_t default_material{};
            default_material.name = "DefaultMaterial";
            for (size_t suffix = 1; std::any_of(materials.begin(), materials.end(),
                                                [&default_material](const e3d_material_t& material) {
                                                    return material.name == default_material.name;
                                                }); ++suffix) {
                default_material.name = "DefaultMaterial_" + std::to_string(suffix);
            }
            default_material.ambient = glm::vec3(0.5f);
            default_material.diffuse = glm::vec3(1.0f);
            default_material.specular = glm::vec3(1.0f);
            default_material.shininess = 0.8f;
            default_material.opacity = 1.0f;
            default_material_index = static_cast<int>(materials.size());
            materials.push_back(std::move(default_material));
        }

        if (!materials.empty()) {
            std::ofstream material_file(mtl_path);
            if (!material_file.is_open()) {
                return { false, "could not open material file: " + mtl_path.string() };
            }
            material_file << "# Exported from " << file->creator << '\n'
                << std::setprecision(9);
            for (const e3d_material_t& material : materials) {
                material_file << "newmtl " << material.name << '\n'
                    << "Ka " << material.ambient.r << ' '
                    << material.ambient.g << ' ' << material.ambient.b << '\n'
                    << "Kd " << material.diffuse.r << ' '
                    << material.diffuse.g << ' ' << material.diffuse.b << '\n'
                    << "Ks " << material.specular.r << ' '
                    << material.specular.g << ' ' << material.specular.b << '\n'
                    << "Ns " << std::clamp(material.shininess, 0.0f, 1.0f) *
                    100.0f << '\n'
                    << "d " << material.opacity << '\n';
                if (!material.diffuse_map.empty()) {
                    material_file << "map_Kd " << material.diffuse_map << '\n';
                }
                material_file << '\n';
            }
            if (!material_file) {
                return { false, "failed while writing material file: " + mtl_path.string() };
            }
        }

        std::ofstream output(obj_path);
        if (!output.is_open()) {
            return { false, "could not open OBJ file: " + obj_path.string() };
        }
        output << "# Exported from " << file->creator << '\n' << std::setprecision(9);
        if (!materials.empty()) {
            output << "mtllib " << mtl_path.filename().string() << '\n';
        }

        size_t vertex_base = 1;
        size_t texture_base = 1;
        size_t normal_base = 1;
        for (const e3d_object_t& object : file->objs) {
            if (!object.obj) {
                throw std::invalid_argument("OBJ object has no mesh");
            }
            const e3d_mesh_t& mesh = *object.obj;
            std::string object_name = object.name.empty() ? "Object" : object.name;
            for (char& ch : object_name) {
                if (std::isspace(static_cast<unsigned char>(ch)) || ch == '#') {
                    ch = '_';
                }
            }

            output << "# " << mesh.vs.size() << " vertices, "
                << mesh.fs.size() << " faces\n"
                << "g " << object_name << '\n';
            const glm::mat3 linear_transform(mesh.matrix);
            const float determinant = glm::determinant(linear_transform);
            if (!std::isfinite(determinant) || std::fabs(determinant) < 1.0e-8f) {
                throw std::invalid_argument("OBJ object has a singular transform");
            }
            const glm::mat3 normal_transform =
                glm::transpose(glm::inverse(linear_transform));
            const float normal_orientation = determinant < 0.0f ? -1.0f : 1.0f;
            for (const glm::vec3& vertex : mesh.vs) {
                const glm::vec4 transformed = mesh.matrix * glm::vec4(vertex, 1.0f);
                if (!std::isfinite(transformed.w) || std::fabs(transformed.w) < 1.0e-8f) {
                    throw std::invalid_argument("OBJ object transform produced an invalid vertex");
                }
                output << "v " << transformed.x / transformed.w << ' '
                    << transformed.y / transformed.w << ' '
                    << transformed.z / transformed.w << '\n';
            }
            for (const glm::vec2& coordinate : mesh.tx) {
                output << "vt " << coordinate.x << ' ' << coordinate.y << '\n';
            }

            e3d_mesh_t normal_mesh = mesh;
            const std::vector<glm::vec3> normals = e3d_mesh::vertex_normals(&normal_mesh);
            for (const glm::vec3& normal : normals) {
                glm::vec3 transformed =
                    normal_orientation * normal_transform * normal;
                const float length = glm::length(transformed);
                if (std::isfinite(length) && length > 1.0e-8f) {
                    transformed /= length;
                }
                else {
                    transformed = glm::vec3(0.0f);
                }
                output << "vn " << transformed.x << ' ' << transformed.y << ' '
                    << transformed.z << '\n';
            }

            int current_material = -2;
            for (const e3d_face_t& face : mesh.fs) {
                int material_index = face.mat.empty() ? -1 : face.mat.front();
                if (material_index < 0 ||
                    static_cast<size_t>(material_index) >= file->mat.size()) {
                    material_index = default_material_index;
                }
                if (material_index >= 0 && material_index != current_material) {
                    output << "usemtl " << materials[material_index].name << '\n';
                }
                current_material = material_index;
                output << 'f';
                for (size_t corner = 0; corner < face.vs.size(); ++corner) {
                    const int vertex = face.vs[corner];
                    if (vertex < 0 || static_cast<size_t>(vertex) >= mesh.vs.size()) {
                        throw std::out_of_range("OBJ face vertex index is out of range");
                    }
                    output << ' ' << vertex_base + static_cast<size_t>(vertex);
                    const bool has_texture = corner < face.tx.size();
                    if (has_texture) {
                        const int texture = face.tx[corner];
                        if (texture < 0 || static_cast<size_t>(texture) >= mesh.tx.size()) {
                            throw std::out_of_range("OBJ face texture index is out of range");
                        }
                        output << '/' << texture_base + static_cast<size_t>(texture);
                    }
                    else if (!normals.empty()) {
                        output << '/';
                    }
                    if (!normals.empty()) {
                        output << '/' << normal_base + static_cast<size_t>(vertex);
                    }
                }
                output << '\n';
            }

            vertex_base += mesh.vs.size();
            texture_base += mesh.tx.size();
            normal_base += normals.size();
        }
        if (!output) {
            return { false, "failed while writing OBJ file: " + obj_path.string() };
        }
        return { true, "success" };
    }
    catch (const std::exception& error) {
        return { false, error.what() };
    }
}