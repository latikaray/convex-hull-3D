#pragma once
#include "Vec3.h"
#include <vector>
#include <array>
#include <fstream>
#include <sstream>
#include <string>
#include <stdexcept>

// Minimal Wavefront OBJ reader/writer.
// Only handles "v x y z" (vertex) and "f i j k" (triangular face) lines,
// which is all a convex hull needs. Written from scratch rather than
// using a library, so every parsing decision can be explained directly.

struct Mesh {
    std::vector<Vec3> vertices;
    std::vector<std::array<int, 3>> faces; // 0-based indices into vertices
};

inline Mesh loadOBJ(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open OBJ file: " + path);
    }

    Mesh mesh;
    std::string line;

    while (std::getline(file, line)) {
        if (line.empty() || line[0] == '#') continue;

        std::istringstream ss(line);
        std::string tag;
        ss >> tag;

        if (tag == "v") {
            double x, y, z;
            ss >> x >> y >> z;
            mesh.vertices.emplace_back(x, y, z);
        } else if (tag == "f") {
            // Faces in OBJ are 1-indexed, and may contain "v/vt/vn" tokens.
            // We only need the vertex index (the part before the first '/').
            std::array<int, 3> face{};
            for (int i = 0; i < 3; ++i) {
                std::string token;
                ss >> token;
                int slashPos = token.find('/');
                std::string idxStr = (slashPos == (int)std::string::npos)
                    ? token : token.substr(0, slashPos);
                face[i] = std::stoi(idxStr) - 1; // convert to 0-based
            }
            mesh.faces.push_back(face);
        }
        // Other tags (vt, vn, mtllib, usemtl, etc.) are intentionally ignored.
    }

    return mesh;
}

inline void writeOBJ(const std::string& path, const Mesh& mesh) {
    std::ofstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("Could not write OBJ file: " + path);
    }

    file << "# Convex hull output\n";
    for (const auto& v : mesh.vertices) {
        file << "v " << v.x << " " << v.y << " " << v.z << "\n";
    }
    for (const auto& f : mesh.faces) {
        // Convert back to 1-based indices for OBJ format.
        file << "f " << f[0] + 1 << " " << f[1] + 1 << " " << f[2] + 1 << "\n";
    }
}
