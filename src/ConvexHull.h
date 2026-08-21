#pragma once
#include "Vec3.h"
#include "ObjIO.h"
#include <vector>
#include <array>
#include <cmath>

// ConvexHullBuilder
// -----------------
// Computes the 3D convex hull of a point set using the brute-force
// "face testing" algorithm:
//
//   For every triple of points (a, b, c):
//     - treat it as a candidate triangular face of the hull
//     - compute its plane normal
//     - check whether every other point in the set lies on a single
//       side of that plane
//     - if so, the triangle is a face of the convex hull
//
// Complexity: O(n^4) — for every O(n^3) triangle, an O(n) side test.
// This is deliberately the simple version, not Quickhull or an
// incremental algorithm (both O(n log n)); the trade-off is explicit
// so it's easy to explain in an interview: correctness and clarity
// over asymptotic performance, appropriate for small/medium point
// sets and for demonstrating the underlying geometry.
class ConvexHullBuilder {
public:
    explicit ConvexHullBuilder(std::vector<Vec3> points, double eps = 1e-7)
        : points_(std::move(points)), eps_(eps) {}

    // Runs the algorithm and returns the hull as a Mesh (deduplicated
    // vertex list + triangle faces), ready to hand to writeOBJ().
    Mesh build() {
        Mesh hull;
        int n = static_cast<int>(points_.size());
        if (n < 4) {
            throw std::runtime_error("Need at least 4 non-coplanar points for a 3D hull.");
        }

        std::vector<std::array<int, 3>> hullFacesOriginalIndices;

        for (int i = 0; i < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                for (int k = j + 1; k < n; ++k) {
                    const Vec3& a = points_[i];
                    const Vec3& b = points_[j];
                    const Vec3& c = points_[k];

                    Vec3 normal = (b - a).cross(c - a);
                    if (normal.length() < eps_) continue; // degenerate/collinear

                    bool allNonPositive = true; // supports winding (i, j, k)
                    bool allNonNegative = true; // supports winding (i, k, j)

                    for (int p = 0; p < n; ++p) {
                        if (p == i || p == j || p == k) continue;
                        double val = normal.dot(points_[p] - a);
                        if (val > eps_)  allNonPositive = false;
                        if (val < -eps_) allNonNegative = false;
                    }

                    if (allNonPositive) {
                        hullFacesOriginalIndices.push_back({i, j, k});
                    } else if (allNonNegative) {
                        hullFacesOriginalIndices.push_back({i, k, j});
                    }
                }
            }
        }

        remapToHullMesh(hullFacesOriginalIndices, hull);
        return hull;
    }

    // Half-space point-in-hull test: a point is inside (or on) the hull
    // if it is on the non-positive side of every face plane.
    // Requires build() to have been called first via buildAndKeepFaces().
    static bool pointInHull(const Vec3& p, const Mesh& hull, double eps = 1e-7) {
        for (const auto& f : hull.faces) {
            const Vec3& a = hull.vertices[f[0]];
            const Vec3& b = hull.vertices[f[1]];
            const Vec3& c = hull.vertices[f[2]];
            Vec3 normal = (b - a).cross(c - a);
            if (normal.dot(p - a) > eps) return false; // outside this face's plane
        }
        return true;
    }

private:
    std::vector<Vec3> points_;
    double eps_;

    // The brute-force pass above indexes into the *original* point set,
    // which includes interior points that never appear on the hull.
    // This compacts the result to only the vertices actually used,
    // and re-indexes faces accordingly — keeps the output OBJ clean.
    void remapToHullMesh(const std::vector<std::array<int, 3>>& faces, Mesh& hull) {
        std::vector<int> oldToNew(points_.size(), -1);

        for (const auto& f : faces) {
            for (int idx : f) {
                if (oldToNew[idx] == -1) {
                    oldToNew[idx] = static_cast<int>(hull.vertices.size());
                    hull.vertices.push_back(points_[idx]);
                }
            }
        }

        for (const auto& f : faces) {
            hull.faces.push_back({oldToNew[f[0]], oldToNew[f[1]], oldToNew[f[2]]});
        }
    }
};
