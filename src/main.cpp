#include "Vec3.h"
#include "ObjIO.h"
#include "ConvexHull.h"
#include <iostream>
#include <random>
#include <string>

// Generates n random points inside a cube of the given half-size,
// centered at the origin. Used when no input OBJ is supplied, so the
// program is demoable without needing a sample mesh on disk.
static std::vector<Vec3> randomPointCloud(int n, double halfSize, unsigned seed) {
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> dist(-halfSize, halfSize);
    std::vector<Vec3> pts;
    pts.reserve(n);
    for (int i = 0; i < n; ++i) {
        pts.emplace_back(dist(rng), dist(rng), dist(rng));
    }
    return pts;
}

int main(int argc, char** argv) {
    std::vector<Vec3> points;
    std::string outputPath = "hull_output.obj";

    if (argc >= 2) {
        // Load points from a user-supplied OBJ mesh (uses only its vertices;
        // the hull of a mesh's vertex set may be smaller than the mesh itself
        // if the mesh is non-convex).
        std::string inputPath = argv[1];
        if (argc >= 3) outputPath = argv[2];

        std::cout << "Loading points from: " << inputPath << "\n";
        Mesh input = loadOBJ(inputPath);
        points = input.vertices;
    } else {
        std::cout << "No input file given — generating a random point cloud instead.\n";
        points = randomPointCloud(40, 5.0, /*seed=*/42);
    }

    std::cout << "Input point count: " << points.size() << "\n";

    ConvexHullBuilder builder(points);
    Mesh hull = builder.build();

    std::cout << "Hull vertex count: " << hull.vertices.size() << "\n";
    std::cout << "Hull face count:   " << hull.faces.size() << "\n";

    writeOBJ(outputPath, hull);
    std::cout << "Hull written to: " << outputPath << "\n";

    // Quick sanity demo of the point-in-hull test: the origin should be
    // inside the hull of a point cloud centered at the origin.
    Vec3 testPoint(0, 0, 0);
    bool inside = ConvexHullBuilder::pointInHull(testPoint, hull);
    std::cout << "Point (0,0,0) is " << (inside ? "INSIDE" : "OUTSIDE") << " the hull.\n";

    return 0;
}
