# 3D Convex Hull Builder

![Build Status](https://github.com/latikaray/convex-hull-3d/actions/workflows/build.yml/badge.svg)
![C++](https://img.shields.io/badge/C%2B%2B-17-blue)

A C++17 implementation of the 3D convex hull problem — the computational
geometry algorithm used across CAD, physics engines, and collision
detection systems to find the minimal enclosing shape of a point set.
Loads a mesh via a hand-written OBJ parser, computes the hull using a
brute-force face-testing algorithm, and exports the result back to OBJ.

Built from scratch with the C++ standard library only — no geometry or
mesh-processing libraries — to work through the underlying data
structures and math directly rather than call into an existing solver.

## Overview

Given a set of 3D points, a convex hull is the smallest convex shape
that contains all of them — visually, the shape you'd get by shrink-
wrapping the points. This project computes that hull for an arbitrary
point cloud or an existing 3D mesh, and verifies correctness by
confirming that interior points are correctly excluded from the result.

```
Input: 40 random points  →  Hull: 20 vertices, 36 faces
Input: cube + 1 interior point (9 pts)  →  Hull: 8 vertices (interior point discarded)
```

## Features

- **OBJ mesh I/O** — reads and writes the Wavefront OBJ format
  (vertices + triangular faces) with a parser built from scratch
- **Convex hull computation** — brute-force face-testing algorithm using
  cross products (face normals) and dot products (half-space tests)
- **Point-in-hull test** — checks whether an arbitrary point lies inside
  the computed hull using the hull's own face planes
- **Deduplication** — hull output contains only vertices that are
  actually part of the hull, correctly discarding interior points
- **Zero external dependencies** — pure C++17 standard library

## Tech Stack

`C++17` · `STL` · Object-Oriented Design · Computational Geometry

## Architecture

```
src/
├── Vec3.h          # 3D vector/point primitives (dot, cross, normalize)
├── ObjIO.h          # Minimal OBJ file parser and writer
├── ConvexHull.h      # ConvexHullBuilder — the core algorithm
└── main.cpp          # CLI entry point
```

`ConvexHullBuilder` is the central class: constructed with a point set,
it exposes `build()` (returns the hull as a `Mesh`) and a static
`pointInHull()` for containment queries. Geometry primitives (`Vec3`)
and file I/O (`ObjIO`) are kept as separate, single-responsibility
headers rather than folded into the algorithm class.

## Build & Run

Requires a C++17 compiler (g++ or clang) — no other dependencies.

```bash
g++ -std=c++17 -O2 -Wall -o hullbuilder src/main.cpp

# Run on a randomly generated 40-point cloud:
./hullbuilder

# Run on a mesh file, with a specified output path:
./hullbuilder models/cube_with_interior_point.obj hull_output.obj
```

Continuous integration compiles and runs the project on every push —
see the badge above.

## Algorithm

For every triple of input points `(a, b, c)`:
1. Compute the candidate face's plane normal via `(b−a) × (c−a)`.
2. Test every other point's signed distance from that plane.
3. If all other points fall on one side, `(a, b, c)` is a face of the
   convex hull; winding order is set so the normal points outward.

**Complexity: O(n⁴)** — O(n³) candidate triangles, each with an O(n)
side test. This is a deliberate choice: the brute-force version over
faster alternatives like Quickhull or an incremental hull algorithm
(both O(n log n)), prioritizing a correct, auditable implementation of
the underlying geometry over asymptotic performance.

## Engineering Trade-offs

Coplanar points expose a real, known limitation of the brute-force
approach: on a cube, all 4 corners of a flat face are coplanar, and the
algorithm has no notion that they form a single flat face. It correctly
identifies every valid 3-point triangle lying on that plane rather than
merging them into a clean quad — so a cube produces 24 output faces
instead of 12, even though the hull's vertex set and overall shape are
exactly correct (8 vertices, verified in the test case below).

Production-grade libraries (e.g. Qhull) solve this via facet merging.
Left as-is here deliberately, as a known and explainable trade-off
rather than a silently "fixed" edge case.

## Verification

`models/cube_with_interior_point.obj` contains the 8 corners of a unit
cube plus one point at its center. Running the hull builder on this
input correctly discards the interior point and returns exactly 8 hull
vertices, confirming the algorithm's interior-point rejection works as
intended.

## Possible Extensions

- Merge coplanar triangles into clean polygonal faces
- Replace brute force with Quickhull or an incremental algorithm for
  O(n log n) performance on larger point sets
- Add a BVH or octree for fast point-in-hull / collision queries
- Add STL file format support alongside OBJ
- Minimal OpenGL viewer for interactive visualization
