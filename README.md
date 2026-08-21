# 3D Convex Hull Builder (C++)

A small, self-contained C++17 project that loads a 3D point cloud (from an
OBJ mesh or randomly generated), computes its convex hull using the
brute-force face-testing algorithm, and writes the result back out as an
OBJ file. Includes a half-space point-in-hull test.

Built as a from-scratch geometry project — no external geometry/OBJ
libraries — specifically to demonstrate custom data structures, OOP
design, and computational geometry fundamentals: DSA + OOP + math/geometry
in one small codebase.

## What it demonstrates

- **Custom data structures**: a lightweight `Vec3` (vector/point) type and
  a `Mesh` struct (vertex list + triangle face list) built from scratch,
  not pulled from a library.
- **OOP design**: `ConvexHullBuilder` encapsulates the algorithm state
  (input points, tolerance) and exposes a minimal public interface
  (`build()`, static `pointInHull()`).
- **Computational geometry**: cross products for face normals, dot
  products for half-space (which-side-of-a-plane) tests, and the
  underlying logic of what makes a face part of a convex hull.
- **File I/O / parsing**: a minimal hand-written OBJ parser and writer
  (`v` and `f` lines only) — the same file format used across CAD,
  mesh-processing, and 3D graphics tooling.

## How the algorithm works

For every triple of input points `(a, b, c)`:
1. Compute the plane normal via `(b-a) × (c-a)`.
2. Check every other point's signed distance from that plane
   (`normal · (p - a)`).
3. If all other points lie on one side, `(a, b, c)` is a face of the
   convex hull; the winding order is chosen so the face normal points
   outward.

**Complexity: O(n⁴)** — O(n³) candidate triangles, each with an O(n) side
test. This is the deliberately simple version, not Quickhull or an
incremental hull algorithm (both O(n log n)). The trade-off is
intentional: correctness and readability over asymptotic performance,
which is exactly what makes it easy to explain and defend line-by-line
in an interview. It's also the natural setup for a follow-up
conversation about *how* you'd optimize it.

## Known limitation (intentionally left in, not hidden)

With coplanar points — e.g. the four corners of a flat cube face — the
brute-force test doesn't know a set of 4+ points is a single flat face.
It will accept multiple valid 3-point triangles on that same plane
instead of merging them into a clean two-triangle quad. Run the cube
test below and you'll see 24 output faces instead of the "ideal" 12 —
the hull's *shape* and *vertex set* are still exactly correct (8
vertices for a cube), but the triangulation of flat faces is redundant.

This is a real, known trade-off of the brute-force approach (production
libraries like Qhull handle it via merging coplanar facets), and being
able to explain it — what's happening, why, and how you'd fix it — is
stronger in an interview than a project with no rough edges at all.

## Build & run

```bash
g++ -std=c++17 -O2 -Wall -o hullbuilder src/main.cpp

# Random 40-point cloud (no input file needed):
./hullbuilder

# From a mesh file, with a specific output path:
./hullbuilder models/cube_with_interior_point.obj hull_output.obj
```

## Verification

`models/cube_with_interior_point.obj` contains the 8 corners of a unit
cube plus one point at the center. Running the hull builder on it
correctly drops the interior point and returns exactly 8 hull vertices —
confirming the interior-point rejection logic works as intended.

## Possible extensions (good "what would you add next" answers)

- Merge coplanar triangles into proper polygonal faces
- Replace brute force with an incremental or Quickhull algorithm for
  O(n log n) performance
- Add a BVH or octree for fast point-in-hull / collision queries on
  larger meshes
- Add STL file support alongside OBJ
- Add a minimal OpenGL viewer to visualize the hull interactively
