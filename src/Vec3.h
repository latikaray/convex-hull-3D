#pragma once
#include <cmath>
#include <iostream>

// A basic 3D vector / point type.
// Used to represent both mesh vertices and geometric vectors (normals, edges).
struct Vec3 {
    double x, y, z;

    Vec3(double x_ = 0, double y_ = 0, double z_ = 0) : x(x_), y(y_), z(z_) {}

    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator*(double s)      const { return Vec3(x * s, y * s, z * s); }

    // Dot product: projects one vector onto another. Used to test which
    // side of a plane a point lies on.
    double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }

    // Cross product: gives a vector perpendicular to both inputs.
    // For a triangle (a, b, c), (b-a) x (c-a) gives the face normal.
    Vec3 cross(const Vec3& o) const {
        return Vec3(
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        );
    }

    double length() const { return std::sqrt(dot(*this)); }

    Vec3 normalized() const {
        double len = length();
        if (len < 1e-12) return Vec3(0, 0, 0);
        return Vec3(x / len, y / len, z / len);
    }
};

inline std::ostream& operator<<(std::ostream& os, const Vec3& v) {
    os << v.x << " " << v.y << " " << v.z;
    return os;
}
