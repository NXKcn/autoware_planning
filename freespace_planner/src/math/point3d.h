/**
 * @file
 * @brief Defines the Vec3d class.
 */

#pragma once

#include <cmath>
#include <string>
#include <iostream>

namespace math {

/**
 * @class Point3d
 * @brief Implements a class of 3-dimensional vectors.
 */
class Point3d {
public:
    Point3d() = default;
    Point3d(const double x, const double y, const double theta) noexcept : x_(x), y_(y), theta_(theta) {}
    Point3d(const double x, const double y) noexcept : x_(x), y_(y) {}

    // Getter for x component
    double x() const { return x_; }
    // Getter for y component
    double y() const { return y_; }
    // Getter for z component
    double z() const { return z_; }
    // Getter for theta component
    double theta() const { return theta_; }

    // Setter for x component
    void set_x(const double x) { x_ = x; }
    // Setter for y component
    void set_y(const double y) { y_ = y; }
    // Setter for z component
    void set_z(const double z) { z_ = z; }
    // Setter for theta component
    void set_theta(const double theta) { theta_ = theta; }

    // Returns the distance to the given vector
    double DistanceTo(const Point3d& other) const;

protected:
    double x_ = 0.0;
    double y_ = 0.0;
    double z_ = 0.0;
    double theta_ = 0.0;
};

}  // namespace math
