#pragma once

#include <string>
#include <vector>

/// All shapes.
namespace shapes {

/// The color of a shape.
enum class Color {
  Red,  ///< Like a tomato.
  Green
};

/// Something with a weight, such as a "cube" of 5 cm.
struct Solid {
  double weight = 1.0;  ///< In kilograms.

  /// Multiply the weight.
  double scaledWeight(double factor) const { return weight * factor; }
};

/**
 * A box.
 *
 * It has
 * - a size, and
 * - a parent.
 *
 * @note The size can be any number.
 */
template <typename T, typename Parent>
class Box : public Parent {
 public:
  /// A side of the box.
  enum Side {
    Left,  ///< The left one.
    Right
  };

  /// Create a box.
  explicit Box(const T& size) : size_(size) {}

  /// Create a box for a text.
  explicit Box(const std::string& text) : size_(text.size()) {}

  /// Set the size.
  void set(const T& size) { size_ = size; }

  /// Set the size to the largest one.
  void set(const std::vector<T>& sizes) {
    for (const T& size : sizes) size_ = size > size_ ? size : size_;
  }

  /// Multiply the size by an integer.
  T scaled(int factor) const { return size_ * factor; }

  /**
   * Multiply the size by a fraction.
   *
   * @param factor Any fraction.
   * @param offset What to add.
   * @return the new size
   */
  T scaled(double factor, double offset = 0) const {
    return static_cast<T>(size_ * factor + offset);
  }

  /// Compare the sizes.
  bool equals(const Box& other) const { return size_ == other.size_; }

 private:
  T size_;
};

using IntBox = Box<int, Solid>;

template <typename T>
class Stack;

/// A stack of boxes.
template <typename T>
class Stack<std::vector<T>> {
 public:
  /// Count the boxes.
  int count() const { return 1; }
};

/// Count the sides of a box.
inline int countSides(const IntBox& box) { return 6; }

}  // namespace shapes
