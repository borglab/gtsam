#include <docstrings.h>

namespace shapes {

enum Color { Red, Green };

class Solid {
  double weight;
};

// A typedef in C++
class IntBox : shapes::Solid {
  enum Side { Left, Right };

  IntBox(const int& size);
  IntBox(const string& text);
  // Not in the C++ code
  IntBox(const shapes::IntBox& other);

  void set(const int& value);
  void set(const std::vector<int>& values);

  @pybind_lambda
  int scaled(double ratio) const;

  double scaledWeight(double factor) const;
  bool equals(const shapes::IntBox& other) const;
};

template <T = {std::vector<int>}>
class Stack {
  int count() const;
};

int countSides(const shapes::IntBox& box);

}
