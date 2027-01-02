#pragma once

#include <string>

namespace pickling {

class Base {
 public:
  Base(int value = 0) : value_(value) {}
  int value() const { return value_; }
  std::string save() const { return std::to_string(value_); }
  void load(const std::string& text) { value_ = std::stoi(text); }

 protected:
  int value_;
};

class Complete : public Base {
 public:
  Complete(int value = 0, int more = 0) : Base(value), more_(more) {}
  int more() const { return more_; }
  std::string save() const { return Base::save() + " " + std::to_string(more_); }
  void load(const std::string& text) {
    Base::load(text);
    more_ = std::stoi(text.substr(text.find(' ')));
  }

 private:
  int more_;
};

class Incomplete : public Base {
 public:
  Incomplete(int value = 0, int more = 0) : Base(value), more_(more) {}

 private:
  int more_;
};

class Child : public Incomplete {};

template <class T>
class WithoutMembers : public Base {};

class Other {};
class ChildOfOther : public Other {};

}  // namespace pickling

// Stand-ins for the functions of GTSAM
namespace gtsam {

template <class T>
std::string serialize(const T& object) {
  return object.save();
}

template <class T>
void deserialize(const std::string& text, T& object) {
  object.load(text);
}

}  // namespace gtsam
