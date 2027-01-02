#include <pickling.h>

namespace pickling {

class Base {
  Base(int value);
  int value() const;
  void serialize() const;
};

class Complete : pickling::Base {
  Complete(int value, int more);
  int more() const;
  void serialize() const;
};

// These only inherit serialize()
class Incomplete : pickling::Base {
  Incomplete(int value, int more);
};

class Child : pickling::Incomplete {
  Child();
};

template<T = {double}>
class WithoutMembers : pickling::Base {};

// Nothing to inherit
class Other {
  Other();
};

class ChildOfOther : pickling::Other {
  ChildOfOther();
};

}
