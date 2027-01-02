#include <pybind11/functional.h>
#include <release_gil.h>

namespace threads {

class Gate {
  Gate();
  bool isWaiting() const;
  void open();

  @release_gil
  bool wait(double seconds);

  bool waitWithLock(double seconds);

  @release_gil
  @pybind_lambda
  string waitForName(double seconds, string name);

  template<T = {int}>
  @pybind_lambda
  @release_gil
  T waitForValue(double seconds, T value);

  @release_gil
  static bool Wait(threads::Gate& gate, double seconds);
};

template<T = {int}>
class Visitor {
  @release_gil
  Visitor(threads::Gate& gate, double seconds);

  bool passed() const;
};

@release_gil
bool waitFor(threads::Gate& gate, double seconds);

@release_gil
int callTwice(const threads::Callback& callback, int value);

}
