#pragma once

#include <atomic>
#include <chrono>
#include <functional>
#include <string>
#include <thread>

namespace threads {

class Gate {
 public:
  bool isWaiting() const { return waiting_; }
  void open() { open_ = true; }

  // Returns true as soon as another thread opens the gate, or false if that
  // takes too long.
  bool wait(double seconds) {
    using Clock = std::chrono::steady_clock;
    const auto end = Clock::now() + std::chrono::duration<double>(seconds);
    open_ = false;
    waiting_ = true;
    while (!open_ && Clock::now() < end) std::this_thread::yield();
    waiting_ = false;
    return open_;
  }

  bool waitWithLock(double seconds) { return wait(seconds); }

  const std::string& waitForName(double seconds, const std::string& name) {
    name_ = wait(seconds) ? name : "closed";
    return name_;
  }

  template <typename T>
  T waitForValue(double seconds, T value) {
    return wait(seconds) ? value : T();
  }

  static bool Wait(Gate& gate, double seconds) { return gate.wait(seconds); }

 private:
  std::atomic<bool> waiting_{false}, open_{false};
  std::string name_;
};

template <typename T>
class Visitor {
 public:
  Visitor(Gate& gate, double seconds) : passed_(gate.wait(seconds)) {}
  bool passed() const { return passed_; }

 private:
  bool passed_;
};

inline bool waitFor(Gate& gate, double seconds) { return gate.wait(seconds); }

using Callback = std::function<int(int)>;

inline int callTwice(const Callback& callback, int value) {
  return callback(callback(value));
}

}  // namespace threads
