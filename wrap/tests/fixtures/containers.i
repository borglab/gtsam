#include <containers.h>

namespace containers {

class Node {
  Node(int id);
  int id;
};

// std::vector
class Nodes {
  Nodes();
  @pybind_lambda
  void push_back(const std::shared_ptr<containers::Node>& node);

  __len__();
  __iter__();
  __getitem__(size_t i);
};

// std::forward_list, which has neither size() nor find()
class Stack {
  Stack();
  @pybind_lambda
  void push_front(int number);

  __len__();
  __contains__(int number);
  __iter__();
};

// std::set
class Names {
  Names();
  @pybind_lambda
  void insert(string name);

  __len__();
  __contains__(string name);
  __iter__();
};

// Similar to std::map
class Weights {
  Weights();
  void insert(const string& name, double weight);

  __len__();
  __contains__(string name);
  __iter__();
  __getitem__(string name);
};

}
