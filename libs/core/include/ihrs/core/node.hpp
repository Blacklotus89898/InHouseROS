#pragma once

namespace ihrs::core {

/// Base class for units of robot behavior driven by an Executor.
///
/// Contract:
/// - on_init() is called once when the node is added to an Executor.
/// - on_update(dt) is called periodically; dt is the requested cycle
///   period in seconds (not the measured elapsed time).
///
/// Nodes are plain objects: the Executor stores a raw pointer, so a node
/// must outlive the executor loop it is registered with.
class Node {
public:
  virtual ~Node() = default;

  Node() = default;
  Node(const Node&) = default;
  Node& operator=(const Node&) = default;
  Node(Node&&) = default;
  Node& operator=(Node&&) = default;

  /// Called once by Executor::add_node().
  virtual void on_init() {}

  /// Called once per executor cycle with the requested period (seconds).
  virtual void on_update(double /*dt*/) {}
};

} // namespace ihrs::core
