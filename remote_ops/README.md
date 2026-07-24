# remote_ops

Go module for the Remote Ops Agent and mock backend used in carla-mrm-lab's
Layer 3 (M2): it defines the JSON-RPC 2.0 envelope and typed method
params/result payloads exchanged over newline-delimited TCP between the
agent (running alongside the ROS2 stack) and the backend. Build and test
with `go build ./...` and `go test ./...` (stdlib only, no external
dependencies). This module never imports ROS2 packages — it is a pure Go,
transport/protocol layer kept fully isolated from the ROS2 stack in
`ros2_ws/`.
