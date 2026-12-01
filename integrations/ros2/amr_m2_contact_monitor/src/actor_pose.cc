// Synchronous pose requests for one evaluation actor in its trial's IGN_PARTITION.
#include <ignition/msgs/boolean.pb.h>
#include <ignition/msgs/pose.pb.h>
#include <ignition/transport/Node.hh>

using ignition::transport::Node;

extern "C" Node *m6_pose_open() noexcept {
  try {
    return new Node;
  } catch (...) {
    return nullptr;
  }
}

extern "C" void m6_pose_close(Node *node) noexcept {
  delete node;
}

extern "C" bool m6_set_actor_pose(Node *node, double x, double y, double z) noexcept {
  try {
    ignition::msgs::Pose pose;
    pose.set_name("m2_mission_obstacle");
    pose.mutable_position()->set_x(x);
    pose.mutable_position()->set_y(y);
    pose.mutable_position()->set_z(z);
    pose.mutable_orientation()->set_w(1.0);
    ignition::msgs::Boolean response;
    bool accepted = false;
    return node->Request("/world/warehouse/set_pose", pose, 2000, response, accepted)
        && accepted && response.data();
  } catch (...) {
    return false;
  }
}
