// Gazebo-only, positions in the simulator's ENU frame.
#include <gz/transport/Node.hh>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <iostream>
int main() {
  gz::transport::Node node;
  double x,y,a,b;
  while(std::cin >> x >> y >> a >> b) {
    gz::msgs::Pose_V poses;
    auto place = [&](const char* name, double east, double north, double z) {
      auto p=poses.add_pose();
      p->set_name(name);
      p->mutable_position()->set_x(east);
      p->mutable_position()->set_y(north);
      p->mutable_position()->set_z(z);
      p->mutable_orientation()->set_w(1);
    };
    place("moving_box",x,y,1.);
    place("meter",a,b,1.);
    gz::msgs::Boolean reply;
    bool ok=false;
    bool sent=node.Request("/world/default/set_pose_vector",poses,500,reply,ok);
    std::cout << (sent && ok && reply.data()) << std::endl;
  }
}
