#include <plan_env/camera_heading.h>
#include <Eigen/Geometry>
#include <cassert>

int main() {
  Eigen::Matrix3d optical;
  optical << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  for (double yaw : {-2.8, -1.57, 0., 0.8, 2.9}) {
    for (double pitch : {-0.5, 0., 0.4}) {
      const Eigen::Matrix3d r = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix() * optical;
      assert(std::abs(apexnav_planner::cameraMapHeading(r, true) - yaw) < 1e-9);
      assert(apexnav_planner::cameraMapHeading(r, false) == r.eulerAngles(2, 1, 0)[0]);
    }
  }
}
