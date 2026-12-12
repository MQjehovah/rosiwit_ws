#ifndef FASTER_LIO_POSE6D_H
#define FASTER_LIO_POSE6D_H

#include <boost/array.hpp>

namespace faster_lio {

/// Plain pose sample used by the IMU undistortion history.
/// Replaces the upstream `faster_lio/Pose6D.h` ROS message; fields and layout
/// are kept identical (boost::array for fixed-size arrays) so the IKFoM /
/// undistortion math is untouched.
struct Pose6D {
    double offset_time = 0.0;
    boost::array<double, 3> acc = {{0.0, 0.0, 0.0}};
    boost::array<double, 3> gyr = {{0.0, 0.0, 0.0}};
    boost::array<double, 3> vel = {{0.0, 0.0, 0.0}};
    boost::array<double, 3> pos = {{0.0, 0.0, 0.0}};
    boost::array<double, 9> rot = {{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
};

}  // namespace faster_lio

#endif  // FASTER_LIO_POSE6D_H
