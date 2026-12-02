#include <cstdint>
/*! @file IMUTypes.h
 *  @brief Data from IMUs
 */

#ifndef PROJECT_IMUTYPES_H
#define PROJECT_IMUTYPES_H

#include "cppTypes.h"
//#include <cstdint>

/*!
 * Mini Cheetah's IMU
 */
struct VectorNavData {
  std::uint64_t imxPacketNs = 0;
  std::uint64_t imxPacketSeq = 0;
  Vec3<float> accelerometer;
  Vec3<float> gyro;
  Quat<float> quat;

  /*
  // P5 IMU timing instrumentation.
  uint64_t imuTimestampNs = 0;
  uint64_t insTimestampNs = 0;
  uint64_t imuSequence = 0;
  uint64_t insSequence = 0;
  */

  // todo is there status for the vectornav?
};

/*!
 * "Cheater" state sent to the robot from simulator
 */
template <typename T>
struct CheaterState {
  Quat<T> orientation;
  Vec3<T> position;
  Vec3<T> omegaBody;
  Vec3<T> vBody;
  Vec3<T> acceleration;
};

#endif  // PROJECT_IMUTYPES_H