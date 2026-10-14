
#include "ImxImu.h"
#include "rt/rt_vectornav.h"
#include "Controllers/OrientationEstimator.h"

#include <chrono>
#include <cstdio>
#include <thread>

int main() {
    ImxImu imu;
    VectorNavData vn{};
    StateEstimate<float> estimate{};

    // VectorNavData expects [x, y, z, w].
    vn.quat << 0, 0, 0, 1;

    if (!imu.tryInit("/dev/ttyACM0")) {
        printf("IMX initialization failed\n");
        return 1;
    }

    StateEstimatorData<float> estimatorData{};
    estimatorData.vectorNavData = &vn;
    estimatorData.result = &estimate;

    VectorNavOrientationEstimator<float> estimator;
    estimator.setData(estimatorData);
    estimator.setup();

    printf("IMX estimator test started\n");

    // Allow first sensor packets to arrive before establishing initial yaw.
    for (int i = 0; i < 20; i++) {
        imu.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    while (true) {
        imu.run();

        vn.accelerometer = imu.acc;
        vn.gyro = imu.gyro;

        // IMX [w,x,y,z] -> VectorNavData [x,y,z,w]
        vn.quat[0] = imu.quat[1];
        vn.quat[1] = imu.quat[2];
        vn.quat[2] = imu.quat[3];
        vn.quat[3] = imu.quat[0];

        estimator.run();

        printf(
            "Estimated RPY: [% .4f % .4f % .4f]  "
            "omegaBody: [% .4f % .4f % .4f]\n",
            estimate.rpy[0], estimate.rpy[1], estimate.rpy[2],
            estimate.omegaBody[0], estimate.omegaBody[1],
            estimate.omegaBody[2]
        );

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

