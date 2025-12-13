#include <iostream>
#include <cassert>
#include <cmath>
#include "../src/ekf_slam.h"

void testInit() {
    EKFSLAM slam(0.1, 0.5);
    auto s = slam.getRobotPose();
    assert(std::abs(s[0]) < 1e-6);
    std::cout << "[PASS] testInit" << std::endl;
}

void testPredict() {
    EKFSLAM slam(0.1, 0.5);
    slam.predict(1.0, 0.0, 1.0);
    auto s = slam.getRobotPose();
    assert(s[0] > 0);
    std::cout << "[PASS] testPredict" << std::endl;
}

void testAddLandmark() {
    EKFSLAM slam(0.1, 0.5);
    Observation obs{0, 5.0, 0.0};
    slam.update({obs});
    assert(slam.getNumLandmarks() == 1);
    std::cout << "[PASS] testAddLandmark" << std::endl;
}

int main() {
    std::cout << "Running SLAM Tests..." << std::endl;
    testInit();
    testPredict();
    testAddLandmark();
    std::cout << "All SLAM tests passed!" << std::endl;
    return 0;
}
