#include <iostream>
#include <vector>
#include <cmath>
#include "robot.h"
#include "ekf_slam.h"
#include "map_builder.h"
#include "utils.h"

int main() {
    std::vector<std::pair<int,std::pair<double,double>>> landmarks;
    for (int i = 0; i < 10; i++) {
        double angle = 2.0 * M_PI * i / 10;
        landmarks.push_back({i, {8*std::cos(angle), 8*std::sin(angle)}});
    }

    Robot robot(0, 0, 0);
    EKFSLAM slam(0.1, 0.5);
    MapBuilder builder;

    for (int step = 0; step < 80; step++) {
        double v = 0.5, w = 0.1;
        robot.move(v, w, 0.5, 0.1);
        slam.predict(v, w, 0.5);
        auto obs = robot.observe(landmarks, 10.0, 0.5);
        slam.update(obs);
        if (step % 20 == 0) {
            auto pose = slam.getRobotPose();
            std::cout << "Step " << step << ": Robot(" << pose[0] << "," << pose[1] << ") "
                      << "Landmarks: " << slam.getNumLandmarks() << std::endl;
        }
    }
    builder.updateFromSLAM(slam);
    std::cout << "Final map: " << builder.getMap().size() << " landmarks" << std::endl;
    return 0;
}
