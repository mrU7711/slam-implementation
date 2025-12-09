#ifndef ROBOT_H
#define ROBOT_H
#include <vector>
struct Observation { int landmarkId; double range; double bearing; };

class Robot {
public:
    double x, y, theta;
    Robot(double x=0, double y=0, double theta=0);
    void move(double v, double w, double dt, double noise=0.1);
    std::vector<Observation> observe(const std::vector<std::pair<int,std::pair<double,double>>>& landmarks, double maxRange, double noise=0.5);
};
#endif
