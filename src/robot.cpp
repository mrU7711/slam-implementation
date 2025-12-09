#include "robot.h"
#include "utils.h"
#include <cmath>

Robot::Robot(double x, double y, double theta) : x(x), y(y), theta(theta) {}

void Robot::move(double v, double w, double dt, double noise) {
    double nv = v + randomGaussian(0, noise * 0.1);
    double nw = w + randomGaussian(0, noise * 0.01);
    x += nv * std::cos(theta) * dt;
    y += nv * std::sin(theta) * dt;
    theta = normalizeAngle(theta + nw * dt);
}

std::vector<Observation> Robot::observe(const std::vector<std::pair<int,std::pair<double,double>>>& landmarks, double maxRange, double noise) {
    std::vector<Observation> obs;
    for (auto& [id, pos] : landmarks) {
        double dx = pos.first - x;
        double dy = pos.second - y;
        double range = std::sqrt(dx*dx + dy*dy);
        if (range <= maxRange) {
            double bearing = normalizeAngle(std::atan2(dy, dx) - theta);
            range += randomGaussian(0, noise);
            bearing += randomGaussian(0, noise * 0.05);
            obs.push_back({id, range, bearing});
        }
    }
    return obs;
}
