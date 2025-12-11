#ifndef EKF_SLAM_H
#define EKF_SLAM_H
#include "utils.h"
#include "robot.h"
#include <map>

class EKFSLAM {
public:
    EKFSLAM(double motionNoise, double obsNoise);
    void predict(double v, double w, double dt);
    void update(const std::vector<Observation>& observations);
    Vec getState() const { return state_; }
    Vec getRobotPose() const { return {state_[0], state_[1], state_[2]}; }
    int getNumLandmarks() const { return landmarkMap_.size(); }
private:
    Vec state_;
    Mat cov_;
    double motionNoise_, obsNoise_;
    std::map<int, int> landmarkMap_;
    int stateSize_;
    void addLandmark(int id, double range, double bearing);
};
#endif
