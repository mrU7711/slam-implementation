#include "ekf_slam.h"
#include <cmath>

EKFSLAM::EKFSLAM(double mn, double on) : motionNoise_(mn), obsNoise_(on), stateSize_(3) {
    state_ = {0, 0, 0};
    cov_ = scaleMatrix(eye(3), 0.01);
}

void EKFSLAM::predict(double v, double w, double dt) {
    double th = state_[2];
    state_[0] += v * std::cos(th) * dt;
    state_[1] += v * std::sin(th) * dt;
    state_[2] = normalizeAngle(state_[2] + w * dt);
    Mat G = eye(stateSize_);
    G[0][2] = -v * std::sin(th) * dt;
    G[1][2] = v * std::cos(th) * dt;
    Mat R = zeros(stateSize_, stateSize_);
    R[0][0] = R[1][1] = motionNoise_ * motionNoise_;
    R[2][2] = motionNoise_ * motionNoise_ * 0.01;
    cov_ = matAdd(matMul(matMul(G, cov_), transpose(G)), R);
}

void EKFSLAM::addLandmark(int id, double range, double bearing) {
    double th = state_[2];
    double lx = state_[0] + range * std::cos(th + bearing);
    double ly = state_[1] + range * std::sin(th + bearing);
    int idx = stateSize_;
    landmarkMap_[id] = idx;
    state_.push_back(lx);
    state_.push_back(ly);
    stateSize_ += 2;
    Mat newCov = zeros(stateSize_, stateSize_);
    for (int i = 0; i < stateSize_-2; i++)
        for (int j = 0; j < stateSize_-2; j++)
            newCov[i][j] = cov_[i][j];
    newCov[idx][idx] = obsNoise_ * obsNoise_;
    newCov[idx+1][idx+1] = obsNoise_ * obsNoise_;
    cov_ = newCov;
}

void EKFSLAM::update(const std::vector<Observation>& observations) {
    for (auto& obs : observations) {
        if (landmarkMap_.find(obs.landmarkId) == landmarkMap_.end()) {
            addLandmark(obs.landmarkId, obs.range, obs.bearing);
            continue;
        }
        int idx = landmarkMap_[obs.landmarkId];
        double dx = state_[idx] - state_[0];
        double dy = state_[idx+1] - state_[1];
        double q = dx*dx + dy*dy;
        double sqrtQ = std::sqrt(q);
        Vec zPred = {sqrtQ, normalizeAngle(std::atan2(dy, dx) - state_[2])};
        Vec zActual = {obs.range, obs.bearing};
        Vec innovation = vecSub(zActual, zPred);
        innovation[1] = normalizeAngle(innovation[1]);
        Mat H = zeros(2, stateSize_);
        H[0][0] = -dx/sqrtQ; H[0][1] = -dy/sqrtQ;
        H[1][0] = dy/q; H[1][1] = -dx/q; H[1][2] = -1;
        H[0][idx] = dx/sqrtQ; H[0][idx+1] = dy/sqrtQ;
        H[1][idx] = -dy/q; H[1][idx+1] = dx/q;
        Mat Q = {{obsNoise_*obsNoise_, 0}, {0, obsNoise_*obsNoise_*0.01}};
        Mat S = matAdd(matMul(matMul(H, cov_), transpose(H)), Q);
        Mat K = matMul(matMul(cov_, transpose(H)), invertMatrix(S));
        state_ = vecAdd(state_, matVecMul(K, innovation));
        state_[2] = normalizeAngle(state_[2]);
        Mat I = eye(stateSize_);
        cov_ = matMul(matAdd(I, scaleMatrix(matMul(K, H), -1)), cov_);
    }
}
