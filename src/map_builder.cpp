#include "map_builder.h"

void MapBuilder::updateFromSLAM(const EKFSLAM& slam) {
    map_.clear();
    auto state = slam.getState();
    int n = slam.getNumLandmarks();
    for (int i = 0; i < n; i++) {
        int idx = 3 + i * 2;
        if (idx + 1 < (int)state.size()) {
            map_.push_back({i, state[idx], state[idx+1]});
        }
    }
}
