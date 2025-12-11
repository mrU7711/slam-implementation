#ifndef MAP_BUILDER_H
#define MAP_BUILDER_H
#include "ekf_slam.h"
#include <vector>
struct MapPoint { int id; double x; double y; };

class MapBuilder {
public:
    void updateFromSLAM(const EKFSLAM& slam);
    std::vector<MapPoint> getMap() const { return map_; }
private:
    std::vector<MapPoint> map_;
};
#endif
