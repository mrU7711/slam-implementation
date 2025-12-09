#ifndef LANDMARK_H
#define LANDMARK_H
struct Landmark {
    double x, y;
    int id;
    bool observed;
    Landmark(int id, double x, double y) : id(id), x(x), y(y), observed(false) {}
};
#endif
