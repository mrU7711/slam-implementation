#include <iostream>
#include <cassert>
#include <cmath>
#include "../src/robot.h"

void testRobotMove() {
    Robot r(0, 0, 0);
    r.move(1.0, 0.0, 1.0, 0.0);
    assert(std::abs(r.x - 1.0) < 0.01);
    std::cout << "[PASS] testRobotMove" << std::endl;
}

void testRobotObserve() {
    Robot r(0, 0, 0);
    std::vector<std::pair<int,std::pair<double,double>>> lm = {{0, {3.0, 0.0}}};
    auto obs = r.observe(lm, 5.0, 0.0);
    assert(obs.size() == 1);
    assert(std::abs(obs[0].range - 3.0) < 0.1);
    std::cout << "[PASS] testRobotObserve" << std::endl;
}

int main() {
    std::cout << "Running Robot Tests..." << std::endl;
    testRobotMove();
    testRobotObserve();
    std::cout << "All Robot tests passed!" << std::endl;
    return 0;
}
