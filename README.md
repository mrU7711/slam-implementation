# SLAM Implementation

Simultaneous Localization and Mapping (SLAM) using Extended Kalman Filter for 2D robot navigation with landmark-based mapping.

## Project Structure

```
slam-implementation/
├── src/
│   ├── main.cpp           # Entry point and simulation
│   ├── robot.h/cpp        # Robot motion model
│   ├── landmark.h/cpp     # Landmark representation
│   ├── ekf_slam.h/cpp     # EKF-SLAM algorithm
│   ├── map_builder.h/cpp  # Map construction
│   └── utils.h/cpp        # Math utilities
├── tests/
│   ├── test_slam.cpp
│   └── test_robot.cpp
├── config/slam_config.txt
├── CMakeLists.txt
└── README.md
```

## Building

```bash
mkdir build && cd build
cmake ..
make
```

## Algorithms

- EKF-SLAM with data association
- 2D robot motion model (velocity + angular velocity)
- Range-bearing landmark observations
- State augmentation for new landmarks

## License

MIT License
