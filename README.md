# ROS2 Maze Solving Robot

An advanced autonomous robot navigation system that solves complex mazes using computer vision, path planning algorithms, and ROS2. This project demonstrates integration of multiple robotics subsystems including localization, mapping, and motion planning in a Gazebo simulation environment.

**Authors: M.Sameer Saadi, Ubaid Ur Rehman**

## Overview

This ROS2-based project implements a differential drive robot capable of autonomously navigating through maze environments. The system leverages computer vision for maze perception, various path planning algorithms for optimal route finding, and PID control for smooth motion execution. Built with ROS2 Humble and Gazebo simulator, this project showcases modern robotics development practices.

## Features

### 🤖 **Autonomous Navigation**
- **Computer Vision Integration**: Overhead camera-based maze perception
- **Multiple Path Planning Algorithms**: DFS, A*, Dijkstra, and more
- **Real-time Localization**: Accurate robot pose estimation
- **PID Motion Control**: Smooth and precise movement execution

### 🧠 **Advanced Algorithms**
- **Graph-based Mapping**: Converts maze images to searchable graphs
- **Heuristic Search**: Efficient path planning with multiple strategies
- **Performance Metrics**: Tracks computation and simulation times
- **Single Algorithm Mode**: Run specific algorithms with auto-shutdown

### 🎮 **Visualization & Interface**
- **Real-time Visualization**: Robot view, speedometer, and algorithm display
- **Performance GUI**: Comprehensive results window upon completion
- **Gazebo Integration**: Physics-based simulation environment
- **RViz Support**: Advanced robotics visualization tools

### 🔧 **System Architecture**
- **Modular Design**: Separate subsystems for localization, mapping, planning
- **ROS2 Integration**: Modern ROS2 features and best practices
- **Object-Oriented Programming**: Clean, maintainable code structure
- **Docker Support**: Containerized deployment options

## Technology Stack

### Core Technologies
- **ROS2 Humble**: Modern Robot Operating System
- **Gazebo Simulator**: Physics-based 3D simulation
- **Python 3.10+**: Primary programming language
- **OpenCV**: Computer vision and image processing
- **NumPy**: Numerical computations

### Robotics Libraries
- **geometry_msgs**: Robot motion and pose messages
- **sensor_msgs**: Sensor data handling
- **cv_bridge**: ROS-OpenCV integration
- **rclpy**: ROS2 Python client library

### Algorithms Implemented
- **Depth-First Search (DFS)**: Systematic maze exploration
- **A* Algorithm**: Optimal path finding with heuristics
- **Dijkstra's Algorithm**: Shortest path computation
- **Custom Heuristics**: Problem-specific optimizations

## Project Structure

```
ros2-maze-solver/
├── README.md                    # This documentation
├── LICENSE                      # MIT License
├── .gitignore                   # Git ignore file
├── src/                         # Main source directory
│   ├── .github/                 # GitHub workflows
│   ├── .vscode/                 # VS Code configuration
│   ├── docker/                  # Docker configuration files
│   ├── images/                  # Project images and assets
│   ├── notes/                   # Development notes
│   ├── path_planning_ws/        # ROS2 workspace
│   │   └── src/
│   │       ├── experiment_pkg/  # Experimental package
│   │       └── maze_bot/        # Main robot package
│   │           ├── launch/      # Launch files
│   │           ├── maze_bot/    # Python nodes
│   │           ├── meshes/      # 3D model files
│   │           ├── models/      # Robot models
│   │           ├── resource/    # Resource files
│   │           ├── test/        # Test files
│   │           ├── urdf/        # Robot description
│   │           ├── worlds/      # Gazebo worlds
│   │           ├── package.xml  # Package manifest
│   │           ├── setup.py     # Package setup
│   │           └── setup.cfg    # Configuration
│   └── 24i-2615_M_Sameer_Saadi_results.csv  # Performance results
```

## Installation & Setup

### Prerequisites

- **Ubuntu 22.04 LTS** (recommended)
- **ROS2 Humble** installation
- **Python 3.10+** with pip
- **Gazebo 11** simulator
- **OpenCV 4.x** development libraries
- **Git** for version control

### ROS2 Installation

1. **Install ROS2 Humble**:
   ```bash
   # Follow official ROS2 Humble installation guide
   # https://docs.ros.org/en/humble/Installation.html
   ```

2. **Install Dependencies**:
   ```bash
   sudo apt update
   sudo apt install python3-pip python3-vcstool
   pip3 install opencv-python numpy
   ```

### Project Setup

1. **Clone the Repository**:
   ```bash
   cd ~/ros2_ws/src
   git clone <repository-url> ros2-maze-solver
   ```

2. **Build the Workspace**:
   ```bash
   cd ~/ros2_ws
   colcon build --packages-select maze_bot experiment_pkg
   ```

3. **Source the Workspace**:
   ```bash
   source ~/ros2_ws/install/setup.bash
   ```

## Usage Guide

### Running the Maze Solver

1. **Launch Gazebo Simulation**:
   ```bash
   ros2 launch maze_bot maze_simulation.launch.py
   ```

2. **Start the Maze Solver**:
   ```bash
   ros2 run maze_bot maze_solver
   ```

3. **Monitor Performance**:
   - Watch real-time visualization in Gazebo
   - Monitor algorithm performance in terminal
   - View results GUI upon completion

### Available Algorithms

The system supports multiple path planning algorithms:

- **DFS**: Depth-First Search exploration
- **ASTAR**: A* optimal path finding
- **DIJKSTRA**: Dijkstra's shortest path
- **BFS**: Breadth-First Search

### Customization Options

1. **Algorithm Selection**:
   ```python
   # Modify in maze_solver.py
   selected_algorithm = "ASTAR"  # Options: DFS, ASTAR, DIJKSTRA, BFS
   ```

2. **Maze Configuration**:
   ```bash
   # Modify world files in worlds/ directory
   # Adjust maze complexity and layout
   ```

3. **Robot Parameters**:
   ```xml
   # Modify URDF files in urdf/ directory
   # Adjust robot physical properties
   ```

## Code Organization

### Core Components

#### `maze_solver.py`
- **Main Controller**: Central coordination node
- **Subsystem Integration**: Manages all robot subsystems
- **Performance Tracking**: Records timing and metrics
- **GUI Management**: Handles results visualization

#### Subsystem Modules
- **`bot_localizer.py`**: Robot pose estimation
- **`bot_mapper.py`**: Maze graph construction
- **`bot_pathplanner.py`**: Path planning algorithms
- **`bot_motionplanner.py`**: Motion control and PID

#### Configuration Files
- **`package.xml`**: ROS2 package manifest
- **`launch/`**: Launch configurations
- **`urdf/`**: Robot description files
- **`worlds/`**: Gazebo simulation worlds

### Key Algorithms

#### Path Planning Implementation
```python
# Example A* algorithm structure
class AStarPlanner:
    def __init__(self, maze_graph):
        self.graph = maze_graph
        self.heuristic = self.calculate_heuristic
    
    def find_path(self, start, goal):
        # Implementation of A* search
        pass
```

#### Motion Control
```python
# PID controller for smooth motion
class MotionController:
    def __init__(self, kp, ki, kd):
        self.kp = kp  # Proportional gain
        self.ki = ki  # Integral gain
        self.kd = kd  # Derivative gain
```

## Development Guide

### Adding New Algorithms

1. **Create Algorithm Class**:
   ```python
   class CustomAlgorithm:
       def __init__(self, maze_graph):
           self.graph = maze_graph
       
       def find_path(self, start, goal):
           # Your algorithm implementation
           pass
   ```

2. **Register in Path Planner**:
   ```python
   # Add to available algorithms dictionary
   algorithms['CUSTOM'] = CustomAlgorithm
   ```

### Testing and Debugging

1. **Unit Testing**:
   ```bash
   cd ~/ros2_ws
   colcon test --packages-select maze_bot
   ```

2. **Visualization Debug**:
   ```bash
   # Launch with RViz for advanced debugging
   ros2 launch maze_bot maze_with_rviz.launch.py
   ```

3. **Performance Profiling**:
   ```python
   # Enable detailed logging
   import logging
   logging.basicConfig(level=logging.DEBUG)
   ```

### Docker Deployment

1. **Build Docker Image**:
   ```bash
   cd src/docker
   docker build -t ros2-maze-solver .
   ```

2. **Run Container**:
   ```bash
   docker run -it --net=host ros2-maze-solver
   ```

## Performance Metrics

### Measured Parameters
- **Computation Time**: Algorithm execution time
- **Simulation Time**: Actual navigation duration
- **Path Length**: Total distance traveled
- **Success Rate**: Maze completion percentage

### Results Analysis
Results are automatically saved to CSV format:
```csv
algorithm,computation_time,simulation_time,path_length,success_rate
ASTAR,0.234,15.6,45.2,100.0
DFS,0.156,18.3,52.1,100.0
```

## Troubleshooting

### Common Issues

1. **ROS2 Environment**:
   ```bash
   # Source ROS2 environment
   source /opt/ros/humble/setup.bash
   ```

2. **Gazebo Launch Failures**:
   ```bash
   # Check Gazebo installation
   gazebo --version
   ```

3. **OpenCV Import Errors**:
   ```bash
   # Install OpenCV for Python
   pip3 install opencv-python
   ```

4. **Permission Issues**:
   ```bash
   # Fix workspace permissions
   sudo chown -R $USER:$USER ~/ros2_ws
   ```

### Performance Optimization

- **Algorithm Selection**: Choose optimal algorithm for maze complexity
- **Parameter Tuning**: Adjust PID gains for smoother motion
- **Resource Management**: Monitor CPU and memory usage
- **Visualization Settings**: Reduce GUI overhead for performance

## Academic Context

This project demonstrates advanced robotics concepts:

- **Sensor Integration**: Computer vision for environment perception
- **State Estimation**: Robot localization and pose tracking
- **Path Planning**: Graph search and optimization algorithms
- **Motion Control**: PID controllers and trajectory execution
- **System Integration**: Multi-subsystem coordination
- **Performance Analysis**: Algorithm comparison and metrics

## Contributing

1. **Code Style**: Follow PEP 8 and ROS2 conventions
2. **Documentation**: Update README and code comments
3. **Testing**: Add unit tests for new features
4. **Performance**: Profile changes for impact on metrics

## License

This project is licensed under the MIT License - see the LICENSE file for details.

## Acknowledgments

- **Original Framework**: Haider Abbasi
- **Enhancements**: M.Sameer Saadi (single run mode, metrics, GUI, documentation)
- **ROS2 Community**: For tools and libraries
- **OpenCV Team**: Computer vision capabilities
- **Gazebo Developers**: Simulation platform

---

**Note**: This project serves as an excellent example of modern robotics development, combining computer vision, path planning, and control systems in a comprehensive ROS2 framework.
