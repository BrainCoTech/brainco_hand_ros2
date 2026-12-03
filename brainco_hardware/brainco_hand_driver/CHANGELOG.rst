^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package revo2_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.0.0 (2026-11-27)
------------------

* Added joint position and velocity command interfaces with runtime control mode switching
* Added six-joint PID position tracking controller with velocity feedforward, integral compensation and anti-windup protection
* Added per-finger physical position range mapping and joint position limits
* Added configurable normalized and physical unit modes with velocity calibration parameters
* Added five-finger tactile feedback interfaces with configurable polling frequency
* Added ROS services for manual tactile sensor enable and calibration
* Added motor current and motor state feedback with consecutive read failure handling
* Added configurable current limits and maximum speed for the thumb metacarpal motor
* Added independent controller managers and control mode configuration for dual hands
* Unified single-hand and dual-hand launch configurations, controller templates and Xacro macros
* Added configurable control update rate and mock hardware support
* Improved device connection retry and controller startup sequencing
* Added SDK-independent serial port detection and persistent udev device naming tools
* Added configurable SDK file logging and rate-limited command and feedback debugging
* Updated Stark SDK and downloader to version 2.0.9
* Updated device information decoding to use the SDK v2.0.9 public ABI
* Improved SDK download and platform cache validation
* Added SDK license installation
* Fixed CAN FD session limitations to support dual-hand operation within a single process

1.2.0 (2026-01-29)
------------------

* Changed default controller to joint_trajectory_controller
* Changed default configuration to not use namespace
* Added EtherCAT download link in documentation
* Added compilation selection support for different protocols (Modbus/CAN FD/EtherCAT)
* Split driver and moveit packages for better modularity
* Updated SDK to version 1.0.0
* Fixed dlopen error for libusbcanfd.so.1.0.12 library
* Fixed C++ compilation warnings

1.1.0 (2025-11-07)
------------------

* Added CAN FD communication protocol support
* Unified protocol configuration system with YAML-based configs
* ZLG USB-CAN FD driver integration (vendor-embedded)
* Simplified launch parameters with protocol selection
* Enhanced hardware interface for protocol-agnostic operation
* Maintained backward compatibility with existing Modbus setup

1.0.0 (2025-11-06)
------------------

* Initial release of revo2_driver package
* Modbus hardware interface implementation for Revo2 dexterous hands
* Support for both left and right hand configurations
* Integrated ros2_control with trajectory controllers

