# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added
- Initial project structure for AET Emergency Reverse System
- Multi-platform HAL architecture (NVIDIA Orin-X, Horizon J5, Qualcomm SA8775P)
- BEV + Transformer perception pipeline design
- Quintic polynomial trajectory planning
- 6-condition trigger decision system
- CAN-FD communication for brake, steering, and gear control
- Vehicle actuator control layer
- ISO 26262 functional safety architecture
- CMake build system for multi-platform compilation
- Docker build environments for all three platforms

### Planned
- NVIDIA DRIVE SDK integration (DriveWorks 5, CUDA, TensorRT)
- Horizon OpenExplorer SDK integration (BPU, AIDI, Taige)
- Qualcomm Snapdragon Ride SDK integration (SNPE, Hexagon DSP)
- CARLA simulation environment setup
- PreScan HIL testing framework
- ISO 26262 ASIL-D certification documentation
- Real vehicle testing protocols

## [0.1.0] - 2026-05-12

### Initial Release
- Core perception layer implementation
- Path planning algorithms
- Decision controller with safety validation
- Vehicle control via CAN bus
- Basic test scenarios

---

**Note**: This project is in early development and NOT ready for production use.
