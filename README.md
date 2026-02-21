# Camera Calibration Tools

A small suite of modern **C++23 + OpenCV** command-line applications for performing monocular camera calibration and geometric image correction.

This project provides a complete workflow:

1. 📸 Capture checkerboard images  
2. 📐 Solve for intrinsic calibration parameters  
3. 🧮 Undistort a directory of images using the computed calibration  

All tools are built with CMake and use OpenCV’s `calib3d` module.

---

## Features

- C++23
- OpenCV (core, imgproc, highgui, videoio, calib3d)
- Clean CLI-style tools
- Outputs binaries to `build/bin`
- Designed for reproducible, directory-based workflows

---

## Project Structure

```
camera_calibration/
│
├── CMakeLists.txt
├── capture_checkerboard_images.cpp
├── solve_calibration.cpp
└── undistort_images.cpp
```

### Executables

| Program                        | Purpose |
|--------------------------------|---------|
| `capture_checkerboard_images`  | Capture calibration images from a live camera |
| `solve_calibration`            | Compute camera matrix and distortion coefficients |
| `undistort_images`             | Apply geometric correction to a directory of images |

---

## Requirements

- CMake ≥ 3.20
- C++23-capable compiler (Clang, GCC, MSVC)
- OpenCV with the following components:
  - core
  - imgproc
  - highgui
  - videoio
  - calib3d

Example install (Ubuntu):

```bash
sudo apt install libopencv-dev
```

---

## Build Instructions

```bash
git clone <your-repo-url>
cd camera_calibration
mkdir build
cmake -S . -B build -G Ninja
cmake --build build
```

Binaries will be placed in:

```
build/bin/
```

---

# Workflow

## 1️⃣ Capture Checkerboard Images

Use this tool to collect calibration images from a live camera.

Example:

```bash
./build/bin/capture_checkerboard_images
```

Typical workflow:

- Position checkerboard at different orientations and distances
- Ensure good coverage of image plane
- Capture 15–30 images
- Store them in a directory for calibration

Good calibration practice:
- Vary tilt and rotation
- Cover image corners
- Avoid motion blur
- Maintain sharp focus

---

## 2️⃣ Solve Calibration

After collecting checkerboard images:

```bash
./build/bin/solve_calibration <image_directory> <rows> <cols> <square_size>
```

Where:

- `<image_directory>` = directory containing checkerboard images
- `<rows>` = number of inner corners (vertical)
- `<cols>` = number of inner corners (horizontal)
- `<square_size>` = physical square size (e.g., in mm or meters)

Outputs typically include:

- Camera matrix (intrinsics)
- Distortion coefficients
- YAML file containing calibration parameters

These parameters are then used for undistortion.

---

## 3️⃣ Undistort Images

Apply geometric correction to a directory of images:

```bash
./build/bin/undistort_images <image_directory> <calibration_yaml>
```

The program:

- Loads calibration parameters
- Creates a new directory (e.g., `undistorted/`)
- Writes geometrically corrected images there

---

# Calibration Notes

The calibration estimates:

- Focal lengths (fx, fy)
- Principal point (cx, cy)
- Radial distortion (k1, k2, k3)
- Tangential distortion (p1, p2)

The distortion model follows OpenCV’s standard Brown–Conrady formulation.

---

# Example Directory Layout

```
project/
│
├── camera_intrisics.yaml
├── images/
│     image_001.jpg
│     image_002.jpg
│     ...
│─────│
      └── undistorted/
            image_001.jpg
            image_002.jpg
```

---

# Recommended Practices

- Use at least 20–30 checkerboard images
- Cover entire field of view
- Avoid coplanar-only poses
- Ensure accurate square size measurement
- Use consistent units

---

# License

This project is licensed under the MIT License.  
Copyright (c) 2026 Carl Salvaggio.

See the [LICENSE](LICENSE) file for details.

---

# Contact

**Carl Salvaggio, Ph.D.**  
Email: carl.salvaggio@rit.edu

[Chester F. Carlson Center for Imaging Science](https://www.rit.edu/science/chester-f-carlson-center-imaging-science)  
[Rochester Institute of Technology](https://www.rit.edu)  
Rochester, New York 14623  
United States

---

If you use this tool in research or coursework, please consider citing or referencing the repository.

