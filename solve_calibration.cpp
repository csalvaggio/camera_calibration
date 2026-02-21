#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

struct CaptureEntry {
  std::string filename;
  std::vector<cv::Point2f> corners;
};

static void PrintUsage() {
  std::cout << "Usage:\n"
            << "  solve_calibration <dataset_dir> [pixel_pitch_um]\n\n"
            << "Example:\n"
            << "  solve_calibration dataset\n"
            << "  solve_calibration dataset 2.0\n\n"
            << "Notes:\n"
            << "  - Intrinsics (fx,fy,cx,cy) are reported in pixels.\n"
            << "  - If pixel_pitch_um is provided, focal length is also "
               "reported in mm.\n";
}

static std::vector<CaptureEntry> LoadDetections(const fs::path& dataset_dir,
                                                cv::Size& board_size_out,
                                                double& square_size_out) {
  cv::FileStorage fs_yaml((dataset_dir / "detections.yaml").string(),
                          cv::FileStorage::READ);
  if (!fs_yaml.isOpened()) {
    throw std::runtime_error("Could not open detections.yaml in " +
                             dataset_dir.string());
  }

  int cols = 0, rows = 0;
  fs_yaml["board_cols"] >> cols;
  fs_yaml["board_rows"] >> rows;
  fs_yaml["square_size"] >> square_size_out;

  if (cols <= 0 || rows <= 0 || square_size_out <= 0) {
    throw std::runtime_error(
        "detections.yaml missing/invalid board_cols/board_rows/square_size");
  }
  board_size_out = cv::Size(cols, rows);

  cv::FileNode entries_node = fs_yaml["entries"];
  if (entries_node.type() != cv::FileNode::SEQ) {
    throw std::runtime_error("detections.yaml: 'entries' not a sequence");
  }

  std::vector<CaptureEntry> entries;
  for (auto it = entries_node.begin(); it != entries_node.end(); ++it) {
    CaptureEntry e;
    (*it)["filename"] >> e.filename;
    (*it)["corners"] >> e.corners;
    if (!e.filename.empty() && !e.corners.empty()) {
      entries.push_back(std::move(e));
    }
  }
  return entries;
}

static std::vector<cv::Point3f> MakeObjectCorners(const cv::Size& board_size,
                                                  double square_size) {
  // board_size is inner corners (cols x rows)
  std::vector<cv::Point3f> obj;
  obj.reserve(board_size.area());
  for (int r = 0; r < board_size.height; ++r) {
    for (int c = 0; c < board_size.width; ++c) {
      obj.emplace_back(static_cast<float>(c * square_size),
                       static_cast<float>(r * square_size), 0.0f);
    }
  }
  return obj;
}

int main(int argc, char** argv) {
  if (argc < 2) {
    PrintUsage();
    return 1;
  }
  if (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
    PrintUsage();
    return 0;
  }

  fs::path dataset_dir = fs::path(argv[1]);

  std::optional<double> pixel_pitch_um;
  if (argc >= 3) {
    pixel_pitch_um = std::stod(argv[2]);
    if (*pixel_pitch_um <= 0.0) {
      std::cerr << "pixel_pitch_um must be > 0\n";
      return 1;
    }
  }

  cv::Size board_size;
  double square_size = 0.0;
  std::vector<CaptureEntry> entries;

  try {
    entries = LoadDetections(dataset_dir, board_size, square_size);
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }

  if (entries.size() < 5) {
    std::cerr << "Need more captures. Recommend 15–30 diverse views.\n"
              << "Found: " << entries.size() << "\n";
    return 1;
  }

  // Read first image to get size
  cv::Mat first = cv::imread((dataset_dir / entries[0].filename).string(),
                             cv::IMREAD_COLOR);
  if (first.empty()) {
    std::cerr << "Could not read first image: "
              << (dataset_dir / entries[0].filename) << "\n";
    return 1;
  }
  cv::Size image_size = first.size();

  // Build calibration vectors
  std::vector<std::vector<cv::Point2f>> image_points;
  std::vector<std::vector<cv::Point3f>> object_points;

  auto obj = MakeObjectCorners(board_size, square_size);

  for (const auto& e : entries) {
    if (static_cast<int>(e.corners.size()) != board_size.area()) continue;
    image_points.push_back(e.corners);
    object_points.push_back(obj);
  }

  if (image_points.size() < 5) {
    std::cerr << "Not enough usable captures with full corner sets. Usable: "
              << image_points.size() << "\n";
    return 1;
  }

  cv::Mat K = cv::Mat::eye(3, 3, CV_64F);
  cv::Mat D;
  std::vector<cv::Mat> rvecs, tvecs;

  int flags = 0;
  cv::TermCriteria criteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS,
                            100, 1e-9);

  double rms = cv::calibrateCamera(object_points, image_points, image_size, K,
                                   D, rvecs, tvecs, flags, criteria);

  const double fx = K.at<double>(0, 0);
  const double fy = K.at<double>(1, 1);
  const double cx = K.at<double>(0, 2);
  const double cy = K.at<double>(1, 2);

  std::cout << "Dataset: " << dataset_dir << "\n";
  std::cout << "Board (inner corners): " << board_size.width << " x "
            << board_size.height << "\n";
  std::cout << "Square size: " << square_size
            << " (same units as you specified; recommended meters)\n";
  std::cout << "Image size: " << image_size.width << " x " << image_size.height
            << "\n";
  std::cout << "Used captures: " << image_points.size() << "\n\n";

  std::cout << "RMS reprojection error: " << rms << "\n\n";
  std::cout << "Camera matrix K:\n" << K << "\n\n";
  std::cout << "Distortion coefficients D:\n" << D.t() << "\n\n";

  std::cout << "Intrinsics (pixels):\n"
            << "  fx = " << fx << " px\n"
            << "  fy = " << fy << " px\n"
            << "  cx = " << cx << " px\n"
            << "  cy = " << cy << " px\n";

  if (pixel_pitch_um.has_value()) {
    double pitch_mm = (*pixel_pitch_um) * 1e-3;  // um -> mm
    double fmm_x = fx * pitch_mm;
    double fmm_y = fy * pitch_mm;

    std::cout << "\nPhysical conversions (using provided pixel pitch):\n"
              << "  pixel pitch = " << *pixel_pitch_um << " um\n"
              << "  focal length (x) = " << fmm_x << " mm\n"
              << "  focal length (y) = " << fmm_y << " mm\n";
  } else {
    std::cout << "\nTo report focal length in mm: provide pixel_pitch_um.\n"
              << "Example: solve_calibration dataset 2.0\n";
  }

  // Save YAML
  cv::FileStorage out((dataset_dir / "camera_intrinsics.yaml").string(),
                      cv::FileStorage::WRITE);
  out << "image_width" << image_size.width;
  out << "image_height" << image_size.height;
  out << "board_cols" << board_size.width;
  out << "board_rows" << board_size.height;
  out << "square_size" << square_size;
  out << "camera_matrix" << K;
  out << "dist_coeffs" << D;
  out << "rms_reprojection_error" << rms;
  if (pixel_pitch_um.has_value()) out << "pixel_pitch_um" << *pixel_pitch_um;
  out.release();

  std::cout << "\nWrote: " << (dataset_dir / "camera_intrinsics.yaml") << "\n";
  return 0;
}
