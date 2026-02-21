#include <chrono>
#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace fs = std::filesystem;

struct CaptureEntry {
  std::string filename;              // relative (e.g. images/frame_0001.png)
  std::vector<cv::Point2f> corners;  // detected checkerboard corners
  std::vector<cv::Point2f> hull;     // convex hull for overlay
};

static void Beep() {
  std::cout << "\a" << std::flush;  // ASCII bell
}

static std::vector<cv::Point2f> ComputeHull(
    const std::vector<cv::Point2f>& pts) {
  if (pts.size() < 3) return {};
  std::vector<cv::Point2f> hull;
  cv::convexHull(pts, hull);
  return hull;
}

static void DrawHull(cv::Mat& img, const std::vector<cv::Point2f>& hull,
                     const cv::Scalar& color, int thickness) {
  if (hull.size() < 3) return;
  std::vector<cv::Point> poly;
  poly.reserve(hull.size());
  for (const auto& p : hull) poly.emplace_back(cvRound(p.x), cvRound(p.y));
  const cv::Point* pts = poly.data();
  int npts = static_cast<int>(poly.size());
  cv::polylines(img, &pts, &npts, 1, true, color, thickness, cv::LINE_AA);
}

static void SaveDetections(const fs::path& out_dir, const cv::Size& board_size,
                           double square_size,
                           const std::vector<CaptureEntry>& entries) {
  cv::FileStorage fs_yaml((out_dir / "detections.yaml").string(),
                          cv::FileStorage::WRITE);
  fs_yaml << "board_cols" << board_size.width;
  fs_yaml << "board_rows" << board_size.height;
  fs_yaml << "square_size" << square_size;
  fs_yaml << "entries" << "[";
  for (const auto& e : entries) {
    fs_yaml << "{";
    fs_yaml << "filename" << e.filename;
    fs_yaml << "corners" << e.corners;
    fs_yaml << "hull" << e.hull;
    fs_yaml << "}";
  }
  fs_yaml << "]";
}

static void PrintUsage() {
  std::cout
      << "Usage:\n"
      << "  capture_checkerboard_images <camera_index> <dataset_dir>\n"
      << "               --cols <int> --rows <int> --square <double>\n"
      << "               [--interval <sec>] [--delay <sec>] [--stable <N>]\n\n"
      << "Chessboard params:\n"
      << "  --cols / --rows are INNER CORNER counts (e.g. 9x6 means 9 by 6 "
         "inner corners).\n"
      << "  --square is square size in meters (recommended), e.g. 0.025 for 25 "
         "mm.\n\n"
      << "Auto-capture:\n"
      << "  --interval 3   capture every 3 seconds (only when board detected)\n"
      << "  --delay 5      wait 5 seconds before first auto capture\n"
      << "  --stable 5     require 5 consecutive good detections before "
         "capture\n\n"
      << "Controls:\n"
      << "  SPACE : manual capture\n"
      << "  r     : reset session\n"
      << "  q/ESC : quit\n\n"
      << "On exit, writes: <dataset_dir>/coverage_outlines.png\n";
}

int main(int argc, char** argv) {
  if (argc < 3) {
    PrintUsage();
    return 1;
  }
  if (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help") {
    PrintUsage();
    return 0;
  }

  int cam_index = std::stoi(argv[1]);
  fs::path out_dir = fs::path(argv[2]);
  fs::path img_dir = out_dir / "images";
  fs::create_directories(img_dir);

  // Required checkerboard params
  int cols = -1, rows = -1;
  double square_size = -1.0;

  // Auto-capture params
  double interval_sec = 0.0;  // 0 disables
  double delay_sec = 0.0;
  int stable_required = 0;

  for (int i = 3; i < argc; ++i) {
    std::string a = argv[i];
    auto need = [&](const std::string& flag) {
      if (i + 1 >= argc) {
        std::cerr << "Missing value after " << flag << "\n";
        std::exit(1);
      }
    };

    if (a == "--cols") {
      need(a);
      cols = std::stoi(argv[++i]);
    } else if (a == "--rows") {
      need(a);
      rows = std::stoi(argv[++i]);
    } else if (a == "--square") {
      need(a);
      square_size = std::stod(argv[++i]);
    } else if (a == "--interval") {
      need(a);
      interval_sec = std::stod(argv[++i]);
    } else if (a == "--delay") {
      need(a);
      delay_sec = std::stod(argv[++i]);
    } else if (a == "--stable") {
      need(a);
      stable_required = std::stoi(argv[++i]);
    } else {
      std::cerr << "Unknown arg: " << a << "\n";
    }
  }

  if (cols <= 0 || rows <= 0 || square_size <= 0.0) {
    std::cerr << "Error: you must specify --cols, --rows, --square\n\n";
    PrintUsage();
    return 1;
  }

  const cv::Size board_size(cols, rows);
  const bool auto_mode = (interval_sec > 0.0);

  cv::VideoCapture cap(cam_index);
  if (!cap.isOpened()) {
    std::cerr << "Error: could not open camera index " << cam_index << "\n";
    return 1;
  }

  using clock = std::chrono::steady_clock;
  auto program_start = clock::now();
  auto last_capture = program_start;

  std::vector<CaptureEntry> entries;
  int frame_idx = 0;
  int stable_count = 0;

  cv::Mat frame, gray;

  // Coverage canvas saved on exit
  // It is nitialized after the first valid frame to match frame size/type.
  cv::Mat coverage_canvas;
  bool coverage_initialized = false;

  auto finalize_and_save_coverage = [&]() {
    if (!coverage_initialized) return;
    fs::path out_img = out_dir / "coverage_outlines.png";
    if (cv::imwrite(out_img.string(), coverage_canvas)) {
      std::cout << "Wrote coverage image: " << out_img << "\n";
    } else {
      std::cerr << "Failed to write coverage image: " << out_img << "\n";
    }
  };

  while (true) {
    cap >> frame;
    if (frame.empty()) break;

    // Initialize coverage canvas with first frame size/type
    if (!coverage_initialized) {
      coverage_canvas = cv::Mat::zeros(frame.size(), CV_8UC3);
      coverage_initialized = true;
    }

    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

    std::vector<cv::Point2f> corners;
    bool found = cv::findChessboardCornersSB(
        gray, board_size, corners,
        cv::CALIB_CB_EXHAUSTIVE | cv::CALIB_CB_ACCURACY);

    if (found && static_cast<int>(corners.size()) == cols * rows)
      stable_count++;
    else
      stable_count = 0;

    bool stable_ok =
        (stable_required <= 0) ? true : (stable_count >= stable_required);

    cv::Mat vis = frame.clone();

    // Draw fading outlines for previous captures on live view
    int N = static_cast<int>(entries.size());
    for (int i = 0; i < N; ++i) {
      float t =
          (N <= 1) ? 1.0f : static_cast<float>(i) / (N - 1);  // 0 old -> 1 new
      float intensity = 0.25f + 0.75f * t;
      int thickness = (i == N - 1) ? 3 : 2;
      cv::Scalar color(0, 255 * intensity, 255 * intensity);  // yellow-ish
      DrawHull(vis, entries[i].hull, color, thickness);
    }

    // Current detection overlay
    if (found) {
      cv::drawChessboardCorners(vis, board_size, corners, found);
      auto hull = ComputeHull(corners);
      DrawHull(vis, hull, cv::Scalar(255, 0, 0), 2);

      std::string msg = "Chessboard detected";
      if (stable_required > 0) {
        msg += " (stable " + std::to_string(stable_count) + "/" +
               std::to_string(stable_required) + ")";
      }
      msg += " - SPACE to capture";
      cv::putText(vis, msg, {20, 30}, cv::FONT_HERSHEY_SIMPLEX, 0.75,
                  cv::Scalar(255, 255, 255), 2);
    } else {
      cv::putText(vis, "No checkerboard - aim at board", {20, 30},
                  cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(255, 255, 255), 2);
    }

    // Auto-capture timing + UI
    auto now = clock::now();
    double since_start =
        std::chrono::duration<double>(now - program_start).count();
    double since_last =
        std::chrono::duration<double>(now - last_capture).count();

    bool ready_by_time = false;
    if (auto_mode) {
      if (since_start >= delay_sec && since_last >= interval_sec)
        ready_by_time = true;

      double t_next = interval_sec - since_last;
      if (since_start < delay_sec) t_next = delay_sec - since_start;
      if (t_next < 0) t_next = 0;

      char buf[160];
      std::snprintf(buf, sizeof(buf), "AUTO: every %.2fs | next in %.1fs%s",
                    interval_sec, t_next,
                    (stable_required > 0 ? " | stable-gated" : ""));
      cv::putText(vis, buf, {20, 60}, cv::FONT_HERSHEY_SIMPLEX, 0.70,
                  cv::Scalar(0, 255, 255), 2);
    }

    cv::imshow("capture_checkerboard_images (checkerboard)", vis);
    int key = cv::waitKey(1);

    if (key == 27 || key == 'q') {
      break;
    }

    if (key == 'r') {
      entries.clear();
      frame_idx = 0;
      stable_count = 0;
      program_start = clock::now();
      last_capture = program_start;

      // Reset coverage canvas too
      if (coverage_initialized) {
        coverage_canvas.setTo(cv::Scalar(0, 0, 0));
      }

      SaveDetections(out_dir, board_size, square_size, entries);
      std::cout << "Session reset.\n";
      continue;
    }

    bool manual_trigger = (key == ' ');
    bool auto_trigger = (auto_mode && ready_by_time);

    if ((manual_trigger || auto_trigger) && found && stable_ok) {
      last_capture = now;

      ++frame_idx;
      char namebuf[64];
      std::snprintf(namebuf, sizeof(namebuf), "frame_%04d.png", frame_idx);
      fs::path out_img = img_dir / namebuf;

      if (!cv::imwrite(out_img.string(), frame)) {
        std::cerr << "Failed to write " << out_img << "\n";
        continue;
      }

      CaptureEntry e;
      e.filename = (fs::path("images") / namebuf).string();
      e.corners = corners;
      e.hull = ComputeHull(corners);
      entries.push_back(std::move(e));

      SaveDetections(out_dir, board_size, square_size, entries);

      // Make newest capture stand out on the saved canvas:
      // use a vivid color & thicker line.
      DrawHull(coverage_canvas, entries.back().hull, cv::Scalar(0, 255, 255),
               3);

      Beep();
      std::cout << "Captured " << out_img << " (" << corners.size()
                << " corners)\n";
    } else if (manual_trigger && !found) {
      std::cerr << "Skipping capture: checkerboard not found.\n";
    } else if (manual_trigger && found && !stable_ok) {
      std::cerr << "Skipping capture: not stable yet.\n";
    }
  }

  // Save final coverage image on exit
  finalize_and_save_coverage();

  return 0;
}
