#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

static void PrintUsage() {
  std::cout
      << "Usage:\n"
      << "  undistort_images <image_dir> <camera_intrinsics.yaml>\n"
      << "               [--alpha A] [--overwrite] [--preserve-metadata] "
         "[--preserve-timestamps]\n\n"
      << "Options:\n"
      << "  --alpha A              A in [0,1]. 0=crop to valid region, 1=keep "
         "all pixels (black borders). Default 0\n"
      << "  --overwrite            Overwrite existing files in undistorted/\n"
      << "  --preserve-metadata    Copy metadata (EXIF/IPTC/XMP/ICC + extended "
         "tags) from source to output\n"
      << "                         for JPEG and TIFF using exiftool.\n"
      << "  --preserve-exif        Alias for --preserve-metadata (legacy)\n"
      << "  --preserve-timestamps  Copy filesystem modified time (mtime) from "
         "source to output for ALL formats\n\n"
      << "Output:\n"
      << "  Creates: <image_dir>/undistorted/\n"
      << "  Writes corrected images there with ORIGINAL filenames.\n";
}

static std::string ToLower(std::string s) {
  for (auto& c : s)
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

static bool HasImageExtension(const fs::path& p) {
  static const std::set<std::string> exts = {".png",  ".jpg", ".jpeg", ".tif",
                                             ".tiff", ".bmp", ".webp"};
  return exts.count(ToLower(p.extension().string())) > 0;
}

static bool IsJpegOrTiff(const fs::path& p) {
  auto e = ToLower(p.extension().string());
  return (e == ".jpg" || e == ".jpeg" || e == ".tif" || e == ".tiff");
}

// Quote for shell safety (handles spaces; also escapes quotes)
static std::string ShellQuote(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    if (c == '"')
      out += "\\\"";
    else
      out += c;
  }
  out += "\"";
  return out;
}

static bool ReadCalibration(const fs::path& yaml_path, cv::Mat& K, cv::Mat& D) {
  cv::FileStorage fs_yaml(yaml_path.string(), cv::FileStorage::READ);
  if (!fs_yaml.isOpened()) return false;

  fs_yaml["camera_matrix"] >> K;
  fs_yaml["dist_coeffs"] >> D;

  if (K.empty() || D.empty()) return false;
  if (K.rows != 3 || K.cols != 3) return false;

  if (K.type() != CV_64F) K.convertTo(K, CV_64F);
  if (D.type() != CV_64F) D.convertTo(D, CV_64F);

  return true;
}

// Copy EXIF/XMP/IPTC/ICC + “extended” tags from src -> dst using exiftool.
// Returns true on success.
static bool CopyMetadataWithExifTool(const fs::path& src, const fs::path& dst) {
  // -P preserves file timestamps during the exiftool rewrite, but we also
  // copy timestamps explicitly afterward (portable + works for all formats).
  std::ostringstream cmd;
  cmd << "exiftool -q -q -P -overwrite_original "
      << "-TagsFromFile " << ShellQuote(src.string()) << " "
      << "-all:all -icc_profile -unsafe " << ShellQuote(dst.string());

  int rc = std::system(cmd.str().c_str());
  return (rc == 0);
}

static bool CopyMTime(const fs::path& src, const fs::path& dst) {
  try {
    auto t = fs::last_write_time(src);
    fs::last_write_time(dst, t);
    return true;
  } catch (...) {
    return false;
  }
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

  fs::path image_dir = fs::path(argv[1]);
  fs::path calib_yaml = fs::path(argv[2]);

  double alpha = 0.0;
  bool overwrite = false;
  bool preserve_metadata = false;
  bool preserve_timestamps = false;

  for (int i = 3; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--alpha" && i + 1 < argc) {
      alpha = std::stod(argv[++i]);
      if (alpha < 0.0) alpha = 0.0;
      if (alpha > 1.0) alpha = 1.0;
    } else if (a == "--overwrite") {
      overwrite = true;
    } else if (a == "--preserve-metadata" || a == "--preserve-exif") {
      preserve_metadata = true;
    } else if (a == "--preserve-timestamps") {
      preserve_timestamps = true;
    } else {
      std::cerr << "Unknown arg: " << a << "\n";
    }
  }

  if (!fs::exists(image_dir) || !fs::is_directory(image_dir)) {
    std::cerr << "Error: image_dir is not a directory: " << image_dir << "\n";
    return 1;
  }
  if (!fs::exists(calib_yaml)) {
    std::cerr << "Error: calibration YAML not found: " << calib_yaml << "\n";
    return 1;
  }

  cv::Mat K, D;
  if (!ReadCalibration(calib_yaml, K, D)) {
    std::cerr << "Error: failed to read camera_matrix / dist_coeffs from "
              << calib_yaml << "\n";
    return 1;
  }

  fs::path out_dir = image_dir / "undistorted";
  fs::create_directories(out_dir);

  std::vector<fs::path> files;
  for (const auto& entry : fs::directory_iterator(image_dir)) {
    if (!entry.is_regular_file()) continue;
    auto p = entry.path();
    if (HasImageExtension(p)) files.push_back(p);
  }

  if (files.empty()) {
    std::cerr << "No images found in " << image_dir << "\n";
    return 1;
  }

  std::cout << "Input dir:  " << image_dir << "\n";
  std::cout << "Calib:      " << calib_yaml << "\n";
  std::cout << "Output dir: " << out_dir << "\n";
  std::cout << "Alpha:      " << alpha << "\n";
  std::cout << "Overwrite:  " << (overwrite ? "yes" : "no") << "\n";
  std::cout << "Preserve metadata (JPEG/TIFF): "
            << (preserve_metadata ? "yes" : "no") << "\n";
  std::cout << "Preserve timestamps (mtime):   "
            << (preserve_timestamps ? "yes" : "no") << "\n";
  std::cout << "Images:     " << files.size() << "\n\n";

  bool maps_ready = false;
  cv::Size map_size;
  cv::Mat map1, map2;
  cv::Mat newK;

  int processed = 0;
  int skipped = 0;
  int failed = 0;
  int meta_failed = 0;
  int time_failed = 0;

  for (const auto& in_path : files) {
    cv::Mat img = cv::imread(in_path.string(), cv::IMREAD_UNCHANGED);
    if (img.empty()) {
      std::cerr << "Failed to read: " << in_path.filename() << "\n";
      failed++;
      continue;
    }

    // (Re)build maps if image size changes
    if (!maps_ready || img.size() != map_size) {
      map_size = img.size();

      cv::Rect valid_roi;
      newK = cv::getOptimalNewCameraMatrix(K, D, map_size, alpha, map_size,
                                           &valid_roi, true);
      cv::initUndistortRectifyMap(K, D, cv::Mat(), newK, map_size, CV_16SC2,
                                  map1, map2);

      maps_ready = true;
      std::cout << "Prepared undistort maps for size: " << map_size.width
                << " x " << map_size.height << "\n";
    }

    fs::path out_path = out_dir / in_path.filename();

    if (fs::exists(out_path) && !overwrite) {
      skipped++;
      continue;
    }

    cv::Mat undist;
    cv::remap(img, undist, map1, map2, cv::INTER_LINEAR, cv::BORDER_CONSTANT);

    if (!cv::imwrite(out_path.string(), undist)) {
      std::cerr << "Failed to write: " << out_path << "\n";
      failed++;
      continue;
    }

    // Metadata copy for JPEG + TIFF (only if requested)
    if (preserve_metadata && IsJpegOrTiff(in_path) && IsJpegOrTiff(out_path)) {
      if (!CopyMetadataWithExifTool(in_path, out_path)) {
        meta_failed++;
        std::cerr << "Warning: exiftool metadata copy failed for: "
                  << in_path.filename() << "\n";
      }
    }

    // Preserve filesystem modified time for ALL formats (if requested)
    if (preserve_timestamps) {
      if (!CopyMTime(in_path, out_path)) {
        time_failed++;
        std::cerr << "Warning: timestamp copy failed for: "
                  << in_path.filename() << "\n";
      }
    }

    processed++;
  }

  std::cout << "\nDone.\n"
            << "  processed:           " << processed << "\n"
            << "  skipped:             " << skipped << "\n"
            << "  failed:              " << failed << "\n"
            << "  metadata copy fail:  " << meta_failed
            << " (JPEG/TIFF only; requires exiftool)\n"
            << "  timestamp copy fail: " << time_failed << " (mtime)\n";

  return (failed == 0) ? 0 : 2;
}
