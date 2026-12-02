#include "io/camera.hpp"
#include "tasks/light_detect/Detect.hpp"
#include "tools/exiter.hpp"
#include "tools/yaml.hpp"

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{
struct TargetObservation
{
  bool valid = false;
  double score = 0.0;
  double area = 0.0;
  cv::Rect2d box;
  cv::Point2d center;
};

// 与 standard (main.cpp) 同一套检测算法：detect_fast 粗检 + 双灯面积选择 + ROI 精修。
// aim_at_outpost 固定 false（单机无云台目标下发，默认锁第二大的基地侧）。
TargetObservation detect_target(
  LightDetect & detector, cv::Mat & image,
  const cv::Scalar & hsv_lower, const cv::Scalar & hsv_upper,
  double dual_target_area_threshold, double min_circularity)
{
  double scale_unused = 1.0;
  auto lights = detector.detect_fast(image, scale_unused);
  if (lights.empty()) return {};

  // 候选灯必须同时满足面积与圆度门限；只有一盏达标时它就是目标，
  // 不必强求同屏两盏。
  std::vector<const LightDetect::Light *> candidates;
  for (const auto & light : lights) {
    if (light.area >= dual_target_area_threshold && light.score >= min_circularity)
      candidates.push_back(&light);
  }
  if (candidates.empty()) return {};

  const LightDetect::Light * best = nullptr;
  if (candidates.size() >= 2) {
    // 同屏多灯：前哨站灯斑最大，基地取第二大（与 standard 基地分支一致）
    std::sort(
      candidates.begin(), candidates.end(),
      [](const auto * a, const auto * b) { return a->area > b->area; });
    best = candidates[1];
  } else {
    best = candidates[0];
  }

  TargetObservation result;
  result.valid = true;
  result.score = best->score;
  result.box = best->box;
  result.center = best->center_point;
  result.area = best->box.area();  // 面积用外接框，不用轮廓面积

  const cv::Rect image_bounds(0, 0, image.cols, image.rows);
  const cv::Rect2d clipped_box =
    result.box & cv::Rect2d(0.0, 0.0, image.cols, image.rows);
  const int x0 = std::clamp(static_cast<int>(std::floor(clipped_box.x)), 0, image.cols);
  const int y0 = std::clamp(static_cast<int>(std::floor(clipped_box.y)), 0, image.rows);
  const int x1 = std::clamp(
    static_cast<int>(std::ceil(clipped_box.x + clipped_box.width)), 0, image.cols);
  const int y1 = std::clamp(
    static_cast<int>(std::ceil(clipped_box.y + clipped_box.height)), 0, image.rows);

  if (x1 <= x0 || y1 <= y0) return result;

  const cv::Rect roi(x0, y0, x1 - x0, y1 - y0);
  const cv::Mat patch = image(roi).clone();
  cv::Mat hsv;
  cv::Mat mask;
  cv::cvtColor(patch, hsv, cv::COLOR_BGR2HSV);
  cv::inRange(hsv, hsv_lower, hsv_upper, mask);
  cv::erode(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);
  cv::dilate(mask, mask, cv::Mat(), cv::Point(-1, -1), 1);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (!contours.empty()) {
    const auto contour_it = std::max_element(
      contours.begin(), contours.end(),
      [](const auto & left, const auto & right) {
        return cv::contourArea(left) < cv::contourArea(right);
      });
    const auto moments = cv::moments(*contour_it);
    if (moments.m00 > 1e-5) {
      result.center = cv::Point2d(
        moments.m10 / moments.m00 + roi.x, moments.m01 / moments.m00 + roi.y);
    }
  }

  return result;
}

// The transmission view shows the target box, detection info, and fps.
cv::Mat make_display(
  const cv::Mat & image, const TargetObservation & observation, double yaw_offset,
  double fps, const cv::Size & display_size, const std::string & serial_number)
{
  cv::Mat display;
  cv::resize(image, display, display_size);
  const double scale_x = static_cast<double>(display.cols) / image.cols;
  const double scale_y = static_cast<double>(display.rows) / image.rows;

  if (observation.valid) {
    const cv::Rect2d scaled_box(
      observation.box.x * scale_x, observation.box.y * scale_y,
      observation.box.width * scale_x, observation.box.height * scale_y);
    cv::rectangle(display, scaled_box, cv::Scalar(0, 0, 255), 2);
    const cv::Point2d center(
      observation.center.x * scale_x, observation.center.y * scale_y);
    cv::drawMarker(display, center, cv::Scalar(0, 255, 0), cv::MARKER_CROSS, 16, 2);
  }

  // 第一行：帧率 + 偏移 + 置信度
  std::ostringstream line1;
  line1 << "fps=" << std::fixed << std::setprecision(1) << fps
        << " offset=" << yaw_offset << "px conf=" << std::setprecision(2)
        << observation.score;
  cv::putText(
    display, line1.str(), cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.65,
    cv::Scalar(0, 255, 255), 2);

  // 第二行：识别信息（质心坐标 / 框尺寸 / 面积）
  std::ostringstream line2;
  if (observation.valid) {
    line2 << "center=(" << static_cast<int>(observation.center.x) << ","
          << static_cast<int>(observation.center.y) << ") box="
          << static_cast<int>(observation.box.width) << "x"
          << static_cast<int>(observation.box.height)
          << " area=" << static_cast<int>(observation.area);
    cv::putText(
      display, line2.str(), cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 0.6,
      cv::Scalar(0, 255, 0), 2);
  } else {
    cv::putText(
      display, "no target", cv::Point(10, 50), cv::FONT_HERSHEY_SIMPLEX, 0.6,
      cv::Scalar(0, 0, 255), 2);
  }

  // [SERIAL-DISPLAY] 画面右下角显示相机序列号，方便确认当前使用的是哪台相机
  cv::putText(
    display, serial_number.empty() ? "SN:(unknown)" : "SN:" + serial_number,
    cv::Point(display.cols - 150, display.rows - 10),
    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 255, 255), 1);

  return display;
}

template <typename T>
T optional_config(const YAML::Node & yaml, const std::string & key, const T & fallback)
{
  return yaml[key] ? yaml[key].as<T>() : fallback;
}

}  // namespace

int main()
{
  tools::Exiter exiter;

  const std::string config_path = "configs/test.yaml";
  const auto yaml = tools::load(config_path);

  const auto green_lower_values =
    optional_config<std::vector<int>>(yaml, "green_lower", {35, 100, 100});
  const auto green_upper_values =
    optional_config<std::vector<int>>(yaml, "green_upper", {85, 255, 255});
  if (green_lower_values.size() != 3 || green_upper_values.size() != 3) {
    tools::logger()->error("green_lower and green_upper must contain [H, S, V].");
    return 1;
  }
  const cv::Scalar hsv_lower(
    green_lower_values[0], green_lower_values[1], green_lower_values[2]);
  const cv::Scalar hsv_upper(
    green_upper_values[0], green_upper_values[1], green_upper_values[2]);

  const auto display_enabled = optional_config<bool>(yaml, "display_enabled", true);
  const auto display_size_values =
    optional_config<std::vector<int>>(yaml, "display_size", {640, 480});
  const cv::Size display_size(
    display_size_values.size() == 2 ? display_size_values[0] : 640,
    display_size_values.size() == 2 ? display_size_values[1] : 480);
  if (display_size.width <= 0 || display_size.height <= 0) {
    tools::logger()->error("display_size must contain positive [width, height].");
    return 1;
  }

  // Horizontal offset reference point: same fallback rule as
  // StereoRangeEstimator (left_camera_matrix first, then camera_matrix).
  const auto left_matrix =
    optional_config<std::vector<double>>(yaml, "left_camera_matrix", {});
  const auto base_matrix = optional_config<std::vector<double>>(yaml, "camera_matrix", {});
  const auto & camera_matrix = left_matrix.size() == 9 ? left_matrix : base_matrix;
  if (camera_matrix.size() != 9) {
    tools::logger()->error("camera_matrix or left_camera_matrix must contain 9 values.");
    return 1;
  }
  const double principal_x = camera_matrix[2];

  // 与 standard 相同的候选门限（面积 + 圆度同时达标，同屏多灯锁第二大）
  const auto dual_target_area_threshold =
    optional_config<double>(yaml, "dual_target_area_threshold", 30.0);
  const auto min_circularity = optional_config<double>(yaml, "min_circularity", 0.6);

  io::Camera camera(config_path);  // 不指定角色/序列号：枚举到第一台相机即用
  LightDetect detector(config_path);

  std::atomic<bool> exit_monitor_quit{false};

  // Ctrl+C 只会置退出标志；停掉相机才能唤醒 camera.read() 的阻塞等待，
  // 避免相机断流时进程卡死。
  std::thread exit_monitor{[&] {
    while (!exit_monitor_quit.load() && !exiter.exit())
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (exiter.exit()) camera.stop();
  }};

  // [SERIAL-DISPLAY] 从驱动读取实际选中设备的序列号（SDK 上报，与 yaml 配置无关）。
  // 序列号由守护线程在 capture_start 中记录，构造完成时可能尚未就绪（USB 枚举/复位耗时），
  // 因此声明为空串，在主循环里持续刷新直到拿到。
  std::string serial_number;

  if (display_enabled) cv::namedWindow("Single Dart Guide", cv::WINDOW_AUTOSIZE);

  // FPS 统计：每秒汇总一次
  std::size_t fps_count = 0;
  double fps = 0.0;
  auto fps_start = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    cv::Mat image;
    std::chrono::steady_clock::time_point captured_timestamp;
    if (!camera.read(image, captured_timestamp)) {
      tools::logger()->warn("camera read stopped.");
      break;
    }
    if (image.empty()) continue;

    auto observation =
      detect_target(
        detector, image, hsv_lower, hsv_upper, dual_target_area_threshold, min_circularity);

    const double yaw_offset = observation.valid ? observation.center.x - principal_x : 0.0;

    ++fps_count;
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - fps_start).count();
    if (elapsed >= 1.0) {
      fps = fps_count / elapsed;
      fps_count = 0;
      fps_start = now;
      std::printf(
        "[fps] %.1f | offset %.2f px | score %.3f%s\n",
        fps, yaw_offset, observation.score, observation.valid ? "" : " (no target)");
    }

    if (display_enabled) {
      if (serial_number.empty()) serial_number = camera.serial();  // [SERIAL-DISPLAY]
      const auto display =
        make_display(image, observation, yaw_offset, fps, display_size, serial_number);
      cv::imshow("Single Dart Guide", display);
      if (cv::waitKey(1) == 'q') break;
    }
  }

  exit_monitor_quit.store(true);
  if (exit_monitor.joinable()) exit_monitor.join();
  camera.stop();
  if (display_enabled) cv::destroyAllWindows();
  return 0;
}
