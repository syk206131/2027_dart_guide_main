// 双视图测试工具（dual_view）：同时并排看两种模式。
//
// 模式 1 - calib（标定视图）：实时显示 Laplacian 方差 / 灰度均值 / 角点检测，
//          键盘 s 切换自动保存开关，PASS 时按 3s 冷却写入 /home/syk/图片/<serial>/。
//          判据同 calib_capture：Lap>=50, Mean 60-110, 11x8 角点全检出。
//
// 模式 2 - detect（检测视图）：调用 LightDetect（HSV + 圆度筛选），
//          在窗口上画出所有目标轮廓 + 中心十字，顶部 HUD 实时显示每个目标的面积。
//
// 运行方式：
//   dual_view <config.yaml>                 # 单机模式：同帧两视图（参数共用 yaml 顶层值）
//   dual_view <config.yaml> left right      # 双机模式：left/right 各自用 yaml 分级 serial 开相机，
//                                             两套参数在窗口上可独立按键微调（仅影响本视图显示，
//                                             相机硬件参数仍是全局统一设置——海康 SDK 不支持分窗口参数）。
// 按键：
//   q / ESC  退出
//   s        切换 calib 视图自动保存 ON/OFF
//   r        清零统计（detect 视图显示用）
//
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "MvCameraControl.h"
#include "io/camera.hpp"
#include "tasks/light_detect/Detect.hpp"
#include "tools/yaml.hpp"

namespace
{

struct Params
{
  double exposure_ms;
  double gain;
  int width;
  int height;
  std::string vid_pid;
  std::string serial;      // 已解析后的（可能来自 role 分级，可能来自顶层）
  std::string window_tag;  // 显示用，例如 "LEFT"、"RIGHT"、"SINGLE"
};

// 从 yaml 读参数；若 role 非空，则 serial 取 <role>_camera.serial_number
Params load_params(const std::string & config_path, const std::string & role)
{
  auto yaml = tools::load(config_path);
  Params p;
  p.exposure_ms = tools::read<double>(yaml, "exposure_ms");
  p.gain = tools::read<double>(yaml, "gain");
  p.width = yaml["width"] ? yaml["width"].as<int>() : -1;
  p.height = yaml["height"] ? yaml["height"].as<int>() : -1;
  p.vid_pid = tools::read<std::string>(yaml, "vid_pid");
  if (!role.empty()) {
    std::string key = role + "_camera";
    if (!yaml[key] || !yaml[key]["serial_number"]) {
      throw std::runtime_error("no serial_number under " + key);
    }
    p.serial = yaml[key]["serial_number"].as<std::string>();
    p.window_tag = role == "left" ? "LEFT" : "RIGHT";
  } else {
    p.serial = yaml["serial_number"] ? yaml["serial_number"].as<std::string>() : "";
    p.window_tag = "SINGLE";
  }
  return p;
}

// 直接调海康 SDK 打开指定 serial 的相机并设置参数，返回 handle。失败返回 nullptr。
void * open_camera(const Params & p)
{
  unsigned short vid = 0, pid = 0;
  auto colon = p.vid_pid.find(':');
  if (colon != std::string::npos) {
    vid = std::stoi(p.vid_pid.substr(0, colon), nullptr, 16);
    pid = std::stoi(p.vid_pid.substr(colon + 1), nullptr, 16);
  }

  MV_CC_DEVICE_INFO_LIST list{};
  if (MV_CC_EnumDevices(MV_USB_DEVICE, &list) != MV_OK || list.nDeviceNum == 0) {
    std::cerr << "[" << p.window_tag << "] no camera found\n";
    return nullptr;
  }

  MV_CC_DEVICE_INFO * device = nullptr;
  for (unsigned int i = 0; i < list.nDeviceNum; ++i) {
    auto * d = list.pDeviceInfo[i];
    if (d == nullptr || d->nTLayerType != MV_USB_DEVICE) continue;
    const auto & usb = d->SpecialInfo.stUsb3VInfo;
    if (vid != 0 && (usb.idVendor != vid || usb.idProduct != pid)) continue;
    std::string s(
      reinterpret_cast<const char *>(usb.chSerialNumber),
      strnlen(reinterpret_cast<const char *>(usb.chSerialNumber), sizeof(usb.chSerialNumber)));
    if (!p.serial.empty() && s != p.serial) continue;
    device = d;
    break;
  }
  if (device == nullptr) {
    std::cerr << "[" << p.window_tag << "] no matching camera serial=" << p.serial << "\n";
    return nullptr;
  }

  void * handle = nullptr;
  if (MV_CC_CreateHandle(&handle, device) != MV_OK || MV_CC_OpenDevice(handle) != MV_OK) {
    std::cerr << "[" << p.window_tag << "] open camera failed (serial=" << p.serial << ")\n";
    if (handle) MV_CC_DestroyHandle(handle);
    return nullptr;
  }

  auto set_f = [&](const char * n, double v) {
    if (MV_CC_SetFloatValue(handle, n, v) != MV_OK)
      std::cerr << "[" << p.window_tag << "] set " << n << "=" << v << " failed\n";
  };
  auto set_e = [&](const char * n, unsigned int v) { MV_CC_SetEnumValue(handle, n, v); };

  set_e("TriggerMode", MV_TRIGGER_MODE_OFF);
  set_e("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_e("GainAuto", MV_GAIN_MODE_OFF);
  set_f("ExposureTime", p.exposure_ms * 1e3);
  set_f("Gain", p.gain);
  if (p.width > 0 && p.height > 0) {
    MV_CC_SetIntValue(handle, "Width", p.width);
    MV_CC_SetIntValue(handle, "Height", p.height);
  }

  if (MV_CC_StartGrabbing(handle) != MV_OK) {
    std::cerr << "[" << p.window_tag << "] start grabbing failed\n";
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    return nullptr;
  }
  std::cout << "[" << p.window_tag << "] camera opened serial=" << p.serial
            << " exposure=" << p.exposure_ms << "ms gain=" << p.gain << "\n";
  return handle;
}

// 从 handle 取一帧 BGR；失败返回空 Mat
cv::Mat grab_frame(void * handle)
{
  MV_FRAME_OUT raw{};
  if (MV_CC_GetImageBuffer(handle, &raw, 200) != MV_OK) return {};
  cv::Mat img(cv::Size(raw.stFrameInfo.nWidth, raw.stFrameInfo.nHeight), CV_8U, raw.pBufAddr);
  cv::Mat bgr;
  auto pt = raw.stFrameInfo.enPixelType;
  if (pt == PixelType_Gvsp_BayerGR8) cv::cvtColor(img, bgr, cv::COLOR_BayerGR2BGR);
  else if (pt == PixelType_Gvsp_BayerRG8) cv::cvtColor(img, bgr, cv::COLOR_BayerRG2BGR);
  else if (pt == PixelType_Gvsp_BayerGB8) cv::cvtColor(img, bgr, cv::COLOR_BayerGB2BGR);
  else if (pt == PixelType_Gvsp_BayerBG8) cv::cvtColor(img, bgr, cv::COLOR_BayerBG2BGR);
  else if (pt == PixelType_Gvsp_Mono8) cv::cvtColor(img, bgr, cv::COLOR_GRAY2BGR);
  else bgr = img.clone();
  MV_CC_FreeImageBuffer(handle, &raw);
  return bgr;
}

// ── calib 视图：标定指标 + 可选自动保存 ──────────────────────────────
struct CalibView
{
  bool save_enabled = false;
  std::string save_dir;
  std::chrono::steady_clock::time_point last_save =
    std::chrono::steady_clock::now() - std::chrono::seconds(10);
  int save_count = 0;
  double save_interval = 3.0;

  // 返回 true 表示刚保存了一张（供外部打印）
  bool process(const cv::Mat & bgr, cv::Mat & out, const std::string & serial)
  {
    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
    cv::Mat lap;
    cv::Laplacian(gray, lap, CV_64F);
    cv::Scalar m, sd;
    cv::meanStdDev(lap, m, sd);
    double laplacian = sd[0] * sd[0];
    double mean_val = cv::mean(gray)[0];
    bool lap_ok = laplacian >= 50.0;
    bool mean_ok = mean_val >= 60.0 && mean_val <= 110.0;
    cv::Size board(11, 8);
    std::vector<cv::Point2f> corners;
    bool found = cv::findChessboardCorners(gray, board, corners, cv::CALIB_CB_FAST_CHECK);
    bool pass = lap_ok && mean_ok && found;

    bool just_saved = false;
    if (pass && save_enabled) {
      double cooldown =
        save_interval - std::chrono::duration<double>(std::chrono::steady_clock::now() - last_save).count();
      if (cooldown <= 0) {
        auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        char fname[256];
        strftime(fname, sizeof(fname), "calib_%Y%m%d_%H%M%S.png", std::localtime(&t));
        std::string path = save_dir + "/" + fname;
        if (cv::imwrite(path, bgr)) {
          last_save = std::chrono::steady_clock::now();
          ++save_count;
          just_saved = true;
          std::cout << "[calib] saved " << path << " Lap=" << laplacian << " Mean=" << mean_val
                    << "\n";
        }
      }
    }

    out = bgr.clone();
    cv::rectangle(out, {8, 8}, {460, 150}, {0, 0, 0}, -1);
    cv::addWeighted(out, 0.55, bgr, 0.45, 0, out);
    auto color = [](bool ok) { return ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255); };
    char buf[160];
    snprintf(buf, sizeof(buf), "Lap: %.1f %s", laplacian, lap_ok ? "OK" : "LOW");
    cv::putText(out, buf, {16, 36}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(lap_ok), 2);
    snprintf(buf, sizeof(buf), "Mean: %.1f %s", mean_val,
      mean_ok ? "OK" : (mean_val < 60 ? "DARK" : "BRIGHT"));
    cv::putText(out, buf, {16, 64}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(mean_ok), 2);
    snprintf(buf, sizeof(buf), "Corners: %s", found ? "88/88" : "none");
    cv::putText(out, buf, {16, 92}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(found), 2);
    snprintf(buf, sizeof(buf), "Save: %s  saved: %d", save_enabled ? "ON" : "OFF", save_count);
    cv::putText(out, buf, {16, 120}, cv::FONT_HERSHEY_SIMPLEX, 0.7,
      save_enabled ? cv::Scalar(0, 255, 255) : cv::Scalar(128, 128, 128), 2);
    if (pass) cv::putText(out, "PASS", {16, 146}, cv::FONT_HERSHEY_SIMPLEX, 0.8, color(true), 2);
    else cv::putText(out, "FAIL", {16, 146}, cv::FONT_HERSHEY_SIMPLEX, 0.8, color(false), 2);
    if (found) cv::drawChessboardCorners(out, board, corners, true);
    return just_saved;
  }
};

// ── detect 视图：LightDetect + 面积 HUD ──────────────────────────────
struct DetectView
{
  LightDetect detector;
  explicit DetectView(const std::string & config_path) : detector(config_path) {}

  void process(cv::Mat & bgr, cv::Mat & out)
  {
    auto lights = detector.detect(bgr);
    out = bgr.clone();

    // 画轮廓 + 中心十字
    for (const auto & l : lights) {
      cv::rectangle(out, l.box, cv::Scalar(0, 255, 255), 2);
      cv::drawMarker(out, l.center_point, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 20, 2);
    }

    // 顶部 HUD：黑底 + 每个目标一行
    int hud_h = 30 + static_cast<int>(lights.size()) * 26 + 10;
    cv::rectangle(out, {8, 8}, {460, 8 + hud_h}, {0, 0, 0}, -1);
    cv::addWeighted(out, 0.55, bgr, 0.45, 0, out);
    char buf[160];
    snprintf(buf, sizeof(buf), "targets: %zu", lights.size());
    cv::putText(out, buf, {16, 36}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
    int y = 62;
    for (const auto & l : lights) {
      snprintf(buf, sizeof(buf), "  area=%7.1f px^2  center=(%5.1f,%5.1f)", l.area,
        l.center_point.x, l.center_point.y);
      cv::putText(out, buf, {16, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 0), 2);
      y += 26;
    }
  }
};

}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path = "configs/test.yaml";
  std::string role_a, role_b;
  if (argc >= 2) config_path = argv[1];
  if (argc >= 4) {
    role_a = argv[2];
    role_b = argv[3];
  }

  // 双机模式：两个 role 都给了；否则单机
  bool dual_camera = !role_a.empty() && !role_b.empty();

  std::vector<Params> plist;
  if (dual_camera) {
    plist.push_back(load_params(config_path, role_a));
    plist.push_back(load_params(config_path, role_b));
  } else {
    plist.push_back(load_params(config_path, ""));
  }

  // 打开相机（每台一个 handle）
  std::vector<void *> handles(plist.size(), nullptr);
  for (size_t i = 0; i < plist.size(); ++i) {
    handles[i] = open_camera(plist[i]);
    if (handles[i] == nullptr) {
      // 清理已开的
      for (size_t j = 0; j < i; ++j) {
        MV_CC_StopGrabbing(handles[j]);
        MV_CC_CloseDevice(handles[j]);
        MV_CC_DestroyHandle(handles[j]);
      }
      return 1;
    }
  }

  auto cleanup = [&] {
    for (auto h : handles) {
      if (h) {
        MV_CC_StopGrabbing(h);
        MV_CC_CloseDevice(h);
        MV_CC_DestroyHandle(h);
      }
    }
    cv::destroyAllWindows();
  };

  // 每台相机一个 CalibView + 一个 DetectView
  std::vector<CalibView> calib_views(plist.size());
  std::vector<std::unique_ptr<DetectView>> detect_views(plist.size());
  for (size_t i = 0; i < plist.size(); ++i) {
    calib_views[i].save_dir =
      "/home/syk/图片/" + (plist[i].serial.empty() ? "unknown" : plist[i].serial);
    std::error_code ec;
    std::filesystem::create_directories(calib_views[i].save_dir, ec);
    detect_views[i] = std::make_unique<DetectView>(config_path);
  }

  // 每相机两套参数：calib 视图用 params_calib，detect 视图用 params_detect。
  // 取对应视图帧前先切相机硬件寄存器（毫秒级，对帧率影响可忽略）。
  struct ViewParams {
    double exposure_ms;
    double gain;
  };
  std::vector<ViewParams> params_calib(plist.size()), params_detect(plist.size());
  for (size_t i = 0; i < plist.size(); ++i) {
    params_calib[i] = {plist[i].exposure_ms, plist[i].gain};
    params_detect[i] = {plist[i].exposure_ms, plist[i].gain};
  }

  auto apply_params = [&](size_t idx, const ViewParams & p) {
    MV_CC_SetFloatValue(handles[idx], "ExposureTime", p.exposure_ms * 1e3);
    MV_CC_SetFloatValue(handles[idx], "Gain", p.gain);
  };

  // 当前键盘调整的目标相机（双机模式 Tab 切换）
  size_t tune_idx = 0;

  // 窗口布局：每相机两个窗口（calib / detect），双机时窗口名带 LEFT/RIGHT
  for (size_t i = 0; i < plist.size(); ++i) {
    std::string suffix = dual_camera ? "-" + plist[i].window_tag : "";
    cv::namedWindow("calib" + suffix, cv::WINDOW_AUTOSIZE);
    cv::namedWindow("detect" + suffix, cv::WINDOW_AUTOSIZE);
  }

  std::cout << "dual_view running.\n"
            << "  q/ESC quit | s toggle calib save | Tab switch camera (dual mode)\n"
            << "  1/2 calib exposure -/+ 0.5ms | 3/4 calib gain -/+ 0.5dB\n"
            << "  5/6 detect exposure -/+ 0.5ms | 7/8 detect gain -/+ 0.5dB\n";

  while (true) {
    bool any_fail = false;
    for (size_t i = 0; i < plist.size(); ++i) {
      // 先切 calib 参数取 calib 帧，再切 detect 参数取 detect 帧
      apply_params(i, params_calib[i]);
      cv::Mat frame_calib = grab_frame(handles[i]);
      apply_params(i, params_detect[i]);
      cv::Mat frame_detect = grab_frame(handles[i]);

      if (frame_calib.empty() || frame_detect.empty()) {
        std::cerr << "[" << plist[i].window_tag << "] grab failed\n";
        any_fail = true;
        break;
      }

      cv::Mat calib_img, detect_img;
      calib_views[i].process(frame_calib, calib_img, plist[i].serial);
      detect_views[i]->process(frame_detect, detect_img);

      // HUD 上叠加当前参数值 + 是否在被键盘调整
      char buf[128];
      std::string suffix = dual_camera ? "-" + plist[i].window_tag : "";
      bool tuning = dual_camera && tune_idx == i;

      snprintf(buf, sizeof(buf), "exp=%.1fms gain=%.1fdB %s",
        params_calib[i].exposure_ms, params_calib[i].gain, tuning ? "[TUNE]" : "");
      cv::putText(calib_img, buf, {16, 178}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
        tuning ? cv::Scalar(0, 255, 255) : cv::Scalar(180, 180, 180), 1);

      snprintf(buf, sizeof(buf), "exp=%.1fms gain=%.1fdB %s",
        params_detect[i].exposure_ms, params_detect[i].gain, tuning ? "[TUNE]" : "");
      cv::putText(detect_img, buf, {16, 30 + 26 * 4 + 20}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
        tuning ? cv::Scalar(0, 255, 255) : cv::Scalar(180, 180, 180), 1);

      cv::imshow("calib" + suffix, calib_img);
      cv::imshow("detect" + suffix, detect_img);
    }
    if (any_fail) break;

    int key = cv::waitKey(1) & 0xFF;
    if (key == 'q' || key == 27) break;
    if (key == 's') {
      bool new_state = !calib_views[0].save_enabled;
      for (auto & v : calib_views) v.save_enabled = new_state;
      std::cout << "[calib] save " << (new_state ? "ON" : "OFF") << "\n";
    }
    if (key == '\t' && dual_camera) {
      tune_idx = (tune_idx + 1) % plist.size();
      std::cout << "tuning camera " << plist[tune_idx].window_tag << "\n";
    }
    // calib 参数调整
    if (key == '1') params_calib[tune_idx].exposure_ms = std::max(0.1, params_calib[tune_idx].exposure_ms - 0.5);
    if (key == '2') params_calib[tune_idx].exposure_ms += 0.5;
    if (key == '3') params_calib[tune_idx].gain = std::max(0.0, params_calib[tune_idx].gain - 0.5);
    if (key == '4') params_calib[tune_idx].gain += 0.5;
    // detect 参数调整
    if (key == '5') params_detect[tune_idx].exposure_ms = std::max(0.1, params_detect[tune_idx].exposure_ms - 0.5);
    if (key == '6') params_detect[tune_idx].exposure_ms += 0.5;
    if (key == '7') params_detect[tune_idx].gain = std::max(0.0, params_detect[tune_idx].gain - 0.5);
    if (key == '8') params_detect[tune_idx].gain += 0.5;
    if (key == 'r') {
      std::cout << "[dual_view] r pressed (no rolling stats to reset)\n";
    }
  }

  cleanup();
  return 0;
}
