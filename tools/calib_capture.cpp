// 标定图采集工具（轻量版）：单线程直调海康 SDK，无守护线程/重连。
// 实时显示 Laplacian 方差 + 灰度均值 + 角点检测，PASS 时按 s 保存。
// 退出路径：q/窗口关闭/取帧失败 -> 立即 StopGrabbing+CloseDevice，进程直接退出。
#include <opencv2/opencv.hpp>
#include "MvCameraControl.h"
#include "tools/yaml.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace {

std::string device_string(const unsigned char * value, std::size_t size)
{
  std::size_t length = 0;
  while (length < size && value[length] != '\0') ++length;
  return std::string(reinterpret_cast<const char *>(value), length);
}

}  // namespace

int main(int argc, char ** argv)
{
  std::string config_path = "configs/test.yaml";
  if (argc > 1) config_path = argv[1];
  // 第二参数可选：left/right，按角色读分级 serial_number；
  // 否则读顶层 serial_number；都没有则不指定、抓第一台匹配 vid:pid 的。
  std::string role;
  if (argc > 2) role = argv[2];

  auto yaml = tools::load(config_path);
  double exposure_ms = tools::read<double>(yaml, "exposure_ms");
  double gain = tools::read<double>(yaml, "gain");
  std::string vid_pid = tools::read<std::string>(yaml, "vid_pid");
  int width = yaml["width"] ? yaml["width"].as<int>() : -1;
  int height = yaml["height"] ? yaml["height"].as<int>() : -1;
  std::string serial;
  if (!role.empty()) {
    std::string key = role + "_camera";
    if (yaml[key] && yaml[key]["serial_number"]) {
      serial = yaml[key]["serial_number"].as<std::string>();
    } else {
      std::cerr << "no serial_number under " << key << "\n";
      return 1;
    }
  } else if (yaml["serial_number"]) {
    serial = yaml["serial_number"].as<std::string>();
  }

  // vid:pid 解析
  unsigned short vid = 0, pid = 0;
  auto colon = vid_pid.find(':');
  if (colon != std::string::npos) {
    vid = std::stoi(vid_pid.substr(0, colon), nullptr, 16);
    pid = std::stoi(vid_pid.substr(colon + 1), nullptr, 16);
  }

  // 枚举设备
  MV_CC_DEVICE_INFO_LIST device_list{};
  if (MV_CC_EnumDevices(MV_USB_DEVICE, &device_list) != MV_OK || device_list.nDeviceNum == 0) {
    std::cerr << "no camera found\n";
    return 1;
  }

  // 按条件筛选候选相机（指定 serial 则只匹配它，否则匹配所有 vid:pid 相机）
  std::vector<MV_CC_DEVICE_INFO *> candidates;
  for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
    auto * d = device_list.pDeviceInfo[i];
    if (d == nullptr || d->nTLayerType != MV_USB_DEVICE) continue;
    const auto & usb = d->SpecialInfo.stUsb3VInfo;
    if (vid != 0 && (usb.idVendor != vid || usb.idProduct != pid)) continue;
    std::string s = device_string(usb.chSerialNumber, sizeof(usb.chSerialNumber));
    if (!serial.empty() && s != serial) continue;
    candidates.push_back(d);
  }
  if (candidates.empty()) {
    std::cerr << "no matching camera (wanted serial=" << (serial.empty() ? "<any>" : serial)
              << ")\n";
    std::cerr << "USB bus cameras:\n";
    for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
      auto * d = device_list.pDeviceInfo[i];
      if (d == nullptr || d->nTLayerType != MV_USB_DEVICE) continue;
      const auto & usb = d->SpecialInfo.stUsb3VInfo;
      std::string s = device_string(usb.chSerialNumber, sizeof(usb.chSerialNumber));
      std::cerr << "  - " << s << "  vid:pid=" << std::hex << usb.idVendor << ":"
                << usb.idProduct << std::dec << "\n";
    }
    return 1;
  }

  // 依次尝试打开，用第一台成功的（跳过被占用/接触不良的）
  void * handle = nullptr;
  std::string opened_serial;
  for (auto * d : candidates) {
    const auto & usb = d->SpecialInfo.stUsb3VInfo;
    std::string s = device_string(usb.chSerialNumber, sizeof(usb.chSerialNumber));
    if (MV_CC_CreateHandle(&handle, d) == MV_OK && MV_CC_OpenDevice(handle) == MV_OK) {
      opened_serial = s;
      std::cout << "camera: serial=" << s << "\n";
      break;
    }
    if (handle) {
      MV_CC_DestroyHandle(handle);
      handle = nullptr;
    }
    std::cerr << "open camera failed (serial=" << s << "), try next...\n";
  }
  if (handle == nullptr) {
    std::cerr << "all candidate cameras failed to open (likely held by MVS or bad USB).\n";
    return 1;
  }

  auto set_float = [&](const char * name, double v) {
    if (MV_CC_SetFloatValue(handle, name, v) != MV_OK)
      std::cerr << "set " << name << "=" << v << " failed\n";
  };
  auto set_enum = [&](const char * name, unsigned int v) {
    MV_CC_SetEnumValue(handle, name, v);
  };

  set_enum("TriggerMode", MV_TRIGGER_MODE_OFF);
  set_enum("ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
  set_enum("GainAuto", MV_GAIN_MODE_OFF);
  set_float("ExposureTime", exposure_ms * 1e3);
  set_float("Gain", gain);
  if (width > 0 && height > 0) {
    MV_CC_SetIntValue(handle, "Width", width);
    MV_CC_SetIntValue(handle, "Height", height);
  }

  if (MV_CC_StartGrabbing(handle) != MV_OK) {
    std::cerr << "start grabbing failed\n";
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    return 1;
  }

  // 退出时立即释放相机（进程随 main 返回直接死掉，无后台线程残留）
  auto cleanup = [&] {
    MV_CC_StopGrabbing(handle);
    MV_CC_CloseDevice(handle);
    MV_CC_DestroyHandle(handle);
    cv::destroyAllWindows();
  };

  // 自动保存：PASS 帧存到 save_dir/<实际序列号>/（左右相机分开，避免标定图混淆），冷却 save_interval 秒
  const std::string save_dir =
    "/home/syk/图片/" + (opened_serial.empty() ? "unknown" : opened_serial);
  const double save_interval = 3.0;
  std::error_code ec;
  std::filesystem::create_directories(save_dir, ec);
  if (ec) std::cerr << "mkdir " << save_dir << " failed: " << ec.message() << "\n";
  auto last_save_time = std::chrono::steady_clock::now() - std::chrono::seconds(10);
  std::string last_saved_name;
  int save_count = 0;

  std::cout << "thresholds: Laplacian>=50, mean 60-110\n";
  std::cout << "auto-save PASS frames to " << save_dir << " (3s cooldown), q: quit\n";

  cv::namedWindow("calib", cv::WINDOW_AUTOSIZE);

  while (true) {
    MV_FRAME_OUT raw{};
    if (MV_CC_GetImageBuffer(handle, &raw, 200) != MV_OK) {
      std::cerr << "grab failed, exit\n";
      break;
    }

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
    // FAST_CHECK：先快速判断棋盘是否存在，无棋盘时跳过完整搜索，避免卡顿
    bool found = cv::findChessboardCorners(gray, board, corners, cv::CALIB_CB_FAST_CHECK);

    bool all_ok = lap_ok && mean_ok && found;

    // PASS 时自动保存到 save_dir，3 秒冷却
    const auto now = std::chrono::steady_clock::now();
    double cooldown_left =
      save_interval - std::chrono::duration<double>(now - last_save_time).count();
    bool just_saved = false;
    if (all_ok && cooldown_left <= 0) {
      auto t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
      char fname[256];
      strftime(fname, sizeof(fname), "calib_%Y%m%d_%H%M%S.png", std::localtime(&t));
      std::string path = save_dir + "/" + fname;
      if (cv::imwrite(path, bgr)) {
        last_save_time = now;
        just_saved = true;
        last_saved_name = fname;
        ++save_count;
        std::cout << "[" << save_count << "] saved " << path
                  << "  Lap=" << laplacian << " Mean=" << mean_val << "\n";
      } else {
        std::cerr << "imwrite failed: " << path << "\n";
      }
    }

    cv::Mat view = bgr.clone();
    cv::rectangle(view, {8, 8}, {430, 150}, {0, 0, 0}, -1);
    cv::addWeighted(view, 0.55, bgr, 0.45, 0, view);

    auto color = [](bool ok) { return ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255); };
    char buf[128];
    snprintf(buf, sizeof(buf), "Lap: %.1f %s", laplacian, lap_ok ? "OK" : "LOW");
    cv::putText(view, buf, {16, 38}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(lap_ok), 2);
    snprintf(buf, sizeof(buf), "Mean: %.1f %s", mean_val,
      mean_ok ? "OK" : (mean_val < 60 ? "DARK" : "BRIGHT"));
    cv::putText(view, buf, {16, 66}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(mean_ok), 2);
    snprintf(buf, sizeof(buf), "Corners: %s", found ? "88/88" : "none");
    cv::putText(view, buf, {16, 94}, cv::FONT_HERSHEY_SIMPLEX, 0.7, color(found), 2);
    if (just_saved) {
      snprintf(buf, sizeof(buf), "SAVED %s (#%d)", last_saved_name.c_str(), save_count);
      cv::putText(view, buf, {16, 122}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
    } else if (all_ok && cooldown_left > 0) {
      snprintf(buf, sizeof(buf), "PASS  next save in %.1fs", cooldown_left);
      cv::putText(view, buf, {16, 122}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 255, 255}, 2);
    } else {
      snprintf(buf, sizeof(buf), "%s", all_ok ? "PASS  saving..." : "FAIL");
      cv::putText(view, buf, {16, 122}, cv::FONT_HERSHEY_SIMPLEX, 0.8, color(all_ok), 2);
    }
    snprintf(buf, sizeof(buf), "saved: %d", save_count);
    cv::putText(view, buf, {16, 148}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {200, 200, 200}, 1);
    if (found) cv::drawChessboardCorners(view, board, corners, true);

    cv::imshow("calib", view);

    int c = cv::waitKey(1);
    if (c == 'q' || c == 27) break;
  }

  cleanup();
  return 0;
}
