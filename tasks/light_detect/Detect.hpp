#ifndef TASKS__LIGHT_DETECT__DETECT_HPP_
#define TASKS__LIGHT_DETECT__DETECT_HPP_
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <vector>
#include <string>

class LightDetect {
public:
    struct Light {
        int id = -1;
        double score = 0.;
        double area = 0.;  // 轮廓面积（像素）
        cv::Rect2d box;
        cv::Point2d center_point;
    };

    explicit LightDetect(const std::string &config_path);
    ~LightDetect() = default;

    // 全分辨率检测（原始接口，calib_capture 等工具用）
    std::vector<Light> detect(cv::Mat &src);

    // 快速粗检：内部先缩到 coarse_width×coarse_height 做 HSV，再映射回原图坐标。
    std::vector<Light> detect_fast(cv::Mat &src, double &scale);

private:
    cv::Scalar hsv_lower_;
    cv::Scalar hsv_upper_;
    double min_area_;            // 最小轮廓面积 (px^2)
    double max_area_ratio_;      // 最大轮廓面积占整帧比例
    double min_circularity_;     // 最小圆度 4*pi*S/P^2，正圆为 1
    double min_aspect_ratio_;    // 外接矩形宽/高最小值
    double max_aspect_ratio_;    // 外接矩形宽/高最大值
    int coarse_width_ = 480;     // 粗检分辨率宽度（yaml 可配）
    int coarse_height_ = 360;    // 粗检分辨率高度（yaml 可配）
};
#endif  // TASKS__LIGHT_DETECT__DETECT_HPP_
