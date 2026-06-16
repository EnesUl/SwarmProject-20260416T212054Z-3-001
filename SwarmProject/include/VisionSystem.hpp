#pragma once

#include "Common.hpp"
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>
#include <mutex>
#include <atomic>
#include <functional>

#ifdef HAS_GZ_TRANSPORT
  #include <gz/msgs/image.pb.h>
#endif

class VisionSystem {
public:
    VisionSystem();
    ~VisionSystem();

    bool initialize_camera(int camera_id);
    bool subscribe_gz_topic(const std::string& topic_name);
    bool capture_frame(cv::Mat& frame);

    // QR kod JSON decode — quirc kulllanır
    bool scan_and_decode(cv::Mat frame, int team_id, Teknofest::QRData& out);
    Teknofest::QRData parse_qr_json(const std::string& json_str, int team_id);
    Teknofest::QRData scan_for_qr(cv::Mat frame);

    bool scan_and_decode_voted(cv::Mat frame, int team_id,
                               Teknofest::QRData& out, int votes_needed = 2);
    void reset_vote();


    bool get_last_qr_corners(cv::Point2f corners[4]) const;

    bool locate_qr_only(cv::Mat frame, cv::Point2f corners[4]);

    cv::Point3f detect_landing_pad(cv::Mat frame, std::string color);

    void on_gz_image_raw(const uint8_t* data, int width, int height, int channels);

#ifdef HAS_GZ_TRANSPORT
    void on_gz_image(const gz::msgs::Image& msg);
#endif

private:
    cv::VideoCapture _cap;
    cv::Mat _latest_frame;
    std::mutex _frame_mutex;
    std::atomic<bool> _gz_mode{false};
    std::atomic<bool> _running{true};

    const float KNOWN_PAD_DIAMETER = 0.5f;
    const float FOCAL_LENGTH = 800.0f;

    // Multi-frame voting durumu
    int _vote_last_id    = -1;
    int _vote_count      = 0;
    Teknofest::QRData _vote_data{};

    // Son okunan QR'ın köşeleri (görselleştirme için)
    cv::Point2f _last_qr_corners[4];
    bool        _last_qr_corners_valid = false;
    std::mutex  _qr_corner_mutex;
};