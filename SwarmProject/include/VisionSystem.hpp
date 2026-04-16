#pragma once

#include "Common.hpp"
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

class VisionSystem {
public:
    VisionSystem();
    ~VisionSystem();

    // Kamerayı başlatır ve 90 derece FOV kontrolü yapar(yns)
    bool initialize_camera(int camera_id);

    // QR koduCommon.hpp'deki struct'a parselar(yns)
    Teknofest::QRData scan_for_qr(cv::Mat frame);

    
    cv::Point3f detect_landing_pad(cv::Mat frame, std::string color);

    
    bool capture_frame(cv::Mat& frame);

private:
    cv::VideoCapture _cap;
    cv::QRCodeDetector _qr_detector;

    //common hppye eklenebilir mi (enes)
    const float KNOWN_PAD_DIAMETER = 0.5f; 
    const float FOCAL_LENGTH = 800.0f;     
};