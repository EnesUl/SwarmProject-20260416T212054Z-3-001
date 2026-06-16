#include "VisionSystem.hpp"

#include <iostream>
#include <regex>
#include <algorithm>
#include <cstring>

#ifdef HAS_GZ_TRANSPORT
#include <gz/transport/Node.hh>
#endif

extern "C" {
#include "quirc.h"
}

using Teknofest::QRData;
using Teknofest::FormationType;

namespace {

static std::string trim(const std::string& s) {
    const char* ws = " \t\r\n";
    size_t b = s.find_first_not_of(ws);
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(ws);
    return s.substr(b, e - b + 1);
}

static bool is_digits_only(const std::string& s) {
    return !s.empty() &&
           std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

static std::string upper_copy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c){ return std::toupper(c); });
    return s;
}

static bool extract_int(const std::string& src, const std::string& key, int& out) {
    std::regex re("\"" + key + "\"\\s*:\\s*(-?\\d+)");
    std::smatch m;
    if (!std::regex_search(src, m, re)) return false;
    out = std::stoi(m[1].str());
    return true;
}

static bool extract_float(const std::string& src, const std::string& key, float& out) {
    std::regex re("\"" + key + "\"\\s*:\\s*(-?\\d+(?:\\.\\d+)?)");
    std::smatch m;
    if (!std::regex_search(src, m, re)) return false;
    out = std::stof(m[1].str());
    return true;
}

static bool extract_string(const std::string& src, const std::string& key, std::string& out) {
    std::regex re("\"" + key + "\"\\s*:\\s*\"([^\"]*)\"");
    std::smatch m;
    if (!std::regex_search(src, m, re)) return false;
    out = m[1].str();
    return true;
}

static bool extract_bool(const std::string& src, const std::string& key, bool& out) {
    std::regex re("\"" + key + "\"\\s*:\\s*(true|false)");
    std::smatch m;
    if (!std::regex_search(src, m, re)) return false;
    out = (m[1].str() == "true");
    return true;
}

static bool extract_object(const std::string& src, const std::string& key, std::string& out) {
    const std::string token = "\"" + key + "\"";
    size_t k = src.find(token);
    if (k == std::string::npos) return false;
    size_t colon = src.find(':', k + token.size());
    if (colon == std::string::npos) return false;
    size_t open = src.find('{', colon);
    if (open == std::string::npos) return false;
    int depth = 0;
    bool in_str = false, escape = false;
    for (size_t i = open; i < src.size(); ++i) {
        char c = src[i];
        if (escape) { escape = false; continue; }
        if (c == '\\') { escape = true; continue; }
        if (c == '"') { in_str = !in_str; continue; }
        if (in_str) continue;
        if (c == '{') depth++;
        else if (c == '}') { depth--; if (depth == 0) { out = src.substr(open, i - open + 1); return true; } }
    }
    return false;
}

static bool quirc_decode_from_gray(const cv::Mat& gray, std::string& out_payload,
                                   cv::Point2f* out_corners = nullptr) {
    if (gray.empty() || gray.type() != CV_8UC1) return false;

    struct quirc* qr = quirc_new();
    if (!qr) return false;

    if (quirc_resize(qr, gray.cols, gray.rows) < 0) {
        quirc_destroy(qr);
        return false;
    }

    int w = 0, h = 0;
    uint8_t* image = quirc_begin(qr, &w, &h);
    if (!image || w != gray.cols || h != gray.rows) {
        quirc_destroy(qr);
        return false;
    }

    std::memcpy(image, gray.data, static_cast<size_t>(w * h));
    quirc_end(qr);

    const int count = quirc_count(qr);
    for (int i = 0; i < count; ++i) {
        struct quirc_code code;
        struct quirc_data data;
        quirc_extract(qr, i, &code);
        if (quirc_decode(&code, &data) == QUIRC_SUCCESS && data.payload_len > 0) {
            out_payload.assign(reinterpret_cast<const char*>(data.payload), data.payload_len);
            out_payload = trim(out_payload);
            // quirc'ün bulduğu 4 köşeyi dışarı ver (görselleştirme için)
            if (out_corners) {
                for (int c = 0; c < 4; ++c) {
                    out_corners[c].x = static_cast<float>(code.corners[c].x);
                    out_corners[c].y = static_cast<float>(code.corners[c].y);
                }
            }
            quirc_destroy(qr);
            return !out_payload.empty();
        }
    }

    quirc_destroy(qr);
    return false;
}

} // namespace

VisionSystem::VisionSystem() {
    std::cout << "[VisionSystem] Initialized\n";
}

VisionSystem::~VisionSystem() {
    _running = false;
    if (_cap.isOpened()) _cap.release();
}

bool VisionSystem::initialize_camera(int camera_id) {
    _gz_mode = false;
    if (_cap.isOpened()) _cap.release();
    if (!_cap.open(camera_id)) {
        std::cerr << "[VisionSystem] Kamera acilamadi: " << camera_id << "\n";
        return false;
    }
    std::cout << "[VisionSystem] Kamera acildi: " << camera_id << "\n";
    return true;
}

bool VisionSystem::subscribe_gz_topic(const std::string& topic_name) {
#ifndef HAS_GZ_TRANSPORT
    std::cerr << "[VisionSystem] GZ transport aktif degil. topic=" << topic_name << "\n";
    return false;
#else
    static gz::transport::Node node;
    std::cout << "[VisionSystem] Subscribe thread basladi: " << topic_name << "\n";
    bool ok = node.Subscribe(topic_name, &VisionSystem::on_gz_image, this);
    if (ok) {
        _gz_mode = true;
        std::cout << "[VisionSystem] Subscribe OK: " << topic_name << "\n";
    } else {
        std::cerr << "[VisionSystem] Subscribe FAIL: " << topic_name << "\n";
    }
    return ok;
#endif
}

void VisionSystem::on_gz_image_raw(const uint8_t* data, int width, int height, int channels) {
    if (!data || width <= 0 || height <= 0) return;
    cv::Mat frame;
    if (channels == 3) {
        cv::Mat tmp(height, width, CV_8UC3, const_cast<uint8_t*>(data));
        frame = tmp.clone();
    } else if (channels == 1) {
        cv::Mat gray(height, width, CV_8UC1, const_cast<uint8_t*>(data));
        cv::cvtColor(gray, frame, cv::COLOR_GRAY2BGR);
    } else { return; }
    std::lock_guard<std::mutex> lk(_frame_mutex);
    _latest_frame = frame;
}

#ifdef HAS_GZ_TRANSPORT
void VisionSystem::on_gz_image(const gz::msgs::Image& msg) {
    try {
        int w = static_cast<int>(msg.width());
        int h = static_cast<int>(msg.height());
        if (w <= 0 || h <= 0 || msg.data().empty()) return;
        cv::Mat bgr;
        if (msg.pixel_format_type() == gz::msgs::PixelFormatType::RGB_INT8) {
            cv::Mat rgb(h, w, CV_8UC3, const_cast<char*>(msg.data().data()));
            cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
            bgr = bgr.clone();
        } else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::BGR_INT8) {
            cv::Mat tmp(h, w, CV_8UC3, const_cast<char*>(msg.data().data()));
            bgr = tmp.clone();
        } else if (msg.pixel_format_type() == gz::msgs::PixelFormatType::L_INT8) {
            cv::Mat gray(h, w, CV_8UC1, const_cast<char*>(msg.data().data()));
            cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
        } else {
            if (static_cast<int>(msg.data().size()) >= w * h * 3) {
                cv::Mat rgb(h, w, CV_8UC3, const_cast<char*>(msg.data().data()));
                cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
                bgr = bgr.clone();
            } else { return; }
        }
        std::lock_guard<std::mutex> lk(_frame_mutex);
        _latest_frame = bgr;
    } catch (const std::exception& e) {
        std::cerr << "[VisionSystem] on_gz_image hata: " << e.what() << "\n";
    }
}
#endif

bool VisionSystem::capture_frame(cv::Mat& frame) {
    if (_gz_mode) {
        std::lock_guard<std::mutex> lk(_frame_mutex);
        if (_latest_frame.empty()) return false;
        frame = _latest_frame.clone();
        return !frame.empty();
    }
    if (!_cap.isOpened()) return false;
    cv::Mat tmp;
    if (!_cap.read(tmp) || tmp.empty()) return false;
    std::lock_guard<std::mutex> lk(_frame_mutex);
    _latest_frame = tmp.clone();
    frame = _latest_frame.clone();
    return true;
}

QRData VisionSystem::parse_qr_json(const std::string& json_str, int team_id) {
    QRData out{};
    out.qr_id = -1;
    out.team_id = team_id;
    out.next_qr_id = -1;
    out.leave_drone_id = -1;

    std::string s = trim(json_str);
    if (s.empty()) return out;

    if (is_digits_only(s)) {
        std::cout << "[VisionSystem] Decode oldu ama gorev JSON degil: " << s << "\n";
        return out;
    }

    if (!extract_int(s, "qr_id", out.qr_id))
        extract_int(s, "id", out.qr_id);
    if (out.qr_id <= 0) return out;

    if (!extract_int(s, "n", out.next_qr_id)) {
        std::string sonraki_obj;
        if (extract_object(s, "sonraki_qr", sonraki_obj))
            extract_int(sonraki_obj, "team_" + std::to_string(team_id), out.next_qr_id);
    }

    std::string tip;
    bool form_short = false;
    if (extract_string(s, "f", tip)) { form_short = true; }
    else {
        std::string formasyon_obj;
        if (extract_object(s, "formasyon", formasyon_obj)) {
            extract_bool(formasyon_obj, "aktif", out.formation_active);
            extract_string(formasyon_obj, "tip", tip);
            if (!extract_float(formasyon_obj, "aralik", out.formation_gap))
                extract_float(formasyon_obj, "mesafe", out.formation_gap);
        }
    }
    if (!tip.empty()) {
        out.formation_active = true;
        tip = upper_copy(tip);
        if      (tip == "OKBASI")            out.new_formation = FormationType::OKBASI;
        else if (tip == "CIZGI")             out.new_formation = FormationType::CIZGI;
        else if (tip == "V" || tip == "V_TIPI") out.new_formation = FormationType::V_TIPI;
    } else if (form_short) { out.formation_active = true; }

    if (out.formation_gap <= 0.0f)
        extract_float(s, "g", out.formation_gap);

    // Altitude
    if (!extract_float(s, "alt", out.new_altitude_m)) {
        std::string irtifa_obj;
        if (extract_object(s, "irtifa_degisim", irtifa_obj)) {
            extract_bool(irtifa_obj, "aktif", out.altitude_active);
            extract_float(irtifa_obj, "deger", out.new_altitude_m);
        }
    } else { out.altitude_active = true; }

    if (!extract_float(s, "w", out.wait_seconds))
        extract_float(s, "bekleme_suresi_s", out.wait_seconds);

    bool p_ok = extract_float(s, "p", out.maneuver_pitch_deg);
    bool r_ok = extract_float(s, "r", out.maneuver_roll_deg);
    if (p_ok || r_ok) { out.maneuver_active = true; }
    else {
        std::string manevra_obj;
        if (extract_object(s, "manevra_pitch_roll", manevra_obj)) {
            extract_bool(manevra_obj, "aktif", out.maneuver_active);
            std::string ps, rs;
            if (extract_string(manevra_obj, "pitch_deg", ps)) out.maneuver_pitch_deg = std::stof(ps);
            else extract_float(manevra_obj, "pitch_deg", out.maneuver_pitch_deg);
            if (extract_string(manevra_obj, "roll_deg", rs)) out.maneuver_roll_deg = std::stof(rs);
            else extract_float(manevra_obj, "roll_deg", out.maneuver_roll_deg);
        }
    }

    int sep_short = 0;
    if (extract_int(s, "sep", sep_short)) {
        out.separation_active = (sep_short != 0);
        extract_int(s, "d", out.leave_drone_id);
        extract_string(s, "c", out.landing_color);
    } else {
        std::string ayrilma_obj;
        if (extract_object(s, "suruden_ayrilma", ayrilma_obj)) {
            extract_bool(ayrilma_obj, "aktif", out.separation_active);
            extract_int(ayrilma_obj, "ayrilacak_drone_id", out.leave_drone_id);
            if (!extract_string(ayrilma_obj, "hedef_renk", out.landing_color))
                extract_string(ayrilma_obj, "renk", out.landing_color);
            extract_float(ayrilma_obj, "bekleme_suresi_s", out.separation_wait_s);
        }
    }

    return out;
}

bool VisionSystem::scan_and_decode(cv::Mat frame, int team_id, QRData& out) {
    if (frame.empty()) return false;

    cv::Mat gray;
    if (frame.channels() == 3)
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    else
        gray = frame.clone();

    std::vector<cv::Mat> candidates;
    candidates.push_back(gray);

    cv::Mat up2;
    cv::resize(gray, up2, cv::Size(), 2.0, 2.0, cv::INTER_LINEAR);
    candidates.push_back(up2);

    cv::Mat up4;
    cv::resize(gray, up4, cv::Size(), 4.0, 4.0, cv::INTER_LINEAR);
    candidates.push_back(up4);

    cv::Mat bin_otsu;
    cv::threshold(up4, bin_otsu, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    candidates.push_back(bin_otsu);

    cv::Mat bin_adapt;
    cv::adaptiveThreshold(up4, bin_adapt, 255,
                          cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                          cv::THRESH_BINARY, 31, 5);
    candidates.push_back(bin_adapt);

    cv::Mat sharp;
    cv::Mat kernel = (cv::Mat_<float>(3,3) <<
         0, -1,  0,
        -1,  5, -1,
         0, -1,  0);
    cv::filter2D(up4, sharp, up4.depth(), kernel);
    cv::threshold(sharp, sharp, 0, 255, cv::THRESH_BINARY | cv::THRESH_OTSU);
    candidates.push_back(sharp);

    // Her candidate'in orijinal frame'e göre ölçek faktörü
    // (köşeleri geri çevirmek için): gray=1, up2=2, up4 ve türevleri=4
    const float cand_scale[] = {1.0f, 2.0f, 4.0f, 4.0f, 4.0f, 4.0f};

    std::string raw;
    for (size_t ci = 0; ci < candidates.size(); ++ci) {
        const auto& cand = candidates[ci];
        if (cand.empty() || cand.type() != CV_8UC1) continue;

        cv::Point2f corners[4];
        if (quirc_decode_from_gray(cand, raw, corners) && !raw.empty()) {
            std::cout << "[VisionSystem] QR decode OK (candidate=" << ci << "): " << raw << "\n";
            out = parse_qr_json(raw, team_id);
            std::cout << "[VisionSystem] Parse: qr_id=" << out.qr_id
                      << " next=" << out.next_qr_id << "\n";
            // Köşeleri orijinal frame ölçeğine çevirip sakla (görselleştirme)
            float s = (ci < 6) ? cand_scale[ci] : 1.0f;
            {
                std::lock_guard<std::mutex> lk(_qr_corner_mutex);
                for (int c = 0; c < 4; ++c) {
                    _last_qr_corners[c].x = corners[c].x / s;
                    _last_qr_corners[c].y = corners[c].y / s;
                }
                _last_qr_corners_valid = true;
            }
            return out.qr_id > 0 && out.next_qr_id >= 0;
        }
    }

    return false;
}

bool VisionSystem::get_last_qr_corners(cv::Point2f corners[4]) const {
    std::lock_guard<std::mutex> lk(const_cast<std::mutex&>(_qr_corner_mutex));
    if (!_last_qr_corners_valid) return false;
    for (int c = 0; c < 4; ++c) corners[c] = _last_qr_corners[c];
    return true;
}

bool VisionSystem::locate_qr_only(cv::Mat frame, cv::Point2f corners[4]) {
    if (frame.empty()) return false;
    cv::Mat gray;
    if (frame.channels() == 3) cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    else gray = frame;

    // Aynı candidate'ler (decode ile uyumlu): ham, 4x, 4x+adaptive
    struct Cand { cv::Mat img; float scale; };
    std::vector<Cand> cands;
    cands.push_back({gray, 1.0f});

    cv::Mat up4;
    cv::resize(gray, up4, cv::Size(), 4.0, 4.0, cv::INTER_LINEAR);
    cands.push_back({up4, 4.0f});

    cv::Mat adapt;
    cv::adaptiveThreshold(up4, adapt, 255, cv::ADAPTIVE_THRESH_GAUSSIAN_C,
                          cv::THRESH_BINARY, 31, 5);
    cands.push_back({adapt, 4.0f});

    for (auto& cd : cands) {
        const cv::Mat& g = cd.img;
        struct quirc* qr = quirc_new();
        if (!qr) continue;
        if (quirc_resize(qr, g.cols, g.rows) < 0) { quirc_destroy(qr); continue; }
        int w = 0, h = 0;
        uint8_t* image = quirc_begin(qr, &w, &h);
        if (!image || w != g.cols || h != g.rows) { quirc_destroy(qr); continue; }
        cv::Mat cont = g.isContinuous() ? g : g.clone();
        std::memcpy(image, cont.data, static_cast<size_t>(w * h));
        quirc_end(qr);

        if (quirc_count(qr) > 0) {
            struct quirc_code code;
            quirc_extract(qr, 0, &code);   // sadece konum — decode YOK
            for (int c = 0; c < 4; ++c) {
                corners[c].x = static_cast<float>(code.corners[c].x) / cd.scale;
                corners[c].y = static_cast<float>(code.corners[c].y) / cd.scale;
            }
            quirc_destroy(qr);
            return true;
        }
        quirc_destroy(qr);
    }
    return false;
}

QRData VisionSystem::scan_for_qr(cv::Mat frame) {
    QRData out{};
    out.qr_id = -1;
    scan_and_decode(frame, 1, out);
    return out;
}

void VisionSystem::reset_vote() {
    _vote_last_id = -1;
    _vote_count   = 0;
}

bool VisionSystem::scan_and_decode_voted(cv::Mat frame, int team_id,
                                         QRData& out, int votes_needed) {
    QRData tmp{};
    if (!scan_and_decode(frame, team_id, tmp)) {
        return false; 
    }

    if (tmp.qr_id == _vote_last_id) {
        _vote_count++;
    } else {
        _vote_last_id = tmp.qr_id;
        _vote_count   = 1;
        _vote_data    = tmp;
    }

    if (_vote_count >= votes_needed) {
        out = _vote_data;
        std::cout << "[VisionSystem] QR teyit edildi (" << _vote_count
                  << " kare): id=" << out.qr_id << "\n";
        return true;
    }

    std::cout << "[VisionSystem] QR aday id=" << tmp.qr_id
              << " oy=" << _vote_count << "/" << votes_needed << "\n";
    return false;
}

cv::Point3f VisionSystem::detect_landing_pad(cv::Mat frame, std::string color) {
    if (frame.empty()) return {-1.f, -1.f, -1.f};

    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask;
    std::string c = color;
    std::transform(c.begin(), c.end(), c.begin(), [](unsigned char ch){ return std::tolower(ch); });

    if (c == "kirmizi" || c == "red") {
        cv::Mat m1, m2;
        cv::inRange(hsv, cv::Scalar(0, 100, 80),   cv::Scalar(10, 255, 255), m1);
        cv::inRange(hsv, cv::Scalar(170, 100, 80), cv::Scalar(180, 255, 255), m2);
        mask = m1 | m2;
    } else if (c == "mavi" || c == "blue") {
        cv::inRange(hsv, cv::Scalar(100, 100, 80), cv::Scalar(130, 255, 255), mask);
    } else { return {-1.f, -1.f, -1.f}; }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty()) return {-1.f, -1.f, -1.f};

    auto best = std::max_element(contours.begin(), contours.end(),
        [](const auto& a, const auto& b){ return cv::contourArea(a) < cv::contourArea(b); });

    cv::Moments mu = cv::moments(*best);
    if (mu.m00 == 0) return {-1.f, -1.f, -1.f};
    return { float(mu.m10 / mu.m00), float(mu.m01 / mu.m00), 0.f };
}