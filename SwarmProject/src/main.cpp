#include <mavsdk/mavsdk.h>
#include <iostream>
#include <vector>
#include <map>
#include <thread>
#include <chrono>
#include <csignal>
#include <set>
#include <cmath>
#include <atomic>
#include <mutex>
#include <algorithm>
#include <opencv2/opencv.hpp>

#include "SwarmCommander.hpp"
#include "SwarmMember.hpp"
#include "VisionSystem.hpp"

using namespace mavsdk;
using namespace std::chrono;
using namespace std::chrono_literals;
using namespace Teknofest;

static const int   DRONE_COUNT = 3;
static const int   TEAM_ID     = 1;
static const float TAKEOFF_ALT = 4.0f;

static std::atomic<bool> g_stop{false};
void signal_handler(int) { g_stop = true; }

std::map<int, QRData> build_qr_map() {
    std::map<int, QRData> m;

    QRData q1;
    q1.qr_id            = 1;
    q1.team_id          = TEAM_ID;
    q1.next_qr_id       = 4;
    q1.position_ned     = {0, 30, 0};
    q1.formation_active = true;
    q1.new_formation    = FormationType::OKBASI;
    q1.formation_gap    = 6.0f;
    q1.altitude_active  = true;
    q1.new_altitude_m   = 3.0f;
    q1.wait_seconds     = 3.0f;
    m[1] = q1;

    QRData q4;
    q4.qr_id               = 4;
    q4.team_id             = TEAM_ID;
    q4.next_qr_id          = 2;
    q4.position_ned        = {30, 30, 0};
    q4.maneuver_active     = true;
    q4.maneuver_pitch_deg  = -15.0f;
    q4.maneuver_roll_deg   = 0.0f;
    m[4] = q4;

    QRData q2;
    q2.qr_id            = 2;
    q2.team_id          = TEAM_ID;
    q2.next_qr_id       = 3;
    q2.position_ned     = {30, 0, 0};
    q2.formation_active = true;
    q2.new_formation    = FormationType::CIZGI;
    q2.formation_gap    = 5.0f;
    m[2] = q2;

    QRData q3;
    q3.qr_id              = 3;
    q3.team_id            = TEAM_ID;
    q3.next_qr_id         = 5;
    q3.position_ned       = {-10, 20, 0};
    q3.separation_active  = true;
    q3.leave_drone_id     = 2;
    q3.landing_color      = "kirmizi";
    q3.separation_wait_s  = 5.0f;
    m[3] = q3;

    QRData q5;
    q5.qr_id            = 5;
    q5.team_id          = TEAM_ID;
    q5.next_qr_id       = 6;
    q5.position_ned     = {-20, 0, 0};
    q5.formation_active = true;
    q5.new_formation    = FormationType::V_TIPI;
    q5.formation_gap    = 5.0f;
    m[5] = q5;

    QRData q6;
    q6.qr_id           = 6;
    q6.team_id         = TEAM_ID;
    q6.next_qr_id      = 0;
    q6.position_ned    = {10, -15, 0};
    q6.altitude_active = true;
    q6.new_altitude_m  = 15.0f;
    m[6] = q6;

    return m;
}

std::vector<LandingZone> build_landing_zones() {
    return {
        {"kirmizi", {15, 10, 0}},
        {"mavi",    {20, -5, 0}}
    };
}
static double planar_dist_ned(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
    const double dx = a(0) - b(0);
    const double dy = a(1) - b(1);
    return std::sqrt(dx * dx + dy * dy);
}
bool wait_for_systems(Mavsdk& mavsdk, int count, int timeout_sec = 30) {
    auto t0 = steady_clock::now();
    while ((int)mavsdk.systems().size() < count) {
        if (duration_cast<seconds>(steady_clock::now() - t0).count() > timeout_sec) {
            std::cerr << "[Main] Timeout! Bulunan: " << mavsdk.systems().size()
                      << "/" << count << std::endl;
            return false;
        }
        std::this_thread::sleep_for(500ms);
    }
    return true;
}

static std::string phase_to_string(SwarmCommander::MissionPhase ph) {
    switch (ph) {
        case SwarmCommander::MissionPhase::TAKEOFF:           return "KALKIS";
        case SwarmCommander::MissionPhase::NAVIGATE_TO_QR:    return "MARKER NAV";
        case SwarmCommander::MissionPhase::AT_QR:             return "MARKER OKUMA";
        case SwarmCommander::MissionPhase::FORMATION_CHANGE:  return "FORMASYON";
        case SwarmCommander::MissionPhase::ALTITUDE_CHANGE:   return "IRTIFA";
        case SwarmCommander::MissionPhase::MANEUVER:          return "MANEVRA";
        case SwarmCommander::MissionPhase::DRONE_SEPARATION:  return "BIREY AYRILMA";
        case SwarmCommander::MissionPhase::RETURN_HOME:       return "EV DONUSU";
        case SwarmCommander::MissionPhase::LAND:              return "INIS";
        case SwarmCommander::MissionPhase::COMPLETE:          return "TAMAMLANDI";
        default:                                              return "BEKLIYOR";
    }
}

static cv::Scalar phase_color(SwarmCommander::MissionPhase ph) {
    switch (ph) {
        case SwarmCommander::MissionPhase::TAKEOFF:           return {0,220,255};
        case SwarmCommander::MissionPhase::NAVIGATE_TO_QR:    return {255,200,0};
        case SwarmCommander::MissionPhase::AT_QR:             return {0,255,0};
        case SwarmCommander::MissionPhase::FORMATION_CHANGE:  return {255,128,0};
        case SwarmCommander::MissionPhase::ALTITUDE_CHANGE:   return {0,200,255};
        case SwarmCommander::MissionPhase::MANEUVER:          return {255,80,80};
        case SwarmCommander::MissionPhase::DRONE_SEPARATION:  return {180,0,255};
        case SwarmCommander::MissionPhase::RETURN_HOME:       return {0,255,200};
        case SwarmCommander::MissionPhase::LAND:              return {100,100,255};
        case SwarmCommander::MissionPhase::COMPLETE:          return {0,255,0};
        default:                                              return {150,150,150};
    }
}

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);

    bool semi_auto = (argc > 1 && std::string(argv[1]) == "semi");
    std::cout << "[Main] Mod: " << (semi_auto ? "YARI OTONOM" : "TAM OTONOM") << std::endl;

    Mavsdk mav(Mavsdk::Configuration(mavsdk::ComponentType::GroundStation));

    std::vector<std::string> urls = {
        "udpin://0.0.0.0:14540",
        "udpin://0.0.0.0:14541",
        "udpin://0.0.0.0:14542",
    };

    for (auto& u : urls) {
        auto r = mav.add_any_connection(u);
        if (r != ConnectionResult::Success) {
            std::cerr << "[Main] Bağlantı hatası: " << u << std::endl;
            return -1;
        }
        std::cout << "[Main] Bağlandı: " << u << std::endl;
    }

    std::cout << "[Main] Sistemler bekleniyor..." << std::endl;
    if (!wait_for_systems(mav, DRONE_COUNT)) return -1;

    SwarmCommander commander;

    auto systems = mav.systems();
    std::sort(systems.begin(), systems.end(),
              [](const std::shared_ptr<System>& a, const std::shared_ptr<System>& b) {
                  return a->get_system_id() < b->get_system_id();
              });

    std::vector<std::shared_ptr<SwarmMember>> members;

    for (int i = 0; i < DRONE_COUNT; ++i) {
        auto sys = systems[i];
        for (int t = 0; t < 30 && !sys->has_autopilot(); ++t) {
            std::this_thread::sleep_for(500ms);
        }

        if (!sys->has_autopilot()) {
            std::cerr << "[Main] Drone " << i << " autopilot yok!\n";
            return -1;
        }

        auto member = std::make_shared<SwarmMember>(sys, i);
        members.push_back(member);
        commander.add_member(member);

        std::cout << "[Main] Drone " << i << " eklendi (sysid="
                << static_cast<int>(sys->get_system_id()) << ")\n";
    }

    auto qr_map = build_qr_map();
    commander.load_qr_map(qr_map);

    auto known_lzs = build_landing_zones();
    std::set<std::string> saved_lz_colors;

    // Tüm landing zone'ları baştan kaydet: rota boyunca kamera algılaması
    // gecikmeli olsa bile tick_separation() anında hazır olsun.
    for (const auto& lz : known_lzs) {
        commander.register_landing_zone(lz);
        saved_lz_colors.insert(lz.color);
        std::cerr << "[PAD] Baştan kayıt: color=" << lz.color
                  << " ned=(" << lz.position_ned(0)
                  << "," << lz.position_ned(1)
                  << "," << lz.position_ned(2) << ")\n";
    }

    VisionSystem vision;
    vision.subscribe_gz_topic("/drone0/camera");

    // Statik QR testi
    {
        cv::Mat test_img = cv::imread("/home/aylin/px4/Tools/simulation/gz/models/qr_marker_1/materials/textures/qr_1.png");
        if (test_img.empty()) {
            std::cerr << "[TEST] qr_1.png okunamadi\n";
        } else {
            Teknofest::QRData test_qr;
            bool ok = vision.scan_and_decode(test_img, TEAM_ID, test_qr);
            std::cerr << "[TEST] static qr decode ok=" << ok
                      << " qr_id=" << test_qr.qr_id
                      << " next=" << test_qr.next_qr_id << std::endl;
        }
    }

    std::mutex ui_mtx;
    std::string ui_last_qr_info;
    int ui_qr_timer = 0;

    std::atomic<bool> show_window{true};
    std::thread camera_thread([&]() {
        cv::namedWindow("IHA Kamera (Raw)", cv::WINDOW_NORMAL);
        cv::resizeWindow("IHA Kamera (Raw)", 640, 480);

        auto fps_t0 = std::chrono::steady_clock::now();
        int fps_cnt = 0;
        float fps_val = 0.f;

        while (show_window && !g_stop) {
            cv::Mat frame;
            if (!vision.capture_frame(frame) || frame.empty()) {
                cv::Mat blank(480, 640, CV_8UC3, cv::Scalar(30,30,30));
                cv::putText(blank, "Kamera bekleniyor...",
                            {160, 240}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                            cv::Scalar(180,180,180), 2);
                cv::putText(blank, "Topic: /drone0/camera",
                            {20, 280}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                            cv::Scalar(120,120,120), 1);
                cv::imshow("IHA Kamera (Raw)", blank);
                if (cv::waitKey(50) == 27) {
                    show_window = false;
                    break;
                }
                continue;
            }

            ++fps_cnt;
            auto now_t = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(now_t - fps_t0).count();
            if (dt > 1.f) {
                fps_val = fps_cnt / dt;
                fps_cnt = 0;
                fps_t0 = now_t;
            }

            cv::rectangle(frame, {0,0}, {frame.cols, 30}, cv::Scalar(20,20,20), -1);
            cv::putText(frame, "FPS " + std::to_string((int)fps_val),
                        {5, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(200,255,100), 1);

            const auto ph = commander.get_phase();
            const std::string phase_str = phase_to_string(ph);
            int baseline = 0;
            auto ts = cv::getTextSize(phase_str, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
            cv::putText(frame, phase_str,
                        {frame.cols - ts.width - 8, 20},
                        cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        phase_color(ph), 1);

            {
                std::lock_guard<std::mutex> lk(ui_mtx);
                if (!ui_last_qr_info.empty() && ui_qr_timer > 0) {
                    --ui_qr_timer;
                    cv::rectangle(frame, {0, frame.rows - 30}, {frame.cols, frame.rows},
                                  cv::Scalar(20,20,20), -1);
                    cv::putText(frame, ui_last_qr_info,
                                {5, frame.rows - 10},
                                cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(180,255,180), 1);
                }
            }

            cv::imshow("IHA Kamera (Raw)", frame);
            if (cv::waitKey(1) == 27) {
                show_window = false;
                break;
            }

            std::this_thread::sleep_for(15ms);
        }

        cv::destroyAllWindows();
    });

    commander.start_mission(1, TEAM_ID, TAKEOFF_ALT);
    std::cout << "[Main] Görev döngüsü aktif (Ctrl+C ile durdur)\n";

    auto last_marker_try = std::chrono::steady_clock::now();

    while (!g_stop && !commander.is_mission_complete()) {
        auto t0 = steady_clock::now();

        if (commander.get_phase() == SwarmCommander::MissionPhase::AT_QR) {
            auto now = std::chrono::steady_clock::now();
            if (now - last_marker_try >= 120ms) {
                cv::Mat frame;
                if (vision.capture_frame(frame) && !frame.empty()) {
                    cv::imwrite("/tmp/qr_full_latest.png", frame);

                    std::vector<cv::Rect> rois;
                    rois.emplace_back(0, 0, frame.cols, frame.rows);

                    int x = frame.cols / 5;
                    int y = frame.rows / 6;
                    int w = frame.cols * 3 / 5;
                    int h = frame.rows * 3 / 5;
                    rois.emplace_back(x, y, w, h);

                    bool detected = false;

                    for (size_t i = 0; i < rois.size(); ++i) {
                        cv::Rect r = rois[i] & cv::Rect(0, 0, frame.cols, frame.rows);
                        if (r.width < 20 || r.height < 20) continue;

                        // scan_and_decode() icinde cok-kandidat upscale zaten yapiliyor
                        cv::Mat roi = frame(r).clone();

                        if (i == 1) {
                            cv::imwrite("/tmp/qr_roi_latest.png", roi);
                        }

                        Teknofest::QRData qr_data;
                        if (vision.scan_and_decode(roi, TEAM_ID, qr_data)) {
                            auto it = qr_map.find(qr_data.qr_id);
                            if (it == qr_map.end()) {
                                std::cerr << "[MAIN] Bilinmeyen QR id=" << qr_data.qr_id << "\n";
                                continue;
                            }

                            Teknofest::QRData resolved = it->second;

                            // Ayrilma gorevi varsa ve renkli alan henuz kaydedilmediyse,
                            // sim icin fallback olarak known_lzs'den register et.
                            if (resolved.separation_active && !resolved.landing_color.empty()) {
                                if (!saved_lz_colors.count(resolved.landing_color)) {
                                    for (const auto& lz : known_lzs) {
                                        if (lz.color == resolved.landing_color) {
                                            commander.register_landing_zone(lz);
                                            saved_lz_colors.insert(lz.color);

                                            std::cerr << "[PAD] Fallback register color=" << lz.color
                                                    << " ned=(" << lz.position_ned(0)
                                                    << "," << lz.position_ned(1)
                                                    << "," << lz.position_ned(2)
                                                    << ")\n";
                                            break;
                                        }
                                    }
                                }
                            }

                            {
                                std::lock_guard<std::mutex> lk(ui_mtx);
                                ui_last_qr_info =
                                    "QR ID: " + std::to_string(resolved.qr_id) +
                                    "  NEXT: " + std::to_string(resolved.next_qr_id);
                                ui_qr_timer = 120;
                            }

                            std::cerr << "[MAIN] QR decode OK qr_id=" << resolved.qr_id
                                    << " next=" << resolved.next_qr_id << "\n";

                            commander.on_qr_detected(resolved);
                            detected = true;
                            break;
                        }
                    }

                    if (!detected) {
                        std::cerr << "[MAIN] QR decode FAIL\n";
                    }
                }
                last_marker_try = now;
            }
        }

        if (semi_auto) {
            static int tick_cnt = 0;
            ++tick_cnt;
            if (tick_cnt == 100) commander.joystick_move(0.5f, 0, 0, 0);
            if (tick_cnt == 160) commander.joystick_set_formation(FormationType::CIZGI);
            if (tick_cnt == 220) commander.joystick_move(0, 0.5f, 0, 0);
            if (tick_cnt == 280) commander.joystick_move(0, 0, 0, 15.0f);
        }
        if (!members.empty() && members[0]) {
            Eigen::Vector3d drone0_pos = members[0]->get_position_ned();

            for (const auto& lz : known_lzs) {
                if (saved_lz_colors.count(lz.color)) {
                    continue;
                }

                double d = planar_dist_ned(drone0_pos, lz.position_ned);

                // Sim shortcut: drone0 bu pad'e yeterince yaklaşınca "kaydedildi" say
                if (d < 12.0) {
                    commander.register_landing_zone(lz);
                    saved_lz_colors.insert(lz.color);

                    std::cerr << "[PAD] Kaydedildi color=" << lz.color
                            << " ned=(" << lz.position_ned(0)
                            << "," << lz.position_ned(1)
                            << "," << lz.position_ned(2)
                            << ") by drone0\n";
                }
            }
        }
        commander.tick();

        auto elapsed = duration_cast<milliseconds>(steady_clock::now() - t0);
        if (elapsed < 50ms) {
            std::this_thread::sleep_for(50ms - elapsed);
        }
    }

    show_window = false;
    if (camera_thread.joinable()) camera_thread.join();

    std::cout << "[Main] "
              << (commander.is_mission_complete() ? "Görev tamamlandı." : "Durduruldu.")
              << std::endl;

    return 0;
}