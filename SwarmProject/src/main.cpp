#include <mavsdk/mavsdk.h>
#include <iostream>
#include <vector>
#include <map>
#include <thread>
#include <chrono>
#include <csignal>
#include <gz/transport/Node.hh>
#include <gz/msgs/image.pb.h>
#include "SwarmCommander.hpp"
#include "SwarmMember.hpp"
#include "VisionSystem.hpp"

using namespace mavsdk;
using namespace std::chrono;
using namespace std::chrono_literals;
using namespace Teknofest;

static const int   DRONE_COUNT   = 3;
static const int   TEAM_ID       = 1;
static const float TAKEOFF_ALT   = 15.0f;   
static const float FORMATION_GAP = 5.0f;    

static std::atomic<bool> g_stop{false};
void signal_handler(int) { g_stop = true; }

std::map<int, QRData> build_qr_map() {
    std::map<int, QRData> m;

    QRData q1;
    q1.qr_id           = 1;
    q1.team_id         = TEAM_ID;
    q1.next_qr_id      = 4;             // team_1'e göre sonraki QR
    q1.position_ned    = {30, 0, 0};    // 30m kuzey
    q1.formation_active  = true;
    q1.new_formation   = FormationType::OKBASI;
    q1.formation_gap   = 6.0f;
    q1.altitude_active = true;
    q1.new_altitude_m  = 20.0f;
    q1.wait_seconds    = 3.0f;
    m[1] = q1;

    QRData q4;
    q4.qr_id           = 4;
    q4.team_id         = TEAM_ID;
    q4.next_qr_id      = 2;
    q4.position_ned    = {30, 30, 0};
    q4.maneuver_active = true;
    q4.maneuver_pitch_deg = -15.0f;
    q4.maneuver_roll_deg  = 0.0f;
    m[4] = q4;

    QRData q2;
    q2.qr_id           = 2;
    q2.team_id         = TEAM_ID;
    q2.next_qr_id      = 3;
    q2.position_ned    = {0, 30, 0};
    q2.formation_active  = true;
    q2.new_formation   = FormationType::CIZGI;
    q2.formation_gap   = 5.0f;
    m[2] = q2;

    QRData q3;
    q3.qr_id           = 3;
    q3.team_id         = TEAM_ID;
    q3.next_qr_id      = 5;
    q3.position_ned    = {-10, 20, 0};
    q3.separation_active   = true;
    q3.leave_drone_id  = 2;              // drone 2 ayrılır
    q3.landing_color   = "kirmizi";
    q3.separation_wait_s = 5.0f;
    m[3] = q3;

    QRData q5;
    q5.qr_id           = 5;
    q5.team_id         = TEAM_ID;
    q5.next_qr_id      = 6;
    q5.position_ned    = {-20, 0, 0};
    q5.formation_active  = true;
    q5.new_formation   = FormationType::V_TIPI;
    q5.formation_gap   = 5.0f;
    m[5] = q5;

    QRData q6;
    q6.qr_id           = 6;
    q6.team_id         = TEAM_ID;
    q6.next_qr_id      = 0;            // 0 → RETURN_HOME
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

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);

    bool semi_auto = (argc > 1 && std::string(argv[1]) == "semi");
    std::cout << "[Main] Mod: " << (semi_auto ? "YARI OTONOM" : "TAM OTONOM") << std::endl;

    Mavsdk mav(Mavsdk::Configuration(mavsdk::ComponentType::GroundStation));

    std::vector<std::string> urls = {
        "udp://:14540",   // drone 0  (px4 -i 1)
        "udp://:14541",   // drone 1  (px4 -i 2)
        "udp://:14542",   // drone 2  (px4 -i 3)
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
    for (int i = 0; i < DRONE_COUNT; ++i) {
        auto sys = systems[i];
        for (int t = 0; t < 30 && !sys->has_autopilot(); ++t)
            std::this_thread::sleep_for(500ms);
        if (!sys->has_autopilot()) {
            std::cerr << "[Main] Drone " << i << " autopilot yok!\n";
            return -1;
        }
        commander.add_member(std::make_shared<SwarmMember>(sys, i));
        std::cout << "[Main] Drone " << i << " eklendi (sysid="
                  << sys->get_system_id() << ")\n";
    }

    auto qr_map = build_qr_map();
    commander.load_qr_map(qr_map);

    for (auto& lz : build_landing_zones())
        commander.register_landing_zone(lz);

    VisionSystem vision;
    std::string cam_topic = "/world/default/model/x500_mono_cam_0/link/camera_link/sensor/imager/image";
    vision.subscribe_gz_topic(cam_topic);
    
    std::atomic<bool> show_window{true};
    std::thread camera_thread([&]() {
        cv::namedWindow("IHA Kamera (Raw)", cv::WINDOW_NORMAL);
        cv::resizeWindow("IHA Kamera (Raw)", 640, 480);

        // FPS sayacı
        auto fps_t0 = std::chrono::steady_clock::now();
        int fps_cnt = 0;
        float fps_val = 0.f;

        static std::string last_qr_raw = "";
        static int qr_display_timer = 0;

        while (show_window && !g_stop) {
            cv::Mat frame;
            if (!vision.capture_frame(frame) || frame.empty()) {
                cv::Mat blank(480, 640, CV_8UC3, cv::Scalar(30,30,30));
                cv::putText(blank, "Kamera bekleniyor...",
                            {160, 240}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                            cv::Scalar(180,180,180), 2);
                cv::putText(blank, "Topic: /world/default/model/x500_mono_cam_0/...",
                            {20, 280}, cv::FONT_HERSHEY_SIMPLEX, 0.45,
                            cv::Scalar(120,120,120), 1);
                cv::imshow("IHA Kamera (Raw)", blank);
                if (cv::waitKey(100) == 27) { show_window = false; break; }
                continue;
            }

            ++fps_cnt;
            auto now_t = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(now_t - fps_t0).count();
            if (dt > 1.f) { fps_val = fps_cnt / dt; fps_cnt = 0; fps_t0 = now_t; }

            cv::rectangle(frame, {0,0}, {frame.cols, 30},
                          cv::Scalar(20,20,20), -1);

            cv::putText(frame, "FPS " + std::to_string((int)fps_val),
                        {5, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(200,255,100), 1);

            std::string phase_str;
            cv::Scalar phase_color;
            auto ph = commander.get_phase();
            switch(ph) {
                case SwarmCommander::MissionPhase::TAKEOFF:
                    phase_str="KALKIS";         phase_color={0,220,255}; break;
                case SwarmCommander::MissionPhase::NAVIGATE_TO_QR:
                    phase_str="NAVIGASYON";     phase_color={255,200,0}; break;
                case SwarmCommander::MissionPhase::AT_QR:
                    phase_str="QR OKUMA";       phase_color={0,255,0};   break;
                case SwarmCommander::MissionPhase::FORMATION_CHANGE:
                    phase_str="FORMASYON";      phase_color={255,128,0}; break;
                case SwarmCommander::MissionPhase::ALTITUDE_CHANGE:
                    phase_str="IRTIFA";         phase_color={0,200,255}; break;
                case SwarmCommander::MissionPhase::MANEUVER:
                    phase_str="MANEVRA";        phase_color={255,80,80};  break;
                case SwarmCommander::MissionPhase::DRONE_SEPARATION:
                    phase_str="BIREY AYRILMA";  phase_color={180,0,255}; break;
                case SwarmCommander::MissionPhase::RETURN_HOME:
                    phase_str="EV DONUSU";      phase_color={0,255,200}; break;
                case SwarmCommander::MissionPhase::LAND:
                    phase_str="INIS";           phase_color={100,100,255};break;
                case SwarmCommander::MissionPhase::COMPLETE:
                    phase_str="TAMAMLANDI";     phase_color={0,255,0};   break;
                default:
                    phase_str="BEKLIYOR";       phase_color={150,150,150};
            }
            int baseline=0;
            auto ts = cv::getTextSize(phase_str, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
            cv::putText(frame, phase_str,
                        {frame.cols - ts.width - 8, 20},
                        cv::FONT_HERSHEY_SIMPLEX, 0.55, phase_color, 1);

            {
                std::vector<cv::Point2f> qr_pts;
                cv::Mat gray;
                cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
                // Kontrast artır — uzaktan daha iyi okur
                cv::equalizeHist(gray, gray);

                cv::QRCodeDetector det;
                std::string raw = det.detectAndDecode(gray, qr_pts);

                if (!qr_pts.empty()) {
                    for (int i = 0; i < 4; ++i) {
                        cv::line(frame,
                                 {(int)qr_pts[i].x,       (int)qr_pts[i].y},
                                 {(int)qr_pts[(i+1)%4].x, (int)qr_pts[(i+1)%4].y},
                                 cv::Scalar(0,255,0), 2);
                    }

                    cv::rectangle(frame, {5,35}, {200,55},
                                  cv::Scalar(0,180,0), -1);
                    cv::putText(frame, "QR ALGILANDI",
                                {8, 50}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(255,255,255), 1);

                    if (!raw.empty()) {
                        last_qr_raw = raw;
                        qr_display_timer = 60; 

                        cv::rectangle(frame, {5,58}, {220,78},
                                      cv::Scalar(0,200,0), -1);
                        cv::putText(frame, "QR COZUMLENDI",
                                    {8, 73}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                    cv::Scalar(255,255,255), 1);

                        cv::putText(frame, "QR COZUMLENDI",
                                    {(int)qr_pts[0].x, std::max(0,(int)qr_pts[0].y-8)},
                                    cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                    cv::Scalar(0,255,0), 1);
                    }
                } else if (qr_display_timer > 0) {
                    --qr_display_timer;
                    cv::rectangle(frame, {5,58}, {220,78},
                                  cv::Scalar(0,160,0), -1);
                    cv::putText(frame, "QR COZUMLENDI",
                                {8, 73}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(200,255,200), 1);
                }
            }

            if (!last_qr_raw.empty() && qr_display_timer > 0) {
                cv::rectangle(frame, {0, frame.rows-30}, {frame.cols, frame.rows},
                              cv::Scalar(20,20,20), -1);
                auto id_pos = last_qr_raw.find("\"qr_id\":");
                std::string qr_id_str = "?";
                if (id_pos != std::string::npos) {
                    size_t colon = last_qr_raw.find(':', id_pos);
                    size_t comma = last_qr_raw.find(',', colon);
                    if (colon!=std::string::npos && comma!=std::string::npos)
                        qr_id_str = last_qr_raw.substr(colon+1, comma-colon-1);
                }
                cv::putText(frame, "Son QR ID: " + qr_id_str,
                            {5, frame.rows-10}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                            cv::Scalar(180,255,180), 1);
            }

            cv::imshow("IHA Kamera (Raw)", frame);
            if (cv::waitKey(1) == 27) { show_window = false; break; }
        }
        cv::destroyAllWindows();
    });

    commander.start_mission(1, TEAM_ID, TAKEOFF_ALT);

    std::cout << "[Main] Görev döngüsü aktif (Ctrl+C ile durdur)\n";

    while (!g_stop && !commander.is_mission_complete()) {
        auto t0 = steady_clock::now();

        if (commander.get_phase() == SwarmCommander::MissionPhase::AT_QR) {
            cv::Mat frame;
            if (vision.capture_frame(frame)) {
                QRData qr_data;
                if (vision.scan_and_decode(frame, TEAM_ID, qr_data)) {
                    commander.on_qr_detected(qr_data);
                }
            }
        }

        if (semi_auto) {
            static int tick_cnt = 0;
            ++tick_cnt;
            if (tick_cnt == 100)
                commander.joystick_move(0.5f, 0, 0, 0);        // 3 saniye ileri
            if (tick_cnt == 160)
                commander.joystick_set_formation(FormationType::CIZGI);
            if (tick_cnt == 220)
                commander.joystick_move(0, 0.5f, 0, 0);        // sağa
            if (tick_cnt == 280)
                commander.joystick_move(0, 0, 0, 15.0f);       // yaw 15°
        }

        commander.tick();

        auto elapsed = duration_cast<milliseconds>(steady_clock::now() - t0);
        if (elapsed < 50ms) std::this_thread::sleep_for(50ms - elapsed);
    }

    show_window = false;
    if (camera_thread.joinable()) camera_thread.join();
    
    std::cout << "[Main] "
              << (commander.is_mission_complete() ? "Görev tamamlandı." : "Durduruldu.")
              << std::endl;
    return 0;
}