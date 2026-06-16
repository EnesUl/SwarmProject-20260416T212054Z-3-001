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
#include <sys/select.h>
#include <unistd.h>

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
    q3.position_ned       = {-5, -10, 0};
    q3.separation_active  = true;
    q3.leave_drone_id     = 2;
    q3.landing_color      = "kirmizi";
    q3.separation_wait_s  = 20.0f;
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
        {"kirmizi", {10,  -5, 0}},   // spawn: x:-5, y:10  → NED(N=10, E=-5)
        {"mavi",    {20, -20, 0}}    // spawn: x:-20, y:20 → NED(N=20, E=-20)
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

// QR görev içeriği açıklaması
static std::string qr_task_desc(int id) {
    switch (id) {
        case 1: return "OkBasi Formasyon | Irtifa 3m | 3s Bekle";
        case 4: return "Manevra Pitch -15 deg";
        case 2: return "Cizgi Formasyon | Gap 5m";
        case 3: return "Drone2 Ayrilma | Kirmizi Pad | 20s Bekle";
        case 5: return "V-Tipi Formasyon | Gap 5m";
        case 6: return "Irtifa 15m | Eve Don";
        default: return "Bilinmeyen QR";
    }
}

// HUD için paylaşılan durum
struct HudState {
    int  qr_id        = 0;
    int  next_qr_id   = 0;
    std::string gorev_icerik;
    int  qr_timer     = 0;
    bool red_detected  = false;
    bool blue_detected = false;
    cv::Rect qr_bbox;
    bool qr_bbox_valid = false;
    // Gerçek QR köşeleri (quirc'ten, tam frame koordinatında) + okundu onayı
    cv::Point2f qr_corners[4];
    bool qr_corners_valid = false;
    int  qr_confirm_blink = 0;   // okundu animasyonu için sayaç
    bool qr_decoded = false;     // QR içeriği başarıyla okundu mu (yeşil) yoksa sadece görüldü mü (kırmızı)
};

int main(int argc, char* argv[]) {
    std::signal(SIGINT, signal_handler);

    bool semi_auto = (argc > 1 && std::string(argv[1]) == "semi");
    std::cout << "[Main] Mod: " << (semi_auto ? "YARI OTONOM" : "TAM OTONOM") << std::endl;

    // QR okunamama davranışı argümanla seçilir:
    //   (varsayılan)      -> MAP_FALLBACK (SADECE DEBUG)
    //   qrfail=hold        -> HOLD_RETRY
    //   qrfail=descend     -> DESCEND_RETRY
    //   qrfail=abort       -> ABORT
    //   qrfail=operator    -> OPERATOR (terminalde 'c'+Enter ile onay)
    Teknofest::QrFailAction qr_fail = Teknofest::QrFailAction::MAP_FALLBACK;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "qrfail=hold")     qr_fail = Teknofest::QrFailAction::HOLD_RETRY;
        else if (a == "qrfail=descend") qr_fail = Teknofest::QrFailAction::DESCEND_RETRY;
        else if (a == "qrfail=abort")   qr_fail = Teknofest::QrFailAction::ABORT;
        else if (a == "qrfail=operator")qr_fail = Teknofest::QrFailAction::OPERATOR;
    }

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

    // Davranış ayarları (çarpışma önleme + dönüş yumuşatma).
    Teknofest::SwarmConfig swcfg;
    swcfg.nav_speed_mps       = 4.0f;
    swcfg.yaw_slew_dps        = 45.0f;   // yaw dönüş hız limiti (ani dönüş engelle)
    swcfg.maneuver_slew_dps   = 30.0f;
    swcfg.safety_radius_m     = 2.5f;    // çarpışma itme mesafesi
    swcfg.collision_avoid_on  = true;
    swcfg.min_formation_gap_m = 3.0f;
    swcfg.qr_fail_action      = qr_fail;   // QR okunamazsa ne yapılacağı
    SwarmCommander commander(swcfg);

    const char* qrf_name =
        (qr_fail == Teknofest::QrFailAction::HOLD_RETRY)    ? "HOLD_RETRY" :
        (qr_fail == Teknofest::QrFailAction::DESCEND_RETRY) ? "DESCEND_RETRY" :
        (qr_fail == Teknofest::QrFailAction::ABORT)         ? "ABORT" :
        (qr_fail == Teknofest::QrFailAction::OPERATOR)      ? "OPERATOR" :
                                                              "MAP_FALLBACK (DEBUG)";
    std::cout << "[Main] QR okunamama davranışı: " << qrf_name << std::endl;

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

    for (const auto& lz : known_lzs) {
        commander.register_landing_zone(lz);
        saved_lz_colors.insert(lz.color);
        std::cerr << "[INIT] Landing zone kaydedildi: color=" << lz.color
                  << " pos=(" << lz.position_ned(0)
                  << "," << lz.position_ned(1)
                  << "," << lz.position_ned(2) << ")\n";
    }

    VisionSystem vision;
    vision.subscribe_gz_topic("/drone0/camera");

    VisionSystem vision2;
    vision2.subscribe_gz_topic("/drone2/camera");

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

    std::mutex  hud_mtx;
    HudState    hud;

    std::atomic<bool> show_window{true};

    std::thread camera_thread([&]() {

        cv::namedWindow("Drone0 HUD", cv::WINDOW_NORMAL);
        cv::resizeWindow("Drone0 HUD", 800, 480);
        cv::namedWindow("Drone2 HUD", cv::WINDOW_NORMAL);
        cv::resizeWindow("Drone2 HUD", 800, 480);

        auto fps_t0  = std::chrono::steady_clock::now();
        int  fps_cnt = 0;
        float fps_val = 0.f;
        int blink_tick = 0;

        const std::vector<std::pair<int, cv::Point2f>> map_qr_pts = {
            {1, { 0.f,  30.f}},
            {4, {30.f,  30.f}},
            {2, {30.f,   0.f}},
            {3, {-5.f, -10.f}},
            {5, {-20.f,  0.f}},
            {6, {10.f, -15.f}}
        };

        while (show_window && !g_stop) {
            ++blink_tick;
            bool blink_on = (blink_tick % 20) < 10;

            cv::Mat raw0, raw2;
            bool got0 = vision.capture_frame(raw0)  && !raw0.empty();
            bool got2 = vision2.capture_frame(raw2) && !raw2.empty();

            ++fps_cnt;
            auto now_t = std::chrono::steady_clock::now();
            float dt = std::chrono::duration<float>(now_t - fps_t0).count();
            if (dt > 1.f) { fps_val = fps_cnt / dt; fps_cnt = 0; fps_t0 = now_t; }

            const auto ph     = commander.get_phase();
            const auto ph_str = phase_to_string(ph);
            const auto ph_col = phase_color(ph);
            const int  cur_qr = commander.get_current_qr_id();

            // CANLI QR TESPİTİ (decode etmeden): QR kameraya girer girmez
            // köşelerini bul. Okunmadıysa kırmızı, okununca yeşil kutu.
            if (ph == SwarmCommander::MissionPhase::AT_QR && got0) {
                cv::Point2f lc[4];
                bool seen = vision.locate_qr_only(raw0, lc);
                std::lock_guard<std::mutex> lk(hud_mtx);
                if (!hud.qr_decoded) {
                    if (seen) {
                        // QR görüldü, henüz okunmadı -> köşeleri canlı güncelle (kırmızı)
                        for (int c = 0; c < 4; ++c) hud.qr_corners[c] = lc[c];
                        hud.qr_corners_valid = true;
                    } else {
                        // QR görüş alanında değil -> kutuyu kaldır
                        hud.qr_corners_valid = false;
                        hud.qr_bbox_valid    = false;
                    }
                }
            } else if (ph != SwarmCommander::MissionPhase::AT_QR) {
                std::lock_guard<std::mutex> lk(hud_mtx);
                hud.qr_decoded       = false;  // yeni QR noktası için sıfırla
                hud.qr_corners_valid = false;  // eski kutuyu temizle
                hud.qr_bbox_valid    = false;
            }

            auto ned2map = [](float n_north, float n_east,
                              const cv::Rect& map_rect) -> cv::Point {
                float px = (n_east  - (-25.f)) / 60.f * map_rect.width  + map_rect.x;
                float py = (1.f - (n_north - (-25.f)) / 60.f) * map_rect.height + map_rect.y;
                return {(int)px, (int)py};
            };


            cv::Mat hud0;
            if (got0) {
                cv::resize(raw0, hud0, {800, 444});   // 480 - 36(üst) = 444 → sonra bant
            } else {
                hud0 = cv::Mat(444, 800, CV_8UC3, cv::Scalar(18,18,22));
                cv::putText(hud0, "Drone0 Kamera Bekleniyor...",
                            {180, 222}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                            cv::Scalar(80,80,80), 1);
            }

            cv::Mat frame0(480, 800, CV_8UC3, cv::Scalar(12,12,16));
            hud0.copyTo(frame0(cv::Rect(0, 36, 800, 444)));

            cv::rectangle(frame0, {0,0}, {800,36}, cv::Scalar(10,10,14), -1);
            cv::line(frame0, {0,35}, {800,35}, cv::Scalar(50,50,70), 1);

            cv::putText(frame0, "FPS " + std::to_string((int)fps_val),
                        {8,24}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(80,200,60), 1);

            cv::putText(frame0, "[ DRONE 0 ]", {110,24},
                        cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(160,180,255), 1);

            {
                std::string qr_lbl = "QR HEDEF: " + std::to_string(cur_qr);
                cv::putText(frame0, qr_lbl, {310,24},
                            cv::FONT_HERSHEY_SIMPLEX, 0.5,
                            cv::Scalar(200,200,60), 1);
            }

            {
                int base=0;
                auto ts = cv::getTextSize(ph_str, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &base);
                cv::putText(frame0, ph_str, {800-ts.width-8, 24},
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, ph_col, 1);
            }

            if (!members.empty() && members[0]) {
                auto pos = members[0]->get_position_ned();
                char buf[80];
                std::snprintf(buf, sizeof(buf), "N:%.1f  E:%.1f  D:%.1f",
                              pos.x(), pos.y(), pos.z());
                int base=0;
                auto ts = cv::getTextSize(buf, cv::FONT_HERSHEY_SIMPLEX, 0.42, 1, &base);
                cv::putText(frame0, buf, {800-ts.width-6, 60},
                            cv::FONT_HERSHEY_SIMPLEX, 0.42,
                            cv::Scalar(180,180,80), 1);
            }

            {
                std::lock_guard<std::mutex> lk(hud_mtx);
                bool show_qr = (hud.qr_bbox_valid || hud.qr_corners_valid) &&
                               ph == SwarmCommander::MissionPhase::AT_QR;
                if (show_qr) {
                    float sx = got0 ? (800.f / raw0.cols) : 1.f;
                    float sy = got0 ? (444.f / raw0.rows) : 1.f;

                    // Okundu onayı animasyonu
                    bool confirming = hud.qr_confirm_blink > 0;
                    if (confirming) --hud.qr_confirm_blink;

                    // RENK: QR görüldü ama okunmadı -> KIRMIZI.
                    //       QR okundu -> YEŞİL (okuma anında parlayarak).
                    cv::Scalar boxcol;
                    if (!hud.qr_decoded) {
                        boxcol = cv::Scalar(0, 0, 235);          // kırmızı (BGR)
                    } else if (confirming) {
                        boxcol = (hud.qr_confirm_blink / 4) % 2
                                 ? cv::Scalar(0,255,120) : cv::Scalar(0,180,60);
                    } else {
                        boxcol = cv::Scalar(0,240,60);           // yeşil
                    }
                    cv::Scalar cornercol = hud.qr_decoded
                                           ? cv::Scalar(0,255,120) : cv::Scalar(0,80,255);

                    if (hud.qr_corners_valid) {
                        // GERÇEK QR sınırı: 4 köşeyi poligon olarak çiz
                        std::vector<cv::Point> poly;
                        for (int c = 0; c < 4; ++c) {
                            poly.emplace_back(
                                (int)(hud.qr_corners[c].x * sx),
                                (int)(hud.qr_corners[c].y * sy) + 36);
                        }
                        const cv::Point* pts = poly.data();
                        int npts = 4;
                        cv::polylines(frame0, &pts, &npts, 1, true, boxcol, 3);
                        // köşe vurguları
                        for (auto& p : poly) cv::circle(frame0, p, 4, cornercol, -1);

                        // Etiket: poligonun en üst köşesinin üstüne
                        cv::Point top = poly[0];
                        for (auto& p : poly) if (p.y < top.y) top = p;
                        std::string lbl = !hud.qr_decoded ? "QR ALGILANDI"
                                          : (confirming ? "QR OKUNDU" : "QR OKUNDU");
                        cv::putText(frame0, lbl, {top.x - 10, top.y - 10},
                                    cv::FONT_HERSHEY_SIMPLEX, 0.55, boxcol, 2);
                        // Okundu tiki (sadece okununca, yeşil onay işareti)
                        if (hud.qr_decoded) {
                            cv::Point tickc(top.x + 90, top.y - 16);
                            cv::line(frame0, {tickc.x-8, tickc.y},
                                     {tickc.x-2, tickc.y+7}, cv::Scalar(0,255,80), 3);
                            cv::line(frame0, {tickc.x-2, tickc.y+7},
                                     {tickc.x+10, tickc.y-9}, cv::Scalar(0,255,80), 3);
                        }
                    } else {
                        // Yedek: ROI dikdörtgeni (köşe bulunamadıysa)
                        cv::Rect box = hud.qr_bbox;
                        cv::Rect sbox((int)(box.x*sx), (int)(box.y*sy)+36,
                                      (int)(box.width*sx), (int)(box.height*sy));
                        cv::rectangle(frame0, sbox, boxcol, 3);
                        cv::putText(frame0, hud.qr_decoded ? "QR OKUNDU" : "QR ALGILANDI",
                                    {sbox.x, sbox.y - 8},
                                    cv::FONT_HERSHEY_SIMPLEX, 0.52, boxcol, 2);
                    }
                }
            }

            int bot = 400;   // 480-80
            cv::rectangle(frame0, {0,bot}, {800,480}, cv::Scalar(10,10,14), -1);
            cv::line(frame0, {0,bot}, {800,bot}, cv::Scalar(50,50,70), 1);

            {
                std::lock_guard<std::mutex> lk(hud_mtx);
                if (hud.qr_timer > 0) {
                    --hud.qr_timer;
                    char buf[80];
                    std::snprintf(buf, sizeof(buf),
                                  "Okunan QR: %d   Sonraki: %d",
                                  hud.qr_id, hud.next_qr_id);
                    cv::putText(frame0, buf, {8, bot+24},
                                cv::FONT_HERSHEY_SIMPLEX, 0.55,
                                cv::Scalar(80,255,140), 1);
                    cv::putText(frame0, hud.gorev_icerik, {8, bot+48},
                                cv::FONT_HERSHEY_SIMPLEX, 0.45,
                                cv::Scalar(200,200,60), 1);
                } else {
                    cv::putText(frame0,
                                "Gorev: " + phase_to_string(ph),
                                {8, bot+28},
                                cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(120,120,120), 1);
                }

                // Kırmızı
                cv::Scalar rc = hud.red_detected
                                ? cv::Scalar(40,40,230)
                                : cv::Scalar(40,35,55);
                cv::circle(frame0, {560, bot+30}, 13, rc, -1);
                cv::putText(frame0, "KIRMIZI",
                            {576, bot+35}, cv::FONT_HERSHEY_SIMPLEX, 0.4,
                            hud.red_detected
                                ? cv::Scalar(80,80,255)
                                : cv::Scalar(70,60,80), 1);
                cv::Scalar bc = hud.blue_detected
                                ? cv::Scalar(200,80,0)
                                : cv::Scalar(50,38,38);
                cv::circle(frame0, {670, bot+30}, 13, bc, -1);
                cv::putText(frame0, "MAVI",
                            {686, bot+35}, cv::FONT_HERSHEY_SIMPLEX, 0.4,
                            hud.blue_detected
                                ? cv::Scalar(255,130,40)
                                : cv::Scalar(80,65,60), 1);

                if (ph == SwarmCommander::MissionPhase::DRONE_SEPARATION && blink_on) {
                    cv::putText(frame0, ">> DRONE2 AYRILMA AKTiF <<",
                                {200, bot+68},
                                cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(80,80,255), 2);
                }
            }

            cv::Rect map_rect(630, bot+4, 164, 70);
            cv::rectangle(frame0, map_rect, cv::Scalar(22,22,30), -1);
            cv::rectangle(frame0, map_rect, cv::Scalar(55,55,70), 1);
            cv::putText(frame0, "ROTA", {map_rect.x+2, map_rect.y+10},
                        cv::FONT_HERSHEY_SIMPLEX, 0.28,
                        cv::Scalar(80,80,100), 1);

            for (auto& [id, p] : map_qr_pts) {
                auto pt = ned2map(p.x, p.y, map_rect);
                bool is_cur = (id == cur_qr);
                cv::Scalar c = is_cur
                               ? cv::Scalar(0,240,80)
                               : cv::Scalar(80,80,130);
                cv::circle(frame0, pt, is_cur ? 5 : 3, c, -1);
                cv::putText(frame0, std::to_string(id),
                            {pt.x+5, pt.y+4},
                            cv::FONT_HERSHEY_SIMPLEX, 0.26, c, 1);
            }
            {
                std::lock_guard<std::mutex> lk(hud_mtx);
                if (hud.red_detected) {
                    auto pt = ned2map(15.f, 10.f, map_rect);
                    cv::circle(frame0, pt, 4, cv::Scalar(40,40,200), -1);
                }
                if (hud.blue_detected) {
                    auto pt = ned2map(20.f, -5.f, map_rect);
                    cv::circle(frame0, pt, 4, cv::Scalar(180,60,0), -1);
                }
            }
            static const cv::Scalar d_cols[] = {
                {0,200,255}, {80,255,80}, {255,160,0}
            };
            for (int di = 0; di < (int)members.size(); ++di) {
                if (!members[di]) continue;
                auto pos = members[di]->get_position_ned();
                auto pt = ned2map((float)pos.x(), (float)pos.y(), map_rect);
                cv::circle(frame0, pt, 3, d_cols[di], -1);
                cv::putText(frame0, "D" + std::to_string(di),
                            {pt.x+3, pt.y-2},
                            cv::FONT_HERSHEY_SIMPLEX, 0.22, d_cols[di], 1);
            }


            cv::Mat hud2raw;
            if (got2) {
                cv::resize(raw2, hud2raw, {800, 444});
            } else {
                hud2raw = cv::Mat(444, 800, CV_8UC3, cv::Scalar(18,18,22));
                cv::putText(hud2raw, "Drone2 Kamera Bekleniyor...",
                            {180, 222}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                            cv::Scalar(80,80,80), 1);
            }

            cv::Mat frame2(480, 800, CV_8UC3, cv::Scalar(12,12,16));
            hud2raw.copyTo(frame2(cv::Rect(0, 36, 800, 444)));

            cv::rectangle(frame2, {0,0}, {800,36}, cv::Scalar(10,10,14), -1);
            cv::line(frame2, {0,35}, {800,35}, cv::Scalar(60,40,40), 1);

            cv::putText(frame2, "FPS " + std::to_string((int)fps_val),
                        {8,24}, cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(80,200,60), 1);
            cv::putText(frame2, "[ DRONE 2 ]", {110,24},
                        cv::FONT_HERSHEY_SIMPLEX, 0.55,
                        cv::Scalar(255,160,80), 1);
            {
                std::string qr_lbl = "QR HEDEF: " + std::to_string(cur_qr);
                cv::putText(frame2, qr_lbl, {310,24},
                            cv::FONT_HERSHEY_SIMPLEX, 0.5,
                            cv::Scalar(200,200,60), 1);
            }
            {
                int base=0;
                auto ts = cv::getTextSize(ph_str, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &base);
                cv::putText(frame2, ph_str, {800-ts.width-8, 24},
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, ph_col, 1);
            }

            if ((int)members.size() > 2 && members[2]) {
                auto pos = members[2]->get_position_ned();
                char buf[80];
                std::snprintf(buf, sizeof(buf), "N:%.1f  E:%.1f  D:%.1f",
                              pos.x(), pos.y(), pos.z());
                int base=0;
                auto ts = cv::getTextSize(buf, cv::FONT_HERSHEY_SIMPLEX, 0.42, 1, &base);
                cv::putText(frame2, buf, {800-ts.width-6, 60},
                            cv::FONT_HERSHEY_SIMPLEX, 0.42,
                            cv::Scalar(180,180,80), 1);
            }

            if (ph == SwarmCommander::MissionPhase::DRONE_SEPARATION && got2) {
                cv::Mat hsv2;
                cv::cvtColor(raw2, hsv2, cv::COLOR_BGR2HSV);
                cv::Mat m1, m2, mask2;
                cv::inRange(hsv2, cv::Scalar(0,100,80),   cv::Scalar(10,255,255), m1);
                cv::inRange(hsv2, cv::Scalar(170,100,80), cv::Scalar(180,255,255), m2);
                mask2 = m1 | m2;

                std::vector<std::vector<cv::Point>> ctrs;
                cv::findContours(mask2, ctrs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

                if (!ctrs.empty()) {
                    auto best = std::max_element(ctrs.begin(), ctrs.end(),
                        [](const auto& a, const auto& b){
                            return cv::contourArea(a) < cv::contourArea(b);
                        });

                    if (cv::contourArea(*best) > 200) {
                        cv::Rect br = cv::boundingRect(*best);
                        float sx = 800.f / raw2.cols;
                        float sy = 444.f / raw2.rows;
                        cv::Rect sbr(
                            (int)(br.x * sx),
                            (int)(br.y * sy) + 36,
                            (int)(br.width  * sx),
                            (int)(br.height * sy)
                        );

                        cv::rectangle(frame2, sbr, cv::Scalar(0,40,240), 3);
                        cv::ellipse(frame2,
                            {sbr.x + sbr.width/2, sbr.y + sbr.height/2},
                            {sbr.width/2 + 10, sbr.height/2 + 10},
                            0, 0, 360, cv::Scalar(0,40,240), 2);

                        cv::Point ctr(sbr.x + sbr.width/2, sbr.y + sbr.height/2);
                        cv::line(frame2, {ctr.x-22, ctr.y}, {ctr.x+22, ctr.y},
                                 cv::Scalar(0,200,255), 1);
                        cv::line(frame2, {ctr.x, ctr.y-22}, {ctr.x, ctr.y+22},
                                 cv::Scalar(0,200,255), 1);

                        cv::putText(frame2, "INIS HEDEFI",
                                    {sbr.x, sbr.y - 8},
                                    cv::FONT_HERSHEY_SIMPLEX, 0.52,
                                    cv::Scalar(0,60,255), 2);

                        if (blink_on) {
                            cv::putText(frame2, ">> KIRMIZI DAIRE KILITLENDI <<",
                                        {160, 470},
                                        cv::FONT_HERSHEY_SIMPLEX, 0.55,
                                        cv::Scalar(0,80,255), 2);
                        }
                    }
                }
            }

            // Alt bant drone2
            cv::rectangle(frame2, {0,bot}, {800,480}, cv::Scalar(10,10,14), -1);
            cv::line(frame2, {0,bot}, {800,bot}, cv::Scalar(60,40,40), 1);

            {
                std::lock_guard<std::mutex> lk(hud_mtx);
                if (hud.qr_timer > 0) {
                    char buf[80];
                    std::snprintf(buf, sizeof(buf),
                                  "Okunan QR: %d   Sonraki: %d",
                                  hud.qr_id, hud.next_qr_id);
                    cv::putText(frame2, buf, {8, bot+24},
                                cv::FONT_HERSHEY_SIMPLEX, 0.55,
                                cv::Scalar(80,255,140), 1);
                    cv::putText(frame2, hud.gorev_icerik, {8, bot+48},
                                cv::FONT_HERSHEY_SIMPLEX, 0.45,
                                cv::Scalar(200,200,60), 1);
                } else {
                    cv::putText(frame2,
                                "Gorev: " + phase_to_string(ph),
                                {8, bot+28},
                                cv::FONT_HERSHEY_SIMPLEX, 0.5,
                                cv::Scalar(120,120,120), 1);
                }

                // Ayrilma aktif uyarısı
                if (ph == SwarmCommander::MissionPhase::DRONE_SEPARATION && blink_on) {
                    cv::putText(frame2, "=== AYRILMA GOREVI AKTiF ===",
                                {195, bot+68},
                                cv::FONT_HERSHEY_SIMPLEX, 0.52,
                                cv::Scalar(60,60,255), 2);
                }
            }

            // Drone2 mini-map (sağ alt)
            cv::Rect map2_rect(630, bot+4, 164, 70);
            cv::rectangle(frame2, map2_rect, cv::Scalar(22,22,30), -1);
            cv::rectangle(frame2, map2_rect, cv::Scalar(70,45,45), 1);
            cv::putText(frame2, "ROTA", {map2_rect.x+2, map2_rect.y+10},
                        cv::FONT_HERSHEY_SIMPLEX, 0.28,
                        cv::Scalar(100,65,65), 1);
            for (auto& [id, p] : map_qr_pts) {
                auto pt = ned2map(p.x, p.y, map2_rect);
                bool is_cur = (id == cur_qr);
                cv::Scalar c = is_cur
                               ? cv::Scalar(60,180,255)
                               : cv::Scalar(80,60,60);
                cv::circle(frame2, pt, is_cur ? 5 : 3, c, -1);
                cv::putText(frame2, std::to_string(id),
                            {pt.x+5, pt.y+4},
                            cv::FONT_HERSHEY_SIMPLEX, 0.26, c, 1);
            }
            for (int di = 0; di < (int)members.size(); ++di) {
                if (!members[di]) continue;
                auto pos = members[di]->get_position_ned();
                auto pt = ned2map((float)pos.x(), (float)pos.y(), map2_rect);
                cv::circle(frame2, pt, 3, d_cols[di], -1);
            }

            // ── Ekrana yaz ───────────────────────────────────────────
            cv::imshow("Drone0 HUD", frame0);
            cv::imshow("Drone2 HUD", frame2);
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

    auto last_marker_try      = std::chrono::steady_clock::now();
    auto last_landing_pad_try = std::chrono::steady_clock::now();
    auto last_tick            = std::chrono::steady_clock::now();

    while (!g_stop && !commander.is_mission_complete()) {
        auto t0 = steady_clock::now();

        // OPERATOR modu: terminalde 'c'+Enter -> devam onayı (non-blocking)
        {
            fd_set fds; FD_ZERO(&fds); FD_SET(STDIN_FILENO, &fds);
            struct timeval tv{0, 0};
            if (select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv) > 0) {
                char ch = 0;
                if (read(STDIN_FILENO, &ch, 1) > 0 && (ch == 'c' || ch == 'C')) {
                    commander.operator_confirm_continue();
                }
            }
        }

        {
            auto now = std::chrono::steady_clock::now();
            if (now - last_landing_pad_try >= 150ms) {
                cv::Mat frame;
                if (vision.capture_frame(frame) && !frame.empty()
                    && !members.empty() && members[0])
                {
                    // Kırmızı
                    cv::Point3f red_pad = vision.detect_landing_pad(frame, "kirmizi");
                    if (red_pad.x >= 0.f) {
                        Eigen::Vector3d d0 = members[0]->get_position_ned();
                        float scale = 0.015f;
                        float ox = red_pad.x - frame.cols / 2.f;
                        float oy = red_pad.y - frame.rows / 2.f;
                        Eigen::Vector3d rp = d0 + Eigen::Vector3d(oy*scale, ox*scale, 0);
                        if (!saved_lz_colors.count("kirmizi")) {
                            commander.register_landing_zone({"kirmizi", rp});
                            saved_lz_colors.insert("kirmizi");
                            std::cerr << "[DETECT] Kirmizi pad: ("
                                      << rp.x() << "," << rp.y() << ")\n";
                        }
                        std::lock_guard<std::mutex> lk(hud_mtx);
                        hud.red_detected = true;
                    }

                    // Mavi
                    cv::Point3f blue_pad = vision.detect_landing_pad(frame, "mavi");
                    if (blue_pad.x >= 0.f) {
                        Eigen::Vector3d d0 = members[0]->get_position_ned();
                        float scale = 0.015f;
                        float ox = blue_pad.x - frame.cols / 2.f;
                        float oy = blue_pad.y - frame.rows / 2.f;
                        Eigen::Vector3d bp = d0 + Eigen::Vector3d(oy*scale, ox*scale, 0);
                        if (!saved_lz_colors.count("mavi")) {
                            commander.register_landing_zone({"mavi", bp});
                            saved_lz_colors.insert("mavi");
                            std::cerr << "[DETECT] Mavi pad: ("
                                      << bp.x() << "," << bp.y() << ")\n";
                        }
                        std::lock_guard<std::mutex> lk(hud_mtx);
                        hud.blue_detected = true;
                    }
                }
                last_landing_pad_try = now;
            }
        }

        if (commander.get_phase() == SwarmCommander::MissionPhase::AT_QR) {
            auto now = std::chrono::steady_clock::now();
            if (now - last_marker_try >= 120ms) {
                cv::Mat frame;
                if (vision.capture_frame(frame) && !frame.empty()) {
                    cv::imwrite("/tmp/qr_full_latest.png", frame);

                    std::vector<cv::Rect> rois;
                    rois.emplace_back(0, 0, frame.cols, frame.rows);
                    int x = frame.cols / 5, y = frame.rows / 6;
                    int w = frame.cols * 3 / 5, h = frame.rows * 3 / 5;
                    rois.emplace_back(x, y, w, h);

                    bool detected = false;

                    for (size_t i = 0; i < rois.size(); ++i) {
                        cv::Rect r = rois[i] & cv::Rect(0, 0, frame.cols, frame.rows);
                        if (r.width < 20 || r.height < 20) continue;
                        cv::Mat roi = frame(r).clone();
                        if (i == 1) cv::imwrite("/tmp/qr_roi_latest.png", roi);

                        Teknofest::QRData qr_data;
                        if (vision.scan_and_decode_voted(roi, TEAM_ID, qr_data, 2)) {
                            auto it = qr_map.find(qr_data.qr_id);
                            if (it == qr_map.end()) {
                                std::cerr << "[MAIN] Bilinmeyen QR id=" << qr_data.qr_id << "\n";
                                continue;
                            }
                            Teknofest::QRData resolved = it->second;

                            // Separation fallback
                            if (resolved.separation_active && !resolved.landing_color.empty()) {
                                if (!saved_lz_colors.count(resolved.landing_color)) {
                                    for (const auto& lz : known_lzs) {
                                        if (lz.color == resolved.landing_color) {
                                            commander.register_landing_zone(lz);
                                            saved_lz_colors.insert(lz.color);
                                            std::cerr << "[PAD] Fallback: " << lz.color << "\n";
                                            break;
                                        }
                                    }
                                }
                            }

                            // HUD güncelle
                            {
                                std::lock_guard<std::mutex> lk(hud_mtx);
                                hud.qr_id        = resolved.qr_id;
                                hud.next_qr_id   = resolved.next_qr_id;
                                hud.gorev_icerik = qr_task_desc(resolved.qr_id);
                                hud.qr_timer     = 200;
                                // QR bbox: roi'nin frame içindeki konumu (yedek)
                                hud.qr_bbox      = rois[i];
                                hud.qr_bbox_valid = true;
                                // Gerçek QR köşeleri (quirc) — ROI offset ekle
                                cv::Point2f cor[4];
                                if (vision.get_last_qr_corners(cor)) {
                                    cv::Rect r = rois[i] & cv::Rect(0,0,frame.cols,frame.rows);
                                    for (int c = 0; c < 4; ++c) {
                                        hud.qr_corners[c].x = cor[c].x + r.x;
                                        hud.qr_corners[c].y = cor[c].y + r.y;
                                    }
                                    hud.qr_corners_valid = true;
                                } else {
                                    hud.qr_corners_valid = false;
                                }
                                hud.qr_confirm_blink = 30;  // okundu animasyonu başlat
                                hud.qr_decoded = true;       // artık YEŞİL kutu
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
                        std::lock_guard<std::mutex> lk(hud_mtx);
                        hud.qr_bbox_valid = false;
                    }
                }
                last_marker_try = now;
            }
        } else {
            vision.reset_vote();
            std::lock_guard<std::mutex> lk(hud_mtx);
            hud.qr_bbox_valid = false;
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
                if (saved_lz_colors.count(lz.color)) continue;
                if (planar_dist_ned(drone0_pos, lz.position_ned) < 12.0) {
                    commander.register_landing_zone(lz);
                    saved_lz_colors.insert(lz.color);
                    std::cerr << "[PAD] Kaydedildi: " << lz.color << "\n";
                    std::lock_guard<std::mutex> lk2(hud_mtx);
                    if (lz.color == "kirmizi") hud.red_detected  = true;
                    if (lz.color == "mavi")    hud.blue_detected = true;
                }
            }
        }

        auto now_tick = steady_clock::now();
        float dt = duration_cast<duration<float>>(now_tick - last_tick).count();
        last_tick = now_tick;
        commander.tick(dt);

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