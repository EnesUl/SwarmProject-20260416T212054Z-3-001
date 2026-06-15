#pragma once

#include <Eigen/Dense>
#include <vector>
#include <string>
#include <cmath>
#include <cstdio>

namespace Teknofest {

enum class FormationType {
    OKBASI,
    CIZGI,
    V_TIPI,
    BELIRSIZ
};

enum class MissionPhase {
    IDLE,
    TAKEOFF,
    NAVIGATE_TO_QR,
    AT_QR,
    WAIT_AT_QR,
    FORMATION_CHANGE,
    ALTITUDE_CHANGE,
    MANEUVER,
    DRONE_SEPARATION,
    RETURN_HOME,
    LAND,
    COMPLETE,
    ABORT          // YENİ: failsafe / acil iniş durumu
};

struct SwarmState {
    Eigen::Vector3d centroid{0.0, 0.0, -15.0};
    float yaw = 0.0f;
    float pitch_maneuver = 0.0f;
    float roll_maneuver  = 0.0f;
    FormationType formation = FormationType::OKBASI;
    float gap = 5.0f;
    bool is_joystick_mode = false;
};

struct QRData {
    int qr_id      = 0;
    int team_id    = 0;
    int next_qr_id = -1;          // 0 -> home'a dön

    Eigen::Vector3d position_ned{0, 0, 0};

    bool          formation_active = false;
    FormationType new_formation    = FormationType::OKBASI;
    float         formation_gap    = 5.0f;

    bool  maneuver_active    = false;
    float maneuver_pitch_deg = 0.0f;
    float maneuver_roll_deg  = 0.0f;

    bool  altitude_active = false;
    float new_altitude_m  = 15.0f;

    float wait_seconds = 0.0f;

    bool        separation_active = false;
    int         leave_drone_id    = -1;
    std::string landing_color     = "";    // "kirmizi" | "mavi"
    float       separation_wait_s = 5.0f;
};

struct LandingZone {
    std::string     color;        // "kirmizi" | "mavi"
    Eigen::Vector3d position_ned;
};

struct MathUtils {
    static constexpr double DEG_TO_RAD = M_PI / 180.0;
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;

    // En kısa açısal fark (-180, 180]
    static float wrap180(float deg) {
        while (deg > 180.0f)  deg -= 360.0f;
        while (deg <= -180.0f) deg += 360.0f;
        return deg;
    }
};

// QR okunamadığında ne yapılacağı.
// MAP_FALLBACK SADECE SITL/debug içindir; gerçek uçuşta KULLANMA.
enum class QrFailAction {
    MAP_FALLBACK,   // (debug) harita verisinden devam et
    HOLD_RETRY,     // konumda kal, okumayı tekrar dene
    DESCEND_RETRY,  // biraz alçal, tekrar dene
    ABORT,          // süre dolunca RTL/abort
    OPERATOR        // operatör onayı/komutu bekle
};

// ───────────────────────────────────────────────────────────────
//  GERÇEK UÇUŞ GÜVENLİK / DAVRANIŞ PARAMETRELERİ
//  Şartname puanı için optimize: sıkı formasyon, hızlı ama kontrollü.
//  Tek yerden ayarlanır; saha denemelerinde buradan değiştir.
// ───────────────────────────────────────────────────────────────
struct SwarmConfig {
    // --- Navigasyon hızları ---
    float nav_speed_mps        = 4.0f;   // yatay seyir hızı
    float max_climb_mps        = 1.5f;   // dikey hız sınırı
    float arrive_radius_m      = 0.6f;   // hedefe varış toleransı

    // --- Yaw / dönüş yumuşatma (osilasyon cezası -10 önleme) ---
    float yaw_slew_dps         = 45.0f;  // saniyede max yaw değişimi (derece)
    float maneuver_slew_dps    = 30.0f;  // pitch/roll manevra açısı yumuşatma

    // --- Çarpışma önleme (ceza -20*N önleme) ---
    bool  collision_avoid_on   = true;
    float safety_radius_m      = 2.5f;   // bu mesafenin altında itme başlar
    float avoid_gain           = 1.2f;   // itme şiddeti
    float avoid_max_push_m     = 1.5f;   // tek tickte max yana kaçış

    // --- Formasyon güvenlik ---
    float min_formation_gap_m  = 3.0f;   // gap bunun altına inmez (fiziksel güvenlik)

    // --- Failsafe ---
    float telemetry_loss_timeout_s = 1.5f; // bu süre health/pozisyon gelmezse ABORT

    // ── QR OKUNAMAMA DAVRANIŞI ───────────────────────────────
    // Gerçek uçuşta QR okunamazsa körlemesine görev YAPILMAZ (§5.1).
    float qr_read_timeout_s   = 8.0f;   // bu süre kamera ile okunamazsa fail davranışı
    float qr_descend_step_m   = 2.0f;   // DESCEND_RETRY: her denemede bu kadar alçal
    float qr_descend_min_alt_m= 3.0f;   // bu irtifanın altına inme
    int   qr_max_retry        = 2;      // HOLD/DESCEND: kaç kez tekrar denesin, sonra abort

    // QR okunamayınca uygulanacak davranış.
    // VARSAYILAN debug için MAP_FALLBACK. Gerçek uçuşta HOLD_RETRY/ABORT yap.
    QrFailAction qr_fail_action = QrFailAction::MAP_FALLBACK;
};

} // namespace Teknofest