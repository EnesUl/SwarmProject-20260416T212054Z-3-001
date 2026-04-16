#pragma once

#include <Eigen/Dense>
#include <vector>
#include <string>
#include <cmath>
#include <stdio.h>

namespace Teknofest {

/**
 * @brief Şartnamede belirtilen formasyon tipleri.
 */
enum class FormationType { 
    OKBASI, 
    CIZGI, 
    V_TIPI,
    BELIRSIZ 
};

/**
 * @brief Sürünün anlık durumunu tutan ana yapı. 
 * SwarmCommander bu veriyi kullanarak tüm İHA'ların konumlarını hesaplar.
 */
struct SwarmState {
    // Sürünün geometrik merkezi (North, East, Down - Metre)
    // Down ekseni negatif olduğu için -15.0 metre irtifa anlamına gelir.
    Eigen::Vector3d centroid{0.0, 0.0, -15.0}; 

    // Sürünün bakış yönü (Derece: 0-360)
    float yaw = 0.0f;      
            

    // Şartname 5.1.2: Sürü merkezi sabit tutularak yapılan eğim manevraları (Derece)
    float pitch_maneuver = 0.0f;   
    float roll_maneuver = 0.0f;    

    // Mevcut formasyon ve İHA'lar arası mesafe (Şartname Örn: 5m)
    FormationType formation = FormationType::OKBASI;
    float gap = 5.0f;              

    // Mod Kontrolü: Otonom QR takibi mi yoksa Joystick kontrolü mü?
    bool is_joystick_mode = false;
};

/**
 * @brief Arkadaş 1'in (VisionSystem) QR kodunu çözdüğünde döneceği yapı.
 */
struct QRData {
    int team_id = 0;               // Sadece kendi ID'mizi dikkate almak için
    int next_qr_id = -1;           // Bir sonraki hedef QR (0 ise Home'a dönüş)
    
    FormationType new_formation = FormationType::OKBASI;
    float new_altitude = -15.0f;   // İrtifa değişimi komutu
    
    float maneuver_pitch = 0.0f;   // QR'dan gelen pitch eğim açısı
    float maneuver_roll = 0.0f;    // QR'dan gelen roll eğim açısı
    
    int wait_seconds = 0;          // QR noktasında bekleme süresi
    
    // Sürüden birey ekleme/çıkarma görevi (Şartname 5.1.2)
    int leave_drone_id = -1;       // Ayrılacak İHA'nın ID'si (Rastgele gelir)
    std::string landing_color = ""; // "mavi" veya "kirmizi"
};

/**
 * @brief Matematiksel sabitler.
 */
struct MathUtils {
    static constexpr double DEG_TO_RAD = M_PI / 180.0;
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;
};

} // namespace Teknofest