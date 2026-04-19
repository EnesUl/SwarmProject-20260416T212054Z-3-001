#pragma once

#include <Eigen/Dense>
#include <vector>
#include <string>
#include <cmath>
#include <stdio.h>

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
    COMPLETE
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
    // Kimlik
    int qr_id    = 0;
    int team_id  = 0;
    int next_qr_id = -1;        // 0 → home'a dön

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
    bool  separation_active = false;
    int   leave_drone_id    = -1;
    std::string landing_color     = "";  // "kirmizi" | "mavi"
    float separation_wait_s = 5.0f;
    float new_altitude = -15.0f;
    float maneuver_pitch = 0.0f;
    float maneuver_roll  = 0.0f;
};


struct LandingZone {
    std::string     color;        // "kirmizi" | "mavi"
    Eigen::Vector3d position_ned;
};

struct MathUtils {
    static constexpr double DEG_TO_RAD = M_PI / 180.0;
    static constexpr double RAD_TO_DEG = 180.0 / M_PI;
};

} // namespace Teknofest