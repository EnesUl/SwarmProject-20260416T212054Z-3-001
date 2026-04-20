#pragma once

#include "Common.hpp"
#include "SwarmMember.hpp"
#include <vector>
#include <map>
#include <memory>
#include <string>
#include <atomic>
#include <Eigen/Dense>

class SwarmCommander {
public:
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

    SwarmCommander();
    ~SwarmCommander() = default;

    void add_member(std::shared_ptr<SwarmMember> member);
    void load_qr_map(const std::map<int, Teknofest::QRData>& qr_map);
    void register_landing_zone(const Teknofest::LandingZone& zone);

    void start_mission(int first_qr_id, int team_id, float takeoff_alt_m);
    void tick();
    bool is_mission_complete() const { return _phase == MissionPhase::COMPLETE; }

    void on_qr_detected(const Teknofest::QRData& data);
//yarı otonom joystick kontrolü için ek fonksiyonlar
    void joystick_move(float pitch_d, float roll_d, float throttle_d, float yaw_d);
    void joystick_set_formation(Teknofest::FormationType f);
    int get_current_qr_id() const { return _current_qr_id; }
    MissionPhase get_phase() const { return _phase; }

private:
    std::vector<std::shared_ptr<SwarmMember>> _members;
    Teknofest::SwarmState _state;

    MissionPhase _phase         = MissionPhase::IDLE;
    float        _phase_timer   = 0.0f;
    float        _phase_duration = 0.0f;

    std::map<int, Teknofest::QRData>       _qr_map;
    std::vector<Teknofest::LandingZone>    _landing_zones;
    int   _current_qr_id = 1;
    int   _team_id       = 1;
    int   _separating_id = -1;
    float _takeoff_alt   = 15.0f;
    float _nav_speed     = 3.0f;   

    Teknofest::QRData _pending_qr;
    bool _qr_fresh = false;
    Eigen::Vector3d _nav_target{0, 0, -15};

    std::atomic<bool> _waiting_rejoin{false};
    bool _separation_started = false;
    std::vector<MissionPhase> _task_queue;
    void run_next_task();

    void tick_idle();
    void tick_takeoff();
    void tick_navigate();
    void tick_at_qr();
    void tick_wait();
    void tick_formation_change();
    void tick_altitude_change();
    void tick_maneuver();
    void tick_separation();
    void tick_return_home();
    void tick_land();
    void push_setpoints();
    void advance_to_next_qr();
    void transition(MissionPhase next, float duration_s = 0.0f);

    std::vector<Eigen::Vector3d> get_formation_offsets(Teknofest::FormationType type);
    Eigen::Matrix3d              get_rotation_matrix() const;

    bool  step_centroid_toward(const Eigen::Vector3d& target);
    float bearing_to(const Eigen::Vector3d& from, const Eigen::Vector3d& to) const;
    Eigen::Vector3d find_landing_zone(const std::string& color) const;

    void log(const std::string& msg) const;
};