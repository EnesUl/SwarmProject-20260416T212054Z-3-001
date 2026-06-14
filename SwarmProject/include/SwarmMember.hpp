#pragma once

#include <mavsdk/mavsdk.h>
#include <mavsdk/plugins/action/action.h>
#include <mavsdk/plugins/offboard/offboard.h>
#include <mavsdk/plugins/telemetry/telemetry.h>
#include <Eigen/Dense>
#include <memory>
#include <string>
#include <atomic>
#include <chrono>

class SwarmMember {
public:
    enum class State { IDLE, ARMED, OFFBOARD, LANDING, LANDED, ERROR };

    SwarmMember(std::shared_ptr<mavsdk::System> system, int id);
    ~SwarmMember() = default;

    void update_target(const Eigen::Vector3d& ned_pos, float yaw_deg);
    bool arm_and_takeoff(float altitude_m);
    bool land();
    bool start_offboard();

    Eigen::Vector3d get_position_ned() const;
    double distance_to_target() const;
    bool is_at_target(double threshold_m = 0.5) const;

    int get_id() const { return _id; }
    State get_state() const { return _state; }

    void emergency_disarm();
    bool takeoff(float altitude_m);

    bool separate_and_land(const Eigen::Vector3d& lz_ned, float wait_s);
    bool rejoin_swarm(const Eigen::Vector3d& swarm_center, float alt_m);

    bool is_airborne() const;
    bool wait_until_ready(int timeout_sec = 120);

    void set_owned_by_thread(bool owned) { _owned_by_thread = owned; }
    bool is_owned_by_thread() const { return _owned_by_thread; }

    double seconds_since_last_telemetry() const;
    bool   telemetry_alive(double timeout_s) const;
    void   trigger_failsafe();       
    bool   return_to_launch();      

    float _takeoff_alt_m = 0.0f;

private:
    int _id;
    std::shared_ptr<mavsdk::System> _system;
    std::shared_ptr<mavsdk::Action>    _action;
    std::shared_ptr<mavsdk::Offboard>  _offboard;
    std::shared_ptr<mavsdk::Telemetry> _telemetry;

    Eigen::Vector3d _target_ned{0, 0, 0};
    float           _target_yaw_deg = 0.0f;

    mutable Eigen::Vector3d _current_ned{0, 0, 0};
    std::atomic<State> _state{State::IDLE};

    std::atomic<bool> _owned_by_thread{false};

    // Telemetri son-görülme zamanı (failsafe için)
    mutable std::atomic<long long> _last_telemetry_ms{0};

    void _setup_telemetry_callbacks();
    bool _prime_offboard_stream(int repeat = 40, int delay_ms = 50);
    void _mark_telemetry();
};