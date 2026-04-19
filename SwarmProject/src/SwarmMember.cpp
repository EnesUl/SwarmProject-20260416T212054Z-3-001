#include "SwarmMember.hpp"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>

using namespace mavsdk;
using namespace std::chrono_literals;

SwarmMember::SwarmMember(std::shared_ptr<mavsdk::System> system, int id)
    : _id(id), _system(system)
{
    _action    = std::make_shared<Action>(system);
    _offboard  = std::make_shared<Offboard>(system);
    _telemetry = std::make_shared<Telemetry>(system);
    _setup_telemetry_callbacks();
    std::cout << "[İHA " << _id << "] Hazır.\n";
}

void SwarmMember::_setup_telemetry_callbacks() {
    _telemetry->subscribe_position_velocity_ned(
        [this](Telemetry::PositionVelocityNed pv) {
            _current_ned = {
                pv.position.north_m,
                pv.position.east_m,
                pv.position.down_m
            };
        });
    _telemetry->subscribe_landed_state(
        [this](Telemetry::LandedState ls) {
            if (ls == Telemetry::LandedState::OnGround && _state == State::LANDING)
                _state = State::LANDED;
        });
}

bool SwarmMember::takeoff(float altitude_m) {
    std::this_thread::sleep_for(std::chrono::seconds(2));

    bool armed = false;
    for (int retry = 0; retry < 5; ++retry) {
        auto r = _action->arm();
        if (r == Action::Result::Success) { armed = true; break; }
        std::cerr << "[İHA " << _id << "] Arm retry " << retry << ": " << r << "\n";
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    if (!armed) {
        std::cerr << "[İHA " << _id << "] Arm başarısız, çıkılıyor.\n";
        return false;
    }
    _state = State::ARMED;

    _action->set_takeoff_altitude(altitude_m);

    bool took_off = false;
    for (int retry = 0; retry < 3; ++retry) {
        auto r = _action->takeoff();
        if (r == Action::Result::Success) { took_off = true; break; }
        std::cerr << "[İHA " << _id << "] Takeoff retry " << retry << ": " << r << "\n";
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
    if (!took_off) {
        std::cerr << "[İHA " << _id << "] Takeoff başarısız.\n";
        return false;
    }

    float target_down = -altitude_m * 0.8f;
    auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(25)) {
        if (_current_ned.z() < target_down) {
            std::cout << "[İHA " << _id << "] İrtifa OK: " << -_current_ned.z() << "m\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            return start_offboard();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    std::cerr << "[İHA " << _id << "] Takeoff timeout! z=" << _current_ned.z() << "\n";
    return false;
}

bool SwarmMember::arm_and_takeoff(float altitude_m) {
    return takeoff(altitude_m);
}

bool SwarmMember::start_offboard() {
    Offboard::PositionNedYaw sp{};
    sp.north_m = static_cast<float>(_current_ned.x());
    sp.east_m  = static_cast<float>(_current_ned.y());
    sp.down_m  = static_cast<float>(_current_ned.z());
    sp.yaw_deg = 0.0f;
    _offboard->set_position_ned(sp);

    auto r = _offboard->start();
    if (r != Offboard::Result::Success) {
        std::cerr << "[İHA " << _id << "] OFFBOARD hatası: " << r << "\n";
        return false;
    }
    _state = State::OFFBOARD;
    std::cout << "[İHA " << _id << "] OFFBOARD aktif.\n";
    return true;
}

void SwarmMember::update_target(const Eigen::Vector3d& ned_pos, float yaw_deg) {
    _target_ned     = ned_pos;
    _target_yaw_deg = yaw_deg;
    if (_state != State::OFFBOARD) return;

    Offboard::PositionNedYaw sp{};
    sp.north_m = static_cast<float>(ned_pos.x());
    sp.east_m  = static_cast<float>(ned_pos.y());
    sp.down_m  = static_cast<float>(ned_pos.z());
    sp.yaw_deg = yaw_deg;
    _offboard->set_position_ned(sp);
}

bool SwarmMember::land() {
    _offboard->stop();
    auto r = _action->land();
    if (r != Action::Result::Success) {
        std::cerr << "[İHA " << _id << "] Land hatası: " << r << "\n";
        return false;
    }
    _state = State::LANDING;
    auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < 25s) {
        if (_state == State::LANDED) return true;
        std::this_thread::sleep_for(300ms);
    }
    return false;
}

bool SwarmMember::separate_and_land(const Eigen::Vector3d& lz_ned, float wait_s) {
    auto t0 = std::chrono::steady_clock::now();
    int step_limit = static_cast<int>(wait_s / 0.2f) + 100;
    for (int i = 0; i < step_limit; ++i) {
        Eigen::Vector3d diff = lz_ned - _current_ned;
        diff.z() = 0;
        if (diff.norm() < 0.5f) break;
        Eigen::Vector3d step_target = _current_ned + diff.normalized() * 1.0f;
        step_target.z() = _current_ned.z();
        update_target(step_target, _target_yaw_deg);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    land();
    std::this_thread::sleep_for(
        std::chrono::milliseconds(static_cast<int>(wait_s * 1000)));
    _action->arm();
    return start_offboard();
}

bool SwarmMember::rejoin_swarm(const Eigen::Vector3d& swarm_center, float alt_m) {
    // Hedefe doğru uç
    Eigen::Vector3d target = swarm_center;
    target.z() = -alt_m;
    auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < 30s) {
        update_target(target, _target_yaw_deg);
        if ((_current_ned - target).norm() < 1.5f) return true;
        std::this_thread::sleep_for(200ms);
    }
    return false;
}

bool SwarmMember::is_airborne() const {
    return _state == State::OFFBOARD || _state == State::ARMED;
}

Eigen::Vector3d SwarmMember::get_position_ned() const { return _current_ned; }
double SwarmMember::distance_to_target() const { return (_current_ned - _target_ned).norm(); }
bool   SwarmMember::is_at_target(double t) const { return distance_to_target() < t; }

void SwarmMember::emergency_disarm() {
    _offboard->stop();
    _action->disarm();
    _state = State::IDLE;
    std::cerr << "[İHA " << _id << "] ACİL DISARM!\n";
}