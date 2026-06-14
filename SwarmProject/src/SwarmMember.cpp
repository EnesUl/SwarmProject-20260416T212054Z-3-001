#include "SwarmMember.hpp"
#include <iostream>
#include <chrono>
#include <thread>
#include <cmath>

using namespace mavsdk;
using namespace std::chrono_literals;

namespace {
inline int offboard_code(mavsdk::Offboard::Result r) { return static_cast<int>(r); }
inline int action_code(mavsdk::Action::Result r)     { return static_cast<int>(r); }

long long now_ms() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

SwarmMember::SwarmMember(std::shared_ptr<mavsdk::System> system, int id)
    : _id(id), _system(system)
{
    _action    = std::make_shared<Action>(system);
    _offboard  = std::make_shared<Offboard>(system);
    _telemetry = std::make_shared<Telemetry>(system);

    _setup_telemetry_callbacks();
    std::cout << "[İHA " << _id << "] Hazır.\n";
}

void SwarmMember::_mark_telemetry() {
    _last_telemetry_ms = now_ms();
}

void SwarmMember::_setup_telemetry_callbacks()
{
    _telemetry->subscribe_position_velocity_ned(
        [this](Telemetry::PositionVelocityNed pv) {
            _current_ned = {
                pv.position.north_m,
                pv.position.east_m,
                pv.position.down_m
            };
            _mark_telemetry();
        });

    _telemetry->subscribe_landed_state(
        [this](Telemetry::LandedState ls) {
            if (ls == Telemetry::LandedState::OnGround && _state == State::LANDING) {
                _state = State::LANDED;
            }
        });
}

double SwarmMember::seconds_since_last_telemetry() const {
    long long last = _last_telemetry_ms.load();
    if (last == 0) return 1e9; // hiç gelmedi
    return (now_ms() - last) / 1000.0;
}

bool SwarmMember::telemetry_alive(double timeout_s) const {
    return seconds_since_last_telemetry() < timeout_s;
}

bool SwarmMember::wait_until_ready(int timeout_sec)
{
    auto t0 = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - t0 < std::chrono::seconds(timeout_sec)) {
        if (!_system || !_system->is_connected()) {
            std::this_thread::sleep_for(500ms);
            continue;
        }

        bool pos_valid =
            std::isfinite(_current_ned.x()) &&
            std::isfinite(_current_ned.y()) &&
            std::isfinite(_current_ned.z());

        if (_telemetry->health_all_ok() || pos_valid) {
            return true;
        }
        std::this_thread::sleep_for(500ms);
    }

    std::cerr << "[İHA " << _id << "] Ready timeout.\n";
    return false;
}

bool SwarmMember::_prime_offboard_stream(int repeat, int delay_ms)
{
    Offboard::PositionNedYaw sp{};
    sp.north_m = static_cast<float>(_current_ned.x());
    sp.east_m  = static_cast<float>(_current_ned.y());
    sp.down_m  = static_cast<float>(_current_ned.z());
    sp.yaw_deg = _target_yaw_deg;

    for (int i = 0; i < repeat; ++i) {
        auto r = _offboard->set_position_ned(sp);
        if (r != Offboard::Result::Success) {
            std::cerr << "[İHA " << _id << "] set_position_ned hatası, code="
                      << offboard_code(r) << "\n";
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
    }
    return true;
}

bool SwarmMember::start_offboard()
{
    if (!_offboard || !_telemetry) {
        std::cerr << "[İHA " << _id << "] OFFBOARD hatası: plugin yok\n";
        _state = State::ERROR;
        return false;
    }

    if (!_prime_offboard_stream(40, 50)) { _state = State::ERROR; return false; }

    auto r = _offboard->start();
    if (r == Offboard::Result::Success) {
        _state = State::OFFBOARD;
        std::cout << "[İHA " << _id << "] OFFBOARD aktif.\n";
        return true;
    }

    std::cerr << "[İHA " << _id << "] OFFBOARD ilk deneme hatası, code="
              << offboard_code(r) << "\n";

    if (!_prime_offboard_stream(30, 50)) { _state = State::ERROR; return false; }

    r = _offboard->start();
    if (r != Offboard::Result::Success) {
        std::cerr << "[İHA " << _id << "] OFFBOARD hatası, code="
                  << offboard_code(r) << "\n";
        _state = State::ERROR;
        return false;
    }

    _state = State::OFFBOARD;
    std::cout << "[İHA " << _id << "] OFFBOARD aktif.\n";
    return true;
}

bool SwarmMember::takeoff(float altitude_m)
{
    if (!wait_until_ready(60)) {
        std::cerr << "[İHA " << _id << "] Hazır değil, takeoff iptal.\n";
        return false;
    }

    std::this_thread::sleep_for(1s);

    bool armed = false;
    for (int retry = 0; retry < 5; ++retry) {
        auto r = _action->arm();
        if (r == Action::Result::Success) { armed = true; break; }
        std::cerr << "[İHA " << _id << "] Arm retry " << retry
                  << ", code=" << action_code(r) << "\n";
        std::this_thread::sleep_for(2s);
    }

    if (!armed) {
        std::cerr << "[İHA " << _id << "] Arm başarısız.\n";
        _state = State::ERROR;
        return false;
    }

    _state = State::ARMED;
    _action->set_takeoff_altitude(altitude_m);

    bool took_off = false;
    for (int retry = 0; retry < 3; ++retry) {
        auto r = _action->takeoff();
        if (r == Action::Result::Success) { took_off = true; break; }
        std::cerr << "[İHA " << _id << "] Takeoff retry " << retry
                  << ", code=" << action_code(r) << "\n";
        std::this_thread::sleep_for(2s);
    }

    if (!took_off) {
        std::cerr << "[İHA " << _id << "] Takeoff başarısız.\n";
        _state = State::ERROR;
        return false;
    }

    float target_down = -altitude_m * 0.35f;
    auto t0 = std::chrono::steady_clock::now();

    while (std::chrono::steady_clock::now() - t0 < 25s) {
        if (_current_ned.z() < target_down) {
            std::cout << "[İHA " << _id << "] İrtifa OK: " << -_current_ned.z() << "m\n";
            std::this_thread::sleep_for(500ms);
            return start_offboard();
        }
        std::this_thread::sleep_for(300ms);
    }

    std::cerr << "[İHA " << _id << "] Takeoff timeout, offboard deneniyor z="
              << _current_ned.z() << "\n";
    return start_offboard();
}

bool SwarmMember::arm_and_takeoff(float altitude_m) { return takeoff(altitude_m); }

void SwarmMember::update_target(const Eigen::Vector3d& ned_pos, float yaw_deg)
{
    _target_ned     = ned_pos;
    _target_yaw_deg = yaw_deg;

    if (_state != State::OFFBOARD) return;

    Offboard::PositionNedYaw sp{};
    sp.north_m = static_cast<float>(ned_pos.x());
    sp.east_m  = static_cast<float>(ned_pos.y());
    sp.down_m  = static_cast<float>(ned_pos.z());
    sp.yaw_deg = yaw_deg;

    auto r = _offboard->set_position_ned(sp);
    if (r != Offboard::Result::Success) {
        std::cerr << "[İHA " << _id << "] update_target setpoint hatası, code="
                  << offboard_code(r) << "\n";
    }
}

bool SwarmMember::land()
{
    if (_state == State::OFFBOARD) _offboard->stop();

    auto r = _action->land();
    if (r != Action::Result::Success) {
        std::cerr << "[İHA " << _id << "] Land hatası, code="
                  << action_code(r) << "\n";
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

void SwarmMember::trigger_failsafe()
{
    std::cerr << "[İHA " << _id << "] FAILSAFE TETİKLENDİ\n";
    if (_state == State::OFFBOARD) {
        _offboard->stop();   // offboard'tan çık -> PX4 kendi failsafe'ine düşebilir
    }
    // RTL dene, olmazsa Land
    if (!return_to_launch()) {
        _action->land();
        _state = State::LANDING;
    }
}

bool SwarmMember::return_to_launch()
{
    auto r = _action->return_to_launch();
    if (r == Action::Result::Success) {
        std::cerr << "[İHA " << _id << "] RTL başladı\n";
        _state = State::LANDING;
        return true;
    }
    std::cerr << "[İHA " << _id << "] RTL başarısız, code="
              << action_code(r) << "\n";
    return false;
}

bool SwarmMember::separate_and_land(const Eigen::Vector3d& lz_ned, float wait_s)
{
    // Bu drone artık SADECE bu thread tarafından sürülür.
    set_owned_by_thread(true);

    const float CLEARANCE_M = 5.0f;
    float clearance_down = _current_ned.z() - CLEARANCE_M;

    std::cout << "[İHA " << _id << "] SEP FAZ1: Guvenli irtifa z_hedef="
              << clearance_down << "\n";
    {
        auto t0 = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - t0 < 15s) {
            Eigen::Vector3d climb_target = _current_ned;
            climb_target.z() = clearance_down;
            update_target(climb_target, _target_yaw_deg);
            if (_current_ned.z() < clearance_down + 0.3f) {
                std::cout << "[İHA " << _id << "] SEP FAZ1 OK\n";
                break;
            }
            std::this_thread::sleep_for(150ms);
        }
    }

    {
        Eigen::Vector3d lateral_target = lz_ned;
        lateral_target.z() = clearance_down;
        std::cout << "[İHA " << _id << "] SEP FAZ2: Pad ustune ("
                  << lz_ned.x() << "," << lz_ned.y() << ")\n";
        auto t2 = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - t2 < 60s) {
            update_target(lateral_target, _target_yaw_deg);
            Eigen::Vector3d d = lz_ned - _current_ned; d.z() = 0.0;
            if (d.norm() < 0.3f) { std::cout << "[İHA " << _id << "] SEP FAZ2 OK\n"; break; }
            std::this_thread::sleep_for(100ms);
        }
        std::this_thread::sleep_for(1s);
    }

    {
        Eigen::Vector3d low_target = lz_ned; low_target.z() = -2.0f;
        std::cout << "[İHA " << _id << "] SEP FAZ3: Alcak hover 2m\n";
        auto t3 = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - t3 < 15s) {
            update_target(low_target, _target_yaw_deg);
            if (_current_ned.z() > -2.5f) { std::cout << "[İHA " << _id << "] SEP FAZ3 OK\n"; break; }
            std::this_thread::sleep_for(150ms);
        }
        std::this_thread::sleep_for(500ms);
    }

    std::cout << "[İHA " << _id << "] SEP FAZ4: Inis\n";
    land();

    std::cout << "[İHA " << _id << "] SEP FAZ5: Yerde " << wait_s << "s bekleniyor\n";
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(wait_s * 1000)));

    std::cout << "[İHA " << _id << "] SEP FAZ6: Disarm\n";
    _action->disarm();
    std::this_thread::sleep_for(3s);

    std::cout << "[İHA " << _id << "] SEP FAZ7: Health check\n";
    {
        auto t0 = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - t0 < 30s) {
            if (_telemetry->health_all_ok()) break;
            std::this_thread::sleep_for(500ms);
        }
    }

    bool armed = false;
    for (int retry = 0; retry < 8; ++retry) {
        auto r = _action->arm();
        if (r == Action::Result::Success) { armed = true; break; }
        std::cerr << "[İHA " << _id << "] Re-arm retry " << retry
                  << ", code=" << action_code(r) << "\n";
        std::this_thread::sleep_for(2s);
        if (retry == 4) _prime_offboard_stream(10, 100);
    }

    if (!armed) {
        std::cerr << "[İHA " << _id << "] Re-arm başarısız.\n";
        _state = State::ERROR;
        set_owned_by_thread(false);
        return false;
    }
    _state = State::ARMED;

    std::cout << "[İHA " << _id << "] SEP FAZ8: Kalkis " << _takeoff_alt_m << "m\n";
    _action->set_takeoff_altitude(_takeoff_alt_m);
    for (int retry = 0; retry < 3; ++retry) {
        auto r = _action->takeoff();
        if (r == Action::Result::Success) break;
        std::cerr << "[İHA " << _id << "] Re-takeoff retry " << retry << "\n";
        std::this_thread::sleep_for(2s);
    }

    float tgt_down = -_takeoff_alt_m * 0.35f;
    auto t1 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t1 < 20s) {
        if (_current_ned.z() < tgt_down) break;
        std::this_thread::sleep_for(300ms);
    }

    return start_offboard();
    // NOT: ownership rejoin_swarm sonrası commander tarafından bırakılır.
}

bool SwarmMember::rejoin_swarm(const Eigen::Vector3d& swarm_center, float alt_m)
{
    Eigen::Vector3d target = swarm_center;
    target.z() = -alt_m;

    auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::steady_clock::now() - t0 < 30s) {
        update_target(target, _target_yaw_deg);
        if ((_current_ned - target).norm() < 1.5f) {
            set_owned_by_thread(false);  // kontrolü commander'a iade et
            return true;
        }
        std::this_thread::sleep_for(200ms);
    }
    set_owned_by_thread(false);
    return false;
}

bool SwarmMember::is_airborne() const {
    return _state == State::OFFBOARD || _state == State::ARMED;
}

Eigen::Vector3d SwarmMember::get_position_ned() const { return _current_ned; }

double SwarmMember::distance_to_target() const { return (_current_ned - _target_ned).norm(); }

bool SwarmMember::is_at_target(double threshold_m) const { return distance_to_target() < threshold_m; }

void SwarmMember::emergency_disarm()
{
    if (_state == State::OFFBOARD) _offboard->stop();
    _action->disarm();
    _state = State::IDLE;
    std::cerr << "[İHA " << _id << "] ACİL DISARM!\n";
}