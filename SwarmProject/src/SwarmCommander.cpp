#include "SwarmCommander.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>

using namespace Teknofest;
using namespace Eigen;

SwarmCommander::SwarmCommander() {}

void SwarmCommander::add_member(std::shared_ptr<SwarmMember> m) {
    _members.push_back(m);
}

void SwarmCommander::load_qr_map(const std::map<int, QRData>& qr_map) {
    _qr_map = qr_map;
    log("QR haritası yüklendi: " + std::to_string(qr_map.size()) + " nokta");
}

void SwarmCommander::register_landing_zone(const LandingZone& zone) {
    _landing_zones.push_back(zone);
    log("İniş alanı kaydedildi: " + zone.color);
}

void SwarmCommander::start_mission(int first_qr_id, int team_id, float alt_m) {
    _current_qr_id = first_qr_id;
    _team_id       = team_id;
    _takeoff_alt   = alt_m;
    _state.centroid.z() = -alt_m;
    _nav_target = _state.centroid;
    transition(MissionPhase::TAKEOFF);
    log("Görev başlatıldı. İlk QR=" + std::to_string(first_qr_id));
}

void SwarmCommander::on_qr_detected(const QRData& data) {
    if (data.team_id != _team_id) return;
    if (data.qr_id != _current_qr_id) return;
    if (_qr_fresh) return;
    _pending_qr = data;
    _qr_fresh   = true;
    log("QR okundu: id=" + std::to_string(data.qr_id) +
        " sonraki=" + std::to_string(data.next_qr_id));
}

void SwarmCommander::tick() {
    if (_members.empty()) return;

    _phase_timer += 0.05f;

    switch (_phase) {
        case MissionPhase::IDLE:              tick_idle();             break;
        case MissionPhase::TAKEOFF:           tick_takeoff();          break;
        case MissionPhase::NAVIGATE_TO_QR:    tick_navigate();         break;
        case MissionPhase::AT_QR:             tick_at_qr();            break;
        case MissionPhase::WAIT_AT_QR:        tick_wait();             break;
        case MissionPhase::FORMATION_CHANGE:  tick_formation_change(); break;
        case MissionPhase::ALTITUDE_CHANGE:   tick_altitude_change();  break;
        case MissionPhase::MANEUVER:          tick_maneuver();         break;
        case MissionPhase::DRONE_SEPARATION:  tick_separation();       break;
        case MissionPhase::RETURN_HOME:       tick_return_home();      break;
        case MissionPhase::LAND:              tick_land();             break;
        case MissionPhase::COMPLETE:          break;
        default:                              break;
    }
}

void SwarmCommander::tick_idle() {}

void SwarmCommander::tick_takeoff() {
    if (_phase_timer < 0.1f) {
        log("Kalkış başlıyor (" + std::to_string(_takeoff_alt) + "m)");

        std::vector<std::thread> threads;
        for (auto& m : _members) {
            threads.emplace_back([&m, this]() {
                m->takeoff(_takeoff_alt);
            });
        }
        for (auto& t : threads) t.join();

        auto p0 = _members[0]->get_position_ned();
        _state.centroid = {p0.x(), p0.y(), -_takeoff_alt};

        log("Kalkış tamamlandı, navigasyona geçiliyor");
        if (_qr_map.count(_current_qr_id)) {
            _nav_target = _qr_map.at(_current_qr_id).position_ned;
            _nav_target.z() = _state.centroid.z();
            float bearing = bearing_to(_state.centroid, _nav_target);
            _state.yaw = bearing;
        }
        transition(MissionPhase::NAVIGATE_TO_QR);
    }
}

void SwarmCommander::tick_navigate() {
    std::cout << "[NAV] centroid=(" << _state.centroid.x() << ","
              << _state.centroid.y() << ") target=("
              << _nav_target.x() << "," << _nav_target.y()
              << ") dist=" << (_nav_target - _state.centroid).head<2>().norm() << "\n";

    _state.yaw = bearing_to(_state.centroid, _nav_target);

    bool arrived = step_centroid_toward(_nav_target);
    push_setpoints();

    if (arrived) {
        log("QR " + std::to_string(_current_qr_id) + " noktasına ulaşıldı");
        _state.pitch_maneuver = 0.0f;
        _state.roll_maneuver  = 0.0f;
        transition(MissionPhase::AT_QR);
    }
}

void SwarmCommander::tick_at_qr() {
    push_setpoints();

    if (!_qr_fresh) {
        if (_phase_timer > 8.0f) {
            auto it = _qr_map.find(_current_qr_id);
            if (it != _qr_map.end()) {
                std::cerr << "[Commander] QR " << _current_qr_id
                          << " kamera ile okunamadi (8s timeout)"
                          << " -> haritadaki veri kullaniliyor\n";
                _pending_qr = it->second;
                _qr_fresh   = true;
            } else {
                std::cerr << "[Commander] QR " << _current_qr_id
                          << " haritada bulunamadi, bekleniyor...\n";
                return;
            }
        } else {
            return;
        }
    }

    const QRData& qr = _pending_qr;

    if (qr.formation_active) {
        _state.formation = qr.new_formation;
        _state.gap       = qr.formation_gap;
        log("Formasyon değişti: " + std::to_string((int)qr.new_formation));
        transition(MissionPhase::FORMATION_CHANGE, 3.0f);
    } else if (qr.maneuver_active) {
        _state.pitch_maneuver = qr.maneuver_pitch_deg;
        _state.roll_maneuver  = qr.maneuver_roll_deg;
        log("Manevra: pitch=" + std::to_string(qr.maneuver_pitch_deg) +
            " roll=" + std::to_string(qr.maneuver_roll_deg));
        transition(MissionPhase::MANEUVER, 3.0f);
    } else if (qr.altitude_active) {
        transition(MissionPhase::ALTITUDE_CHANGE, 5.0f);
    } else if (qr.wait_seconds > 0) {
        transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
    } else if (qr.separation_active) {
        transition(MissionPhase::DRONE_SEPARATION);
    } else {
        advance_to_next_qr();
    }
    _qr_fresh = false;
}

void SwarmCommander::tick_wait() {
    push_setpoints();
    if (_phase_timer >= _phase_duration) {
        log("Bekleme tamamlandı");
        const QRData& qr = _pending_qr;
        if (qr.separation_active) {
            transition(MissionPhase::DRONE_SEPARATION);
        } else {
            advance_to_next_qr();
        }
    }
}

void SwarmCommander::tick_formation_change() {
    push_setpoints();
    if (_phase_timer >= _phase_duration) {
        log("Formasyon değişimi tamamlandı");
        const QRData& qr = _pending_qr;
        if (qr.maneuver_active) {
            _state.pitch_maneuver = qr.maneuver_pitch_deg;
            _state.roll_maneuver  = qr.maneuver_roll_deg;
            transition(MissionPhase::MANEUVER, 3.0f);
        } else if (qr.altitude_active) {
            transition(MissionPhase::ALTITUDE_CHANGE, 5.0f);
        } else if (qr.wait_seconds > 0) {
            transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        } else if (qr.separation_active) {
            transition(MissionPhase::DRONE_SEPARATION);
        } else {
            advance_to_next_qr();
        }
    }
}

void SwarmCommander::tick_altitude_change() {
    const QRData& qr = _pending_qr;
    float target_down  = -qr.new_altitude_m;
    float current_down = _state.centroid.z();
    float step = (target_down - current_down) * 0.05f;
    _state.centroid.z() += step;

    push_setpoints();

    if (std::abs(_state.centroid.z() - target_down) < 0.2f || _phase_timer >= _phase_duration) {
        _state.centroid.z() = target_down;
        log("İrtifa değişimi tamamlandı: " + std::to_string(qr.new_altitude_m) + "m");
        if (qr.wait_seconds > 0) {
            transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        } else if (qr.separation_active) {
            transition(MissionPhase::DRONE_SEPARATION);
        } else {
            advance_to_next_qr();
        }
    }
}

void SwarmCommander::tick_maneuver() {
    push_setpoints();
    if (_phase_timer >= _phase_duration) {
        log("Manevra tamamlandı");
        _state.pitch_maneuver = 0.0f;
        _state.roll_maneuver  = 0.0f;
        const QRData& qr = _pending_qr;
        if (qr.altitude_active) {
            transition(MissionPhase::ALTITUDE_CHANGE, 5.0f);
        } else if (qr.wait_seconds > 0) {
            transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        } else if (qr.separation_active) {
            transition(MissionPhase::DRONE_SEPARATION);
        } else {
            advance_to_next_qr();
        }
    }
}

void SwarmCommander::tick_separation() {
    if (!_separation_started) {
        _separation_started = true;
        const QRData& qr = _pending_qr;
        int sep_id = qr.leave_drone_id;
        _separating_id = sep_id;

        std::shared_ptr<SwarmMember> sep_member = nullptr;
        for (auto& m : _members) {
            if (m->get_id() == sep_id) { sep_member = m; break; }
        }
        if (!sep_member) {
            log("HATA: Ayrılacak drone bulunamadı id=" + std::to_string(sep_id));
            advance_to_next_qr();
            return;
        }

        Eigen::Vector3d lz = find_landing_zone(qr.landing_color);

        std::cerr << "\n[SEP] ===== DRONE SEPARATION BAŞLADI =====\n"
                  << "[SEP] Ayrılacak Drone ID: " << sep_id << "\n"
                  << "[SEP] Landing Color: " << qr.landing_color << "\n"
                  << "[SEP] Landing Zone: (" << lz.x() << ", " << lz.y() << ", " << lz.z() << ")\n"
                  << "[SEP] Drone Mevcut Pos: (" << sep_member->get_position_ned().x() << ", "
                  << sep_member->get_position_ned().y() << ", " << sep_member->get_position_ned().z() << ")\n"
                  << "[SEP] Mesafe: " << (sep_member->get_position_ned() - lz).norm() << " m\n"
                  << "[SEP] Bekleme Süresi: " << qr.separation_wait_s << " s\n"
                  << "[SEP] ====================================\n\n";

        _waiting_rejoin = true;
        std::thread([sep_member, lz, qr, this]() {
            sep_member->_takeoff_alt_m = _takeoff_alt;
            sep_member->separate_and_land(lz, qr.separation_wait_s);
            Eigen::Vector3d rejoin_pos = _state.centroid;
            sep_member->rejoin_swarm(rejoin_pos, _takeoff_alt);
            _waiting_rejoin = false;
            log("Drone " + std::to_string(sep_member->get_id()) + " sürüye katıldı");
        }).detach();
    }

    push_setpoints();

    if (!_waiting_rejoin && _phase_timer > 2.0f) {
        _separation_started = false;
        advance_to_next_qr();
    }
}

void SwarmCommander::tick_return_home() {
    Eigen::Vector3d home{0, 0, _state.centroid.z()};
    _state.yaw = bearing_to(_state.centroid, home);
    bool arrived = step_centroid_toward(home);
    push_setpoints();
    if (arrived) {
        log("Home konumuna ulaşıldı, iniş başlıyor");
        transition(MissionPhase::LAND);
    }
}

void SwarmCommander::tick_land() {
    if (_phase_timer < 0.1f) {
        double target_down = 0.0;
        _state.centroid.z() = std::min(_state.centroid.z() + 0.1, target_down);
        push_setpoints();
        if (_state.centroid.z() >= -0.5f) {
            for (auto& m : _members) m->land();
            transition(MissionPhase::COMPLETE);
            log("Görev TAMAMLANDI");
        }
    } else {
        _state.centroid.z() += 0.05f;
        if (_state.centroid.z() >= -0.5f) {
            for (auto& m : _members) m->land();
            transition(MissionPhase::COMPLETE);
            log("Görev TAMAMLANDI");
        }
        push_setpoints();
    }
}

void SwarmCommander::joystick_move(float pitch_d, float roll_d,
                                   float throttle_d, float yaw_d) {
    float yaw_rad = _state.yaw * MathUtils::DEG_TO_RAD;
    _state.centroid.x() += pitch_d * std::cos(yaw_rad) - roll_d * std::sin(yaw_rad);
    _state.centroid.y() += pitch_d * std::sin(yaw_rad) + roll_d * std::cos(yaw_rad);
    _state.centroid.z() -= throttle_d;
    _state.yaw          += yaw_d;
    push_setpoints();
}

void SwarmCommander::joystick_set_formation(FormationType f) {
    _state.formation = f;
    log("Joystick formasyon: " + std::to_string((int)f));
    push_setpoints();
}

void SwarmCommander::push_setpoints() {
    auto offsets = get_formation_offsets(_state.formation);
    Matrix3d R   = get_rotation_matrix();

    for (size_t i = 0; i < _members.size(); ++i) {
        if (!_members[i]->is_airborne() && _phase != MissionPhase::TAKEOFF) {
            continue;
        }
        if (_waiting_rejoin && _members[i]->get_id() == _separating_id) {
            continue;
        }
        Eigen::Vector3d offset = (i < offsets.size()) ? offsets[i] : Vector3d::Zero();
        Eigen::Vector3d target = _state.centroid + R * offset;
        _members[i]->update_target(target, _state.yaw);
    }
}

std::vector<Eigen::Vector3d> SwarmCommander::get_formation_offsets(FormationType type) {
    std::vector<Eigen::Vector3d> o;
    float g = _state.gap;
    int   n = static_cast<int>(_members.size());

    switch (type) {
        case FormationType::OKBASI:
            o.push_back({0.0f, 0.0f, 0.0f});
            for (int i = 1; i < n; ++i) {
                float row  = std::ceil(i / 2.0f);
                float side = (i % 2 == 1) ? -1.0f : 1.0f;
                o.push_back({-row * g, side * g, 0.0f});
            }
            break;

        case FormationType::V_TIPI:
            o.push_back({0.0f, 0.0f, 0.0f});
            for (int i = 1; i < n; ++i) {
                float row  = std::ceil(i / 2.0f);
                float side = (i % 2 == 1) ? -1.0f : 1.0f;
                o.push_back({-row * g, side * g, 0.0f});
            }
            break;

        case FormationType::CIZGI: {
            // Çarpışma önleme: minimum 6m güvenli mesafe
            float safe_g = std::max(g, 6.0f);
            o.push_back({0.0f,       0.0f, 0.0f});   // drone0: merkez
            o.push_back({0.0f, -safe_g,    0.0f});   // drone1: sol
            o.push_back({0.0f, +safe_g,    0.0f});   // drone2: sağ
            break;
        }

        default:
            for (int i = 0; i < n; ++i) o.push_back({0.0f, 0.0f, 0.0f});
            break;
    }
    return o;
}


Matrix3d SwarmCommander::get_rotation_matrix() const {
    double r = _state.roll_maneuver  * MathUtils::DEG_TO_RAD;
    double p = _state.pitch_maneuver * MathUtils::DEG_TO_RAD;
    double y = _state.yaw            * MathUtils::DEG_TO_RAD;

    AngleAxisd Yaw  (+y, Vector3d::UnitZ());   // NED: saat yönü = -Z
    AngleAxisd Pitch( p, Vector3d::UnitY());
    AngleAxisd Roll ( r, Vector3d::UnitX());
    return (Yaw * Pitch * Roll).toRotationMatrix();
}

bool SwarmCommander::step_centroid_toward(const Eigen::Vector3d& target) {
    Vector3d diff = target - _state.centroid;
    diff.z() = 0;
    float dist = diff.norm();
    if (dist < 0.3f) return true;
    float step = std::min(std::min(_nav_speed * 0.05f, 0.08f), dist);
    _state.centroid += diff.normalized() * step;
    return false;
}

float SwarmCommander::bearing_to(const Eigen::Vector3d& from,
                                  const Eigen::Vector3d& to) const {
    float dn = static_cast<float>(to.x() - from.x());   // North farkı
    float de = static_cast<float>(to.y() - from.y());   // East farkı
    float bearing_deg = std::atan2(de, dn) * static_cast<float>(MathUtils::RAD_TO_DEG);
    if (bearing_deg < 0.0f) bearing_deg += 360.0f;
    return bearing_deg;
}

Eigen::Vector3d SwarmCommander::find_landing_zone(const std::string& color) const {
    for (const auto& lz : _landing_zones) {
        if (lz.color == color) {
            return lz.position_ned;
        }
    }
    std::cerr << "[Commander] UYARI: Landing zone bulunamadi for color=" << color
              << ", fallback kullaniliyor\n";
    return _state.centroid + Vector3d(10, 0, 0);
}

void SwarmCommander::advance_to_next_qr() {
    int next = _pending_qr.next_qr_id;
    if (next == 0) {
        log("Son QR tamamlandı → Eve dönüş");
        transition(MissionPhase::RETURN_HOME);
        return;
    }
    _current_qr_id = next;
    if (_qr_map.count(next)) {
        _nav_target = _qr_map.at(next).position_ned;
        _nav_target.z() = _state.centroid.z();
        _state.yaw = bearing_to(_state.centroid, _nav_target);
        log("Sonraki QR: " + std::to_string(next));
    }
    transition(MissionPhase::NAVIGATE_TO_QR);
}

void SwarmCommander::transition(MissionPhase next, float duration_s) {
    if (next == MissionPhase::DRONE_SEPARATION) {
        _separation_started = false;
    }
    _phase          = next;
    _phase_timer    = 0.0f;
    _phase_duration = duration_s;
}

void SwarmCommander::log(const std::string& msg) const {
    std::cout << "[Commander] " << msg << std::endl;
}