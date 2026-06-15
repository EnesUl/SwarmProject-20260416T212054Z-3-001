#include "SwarmCommander.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>
#include <algorithm>

using namespace Teknofest;
using namespace Eigen;

SwarmCommander::SwarmCommander() : _cfg() {}
SwarmCommander::SwarmCommander(const SwarmConfig& cfg) : _cfg(cfg) {}

void SwarmCommander::add_member(std::shared_ptr<SwarmMember> m) { _members.push_back(m); }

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

void SwarmCommander::request_abort(const std::string& reason) {
    if (_phase == MissionPhase::ABORT || _phase == MissionPhase::COMPLETE) return;
    log("ABORT istendi: " + reason);
    transition(MissionPhase::ABORT);
}

void SwarmCommander::operator_confirm_continue() {
    _operator_confirmed = true;
    log("Operatör 'devam' onayı verdi.");
}

// ── Failsafe gözcüsü: herhangi bir drone telemetriyi kaybederse abort ──
bool SwarmCommander::check_telemetry_health() {
    for (auto& m : _members) {
        if (!m->is_airborne()) continue;
        if (m->is_owned_by_thread()) continue; // ayrılma thread'i kendi yönetir
        if (!m->telemetry_alive(_cfg.telemetry_loss_timeout_s)) {
            log("Drone " + std::to_string(m->get_id()) +
                " telemetri kaybı (" +
                std::to_string(m->seconds_since_last_telemetry()) + "s)");
            return false;
        }
    }
    return true;
}

void SwarmCommander::tick(float dt) {
    if (_members.empty()) return;
    _last_dt = (dt > 1e-4f) ? dt : _cfg.nav_speed_mps > 0 ? 0.05f : 0.05f;
    if (dt > 1e-4f) _last_dt = dt;
    _phase_timer += _last_dt;

    // Failsafe kontrolü (abort/complete dışı her fazda)
    if (_phase != MissionPhase::ABORT && _phase != MissionPhase::COMPLETE &&
        _phase != MissionPhase::IDLE && _phase != MissionPhase::TAKEOFF) {
        if (!check_telemetry_health()) {
            request_abort("telemetri kaybı");
        }
    }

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
        case MissionPhase::ABORT:             tick_abort();            break;
        case MissionPhase::COMPLETE:          break;
        default: break;
    }
}

void SwarmCommander::tick_idle() {}

void SwarmCommander::tick_takeoff() {
    if (_phase_timer < 0.1f) {
        log("Kalkış başlıyor (" + std::to_string(_takeoff_alt) + "m)");

        std::vector<std::thread> threads;
        for (auto& m : _members)
            threads.emplace_back([&m, this]() { m->takeoff(_takeoff_alt); });
        for (auto& t : threads) t.join();

        auto p0 = _members[0]->get_position_ned();
        _state.centroid = {p0.x(), p0.y(), -_takeoff_alt};

        log("Kalkış tamamlandı, navigasyona geçiliyor");
        if (_qr_map.count(_current_qr_id)) {
            _nav_target = _qr_map.at(_current_qr_id).position_ned;
            _nav_target.z() = _state.centroid.z();
            float bearing = bearing_to(_state.centroid, _nav_target);
            _state.yaw = bearing;
            _yaw_cmd   = bearing;
        }
        transition(MissionPhase::NAVIGATE_TO_QR);
    }
}

void SwarmCommander::tick_navigate() {
    _yaw_cmd = bearing_to(_state.centroid, _nav_target);
    slew_yaw_toward(_yaw_cmd);

    bool arrived = step_centroid_toward(_nav_target);
    push_setpoints();

    if (arrived) {
        log("QR " + std::to_string(_current_qr_id) + " noktasına ulaşıldı");
        _pitch_man_cmd = 0.0f; _roll_man_cmd = 0.0f;
        transition(MissionPhase::AT_QR);
    }
}

void SwarmCommander::tick_at_qr() {
    slew_maneuver_toward(0.0f, 0.0f);
    push_setpoints();

    if (!_qr_fresh) {
        // QR henüz okunmadı: zaman aşımına kadar okumayı bekle.
        if (_phase_timer <= _cfg.qr_read_timeout_s) return;

        // Zaman aşıldı -> seçilen davranışı uygula.
        switch (_cfg.qr_fail_action) {
        case QrFailAction::MAP_FALLBACK: {  // SADECE DEBUG
            auto it = _qr_map.find(_current_qr_id);
            if (it != _qr_map.end()) {
                std::cerr << "[Commander] (DEBUG) QR " << _current_qr_id
                          << " okunamadi -> HARITA verisi\n";
                _pending_qr = it->second; _qr_fresh = true;
            } else { return; }
            break;
        }
        case QrFailAction::HOLD_RETRY:
            if (_qr_retry_count < _cfg.qr_max_retry) {
                _qr_retry_count++; _phase_timer = 0.0f;
                log("QR " + std::to_string(_current_qr_id) +
                    " okunamadi -> HOLD tekrar " + std::to_string(_qr_retry_count));
            } else {
                request_abort("QR " + std::to_string(_current_qr_id) + " HOLD sonrasi okunamadi");
            }
            return;
        case QrFailAction::DESCEND_RETRY:
            if (_qr_retry_count < _cfg.qr_max_retry) {
                _qr_retry_count++;
                float new_alt = std::max(static_cast<float>(-_state.centroid.z()) - _cfg.qr_descend_step_m,
                         _cfg.qr_descend_min_alt_m);
                _state.centroid.z() = -new_alt; _phase_timer = 0.0f;
                log("QR " + std::to_string(_current_qr_id) +
                    " okunamadi -> ALCAL " + std::to_string(new_alt) + "m");
            } else {
                request_abort("QR " + std::to_string(_current_qr_id) + " DESCEND sonrasi okunamadi");
            }
            return;
        case QrFailAction::OPERATOR:
            if (_operator_confirmed) {
                auto it = _qr_map.find(_current_qr_id);
                if (it != _qr_map.end()) {
                    log("Operatör onayı -> QR " + std::to_string(_current_qr_id) + " devam");
                    _pending_qr = it->second; _qr_fresh = true; _operator_confirmed = false;
                } else { return; }
            } else {
                if (((int)_phase_timer) % 3 == 0)
                    log("QR " + std::to_string(_current_qr_id) +
                        " okunamadi -> OPERATÖR onayı bekleniyor ('c'+Enter)");
                return;
            }
            break;
        case QrFailAction::ABORT:
        default:
            request_abort("QR " + std::to_string(_current_qr_id) + " okunamadi (ABORT)");
            return;
        }
    }
    _qr_retry_count = 0;  // QR okundu, sonraki için sıfırla

    const QRData& qr = _pending_qr;
    if (qr.formation_active) {
        _state.formation = qr.new_formation;
        _state.gap       = std::max(qr.formation_gap, _cfg.min_formation_gap_m);
        log("Formasyon değişti: " + std::to_string((int)qr.new_formation));
        transition(MissionPhase::FORMATION_CHANGE, 3.5f);
    } else if (qr.maneuver_active) {
        _pitch_man_cmd = qr.maneuver_pitch_deg;
        _roll_man_cmd  = qr.maneuver_roll_deg;
        log("Manevra hedef: pitch=" + std::to_string(qr.maneuver_pitch_deg) +
            " roll=" + std::to_string(qr.maneuver_roll_deg));
        transition(MissionPhase::MANEUVER, 4.0f);
    } else if (qr.altitude_active) {
        transition(MissionPhase::ALTITUDE_CHANGE, 6.0f);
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
        if (qr.separation_active) transition(MissionPhase::DRONE_SEPARATION);
        else advance_to_next_qr();
    }
}

void SwarmCommander::tick_formation_change() {
    push_setpoints();
    if (_phase_timer >= _phase_duration) {
        log("Formasyon değişimi tamamlandı");
        const QRData& qr = _pending_qr;
        if (qr.maneuver_active) {
            _pitch_man_cmd = qr.maneuver_pitch_deg;
            _roll_man_cmd  = qr.maneuver_roll_deg;
            transition(MissionPhase::MANEUVER, 4.0f);
        } else if (qr.altitude_active) transition(MissionPhase::ALTITUDE_CHANGE, 6.0f);
        else if (qr.wait_seconds > 0)  transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        else if (qr.separation_active) transition(MissionPhase::DRONE_SEPARATION);
        else advance_to_next_qr();
    }
}

void SwarmCommander::tick_altitude_change() {
    const QRData& qr = _pending_qr;
    float target_down  = -qr.new_altitude_m;
    float current_down = _state.centroid.z();
    // dt-tabanlı, hız sınırlı dikey hareket
    float max_step = _cfg.max_climb_mps * _last_dt;
    float diff = target_down - current_down;
    float step = std::clamp(diff, -max_step, max_step);
    _state.centroid.z() += step;

    push_setpoints();

    if (std::abs(_state.centroid.z() - target_down) < 0.2f ||
        _phase_timer >= _phase_duration) {
        _state.centroid.z() = target_down;
        log("İrtifa değişimi tamamlandı: " + std::to_string(qr.new_altitude_m) + "m");
        if (qr.wait_seconds > 0)       transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        else if (qr.separation_active) transition(MissionPhase::DRONE_SEPARATION);
        else advance_to_next_qr();
    }
}

void SwarmCommander::tick_maneuver() {
    slew_maneuver_toward(_pitch_man_cmd, _roll_man_cmd);
    push_setpoints();
    if (_phase_timer >= _phase_duration) {
        log("Manevra tamamlandı");
        _pitch_man_cmd = 0.0f; _roll_man_cmd = 0.0f;
        // manevradan düz pozisyona da yumuşak dön
        const QRData& qr = _pending_qr;
        if (qr.altitude_active)        transition(MissionPhase::ALTITUDE_CHANGE, 6.0f);
        else if (qr.wait_seconds > 0)  transition(MissionPhase::WAIT_AT_QR, qr.wait_seconds);
        else if (qr.separation_active) transition(MissionPhase::DRONE_SEPARATION);
        else advance_to_next_qr();
    }
}

void SwarmCommander::tick_separation() {
    if (!_separation_started) {
        _separation_started = true;
        const QRData& qr = _pending_qr;
        int sep_id = qr.leave_drone_id;
        _separating_id = sep_id;

        std::shared_ptr<SwarmMember> sep_member = nullptr;
        for (auto& m : _members)
            if (m->get_id() == sep_id) { sep_member = m; break; }

        if (!sep_member) {
            log("HATA: Ayrılacak drone bulunamadı id=" + std::to_string(sep_id));
            advance_to_next_qr();
            return;
        }

        Eigen::Vector3d lz = find_landing_zone(qr.landing_color);
        std::cerr << "[SEP] Drone " << sep_id << " -> " << qr.landing_color
                  << " (" << lz.x() << "," << lz.y() << ")\n";

        _waiting_rejoin = true;
        std::thread([sep_member, lz, qr, this]() {
            sep_member->_takeoff_alt_m = _takeoff_alt;
            sep_member->separate_and_land(lz, qr.separation_wait_s);
            sep_member->rejoin_swarm(_state.centroid, _takeoff_alt);
            _waiting_rejoin = false;
            log("Drone " + std::to_string(sep_member->get_id()) + " sürüye katıldı");
        }).detach();
    }

    push_setpoints();  // owner kontrolü push_setpoints içinde

    if (!_waiting_rejoin && _phase_timer > 2.0f) {
        _separation_started = false;
        advance_to_next_qr();
    }
}

void SwarmCommander::tick_return_home() {
    Eigen::Vector3d home{0, 0, _state.centroid.z()};
    _yaw_cmd = bearing_to(_state.centroid, home);
    slew_yaw_toward(_yaw_cmd);
    bool arrived = step_centroid_toward(home);
    push_setpoints();
    if (arrived) {
        log("Home konumuna ulaşıldı, iniş başlıyor");
        transition(MissionPhase::LAND);
    }
}

void SwarmCommander::tick_land() {
    // dt-tabanlı kontrollü alçalma
    _state.centroid.z() += _cfg.max_climb_mps * _last_dt;
    push_setpoints();
    if (_state.centroid.z() >= -0.5f) {
        for (auto& m : _members) m->land();
        transition(MissionPhase::COMPLETE);
        log("Görev TAMAMLANDI");
    }
}

void SwarmCommander::tick_abort() {
    // Tüm dronelar güvenli moda (RTL/Land). Bir kez tetikle.
    static bool fired = false;
    if (!fired) {
        fired = true;
        for (auto& m : _members) {
            if (m->is_airborne()) m->trigger_failsafe();
        }
        log("ABORT: tüm araçlar güvenli iniş/RTL moduna alındı");
    }
}

// ── Joystick (yarı otonom) ─────────────────────────────────────
void SwarmCommander::joystick_move(float pitch_d, float roll_d,
                                   float throttle_d, float yaw_d) {
    float yaw_rad = _state.yaw * MathUtils::DEG_TO_RAD;
    _state.centroid.x() += pitch_d * std::cos(yaw_rad) - roll_d * std::sin(yaw_rad);
    _state.centroid.y() += pitch_d * std::sin(yaw_rad) + roll_d * std::cos(yaw_rad);
    _state.centroid.z() -= throttle_d;
    _yaw_cmd = _state.yaw + yaw_d;
    slew_yaw_toward(_yaw_cmd);
    push_setpoints();
}

void SwarmCommander::joystick_set_formation(FormationType f) {
    _state.formation = f;
    log("Joystick formasyon: " + std::to_string((int)f));
    push_setpoints();
}

// ── Setpoint dağıtımı: formasyon + çarpışma önleme ─────────────
void SwarmCommander::push_setpoints() {
    auto offsets = get_formation_offsets(_state.formation);
    Matrix3d R   = get_rotation_matrix();

    // ── QR HİZALAMA ───────────────────────────────────────────
    // NAVIGATE ve AT_QR fazlarında kameralı drone, _state.centroid'in
    // (yani QR/hedef noktasının) TAM ÜSTÜNE gelmeli ki kamera QR'ı görsün.
    // Bunu sağlamak için formasyon merkezini kameralı drone'un offset'i
    // kadar ters kaydırıyoruz. Diğer fazlarda merkez = centroid (formasyon
    // ortası), normal davranış.
    Eigen::Vector3d formation_center = _state.centroid;
    bool align = _align_camera_to_target &&
                 (_phase == MissionPhase::NAVIGATE_TO_QR ||
                  _phase == MissionPhase::AT_QR ||
                  _phase == MissionPhase::WAIT_AT_QR);

    if (align && _camera_drone_idx >= 0 &&
        _camera_drone_idx < (int)offsets.size()) {
        // kameralı drone'un hedefi = centroid olsun istiyoruz:
        //   target_cam = formation_center + R*offset[cam] = centroid
        //   => formation_center = centroid - R*offset[cam]
        formation_center = _state.centroid - R * offsets[_camera_drone_idx];
    }

    // 1) Her drone için ham formasyon hedefi
    std::vector<Eigen::Vector3d> targets(_members.size(), Vector3d::Zero());
    std::vector<bool> active(_members.size(), false);

    for (size_t i = 0; i < _members.size(); ++i) {
        if (!_members[i]->is_airborne() && _phase != MissionPhase::TAKEOFF) continue;
        // Ayrılma thread'i sürüyorsa commander dokunmaz
        if (_members[i]->is_owned_by_thread()) continue;
        Eigen::Vector3d offset = (i < offsets.size()) ? offsets[i] : Vector3d::Zero();
        targets[i] = formation_center + R * offset;
        active[i]  = true;
    }

    // 2) Çarpışma önleme (sadece aktif olanlar arası)
    if (_cfg.collision_avoid_on)
        apply_collision_avoidance(targets);

    // 3) Gönder
    for (size_t i = 0; i < _members.size(); ++i) {
        if (!active[i]) continue;
        _members[i]->update_target(targets[i], _state.yaw);
    }
}

// ── Çarpışma önleme: anlık pozisyonlara göre reciprocal repulsion ──
void SwarmCommander::apply_collision_avoidance(std::vector<Eigen::Vector3d>& targets) {
    const float R  = _cfg.safety_radius_m;
    const float k  = _cfg.avoid_gain;
    const float mx = _cfg.avoid_max_push_m;

    std::vector<Eigen::Vector3d> push(_members.size(), Vector3d::Zero());

    for (size_t i = 0; i < _members.size(); ++i) {
        if (!_members[i]->is_airborne() || _members[i]->is_owned_by_thread()) continue;
        Eigen::Vector3d pi = _members[i]->get_position_ned();

        for (size_t j = i + 1; j < _members.size(); ++j) {
            if (!_members[j]->is_airborne() || _members[j]->is_owned_by_thread()) continue;
            Eigen::Vector3d pj = _members[j]->get_position_ned();

            Eigen::Vector3d d = pi - pj;
            d.z() = 0.0;                 // yatay düzlemde itme
            float dist = d.norm();
            if (dist < 1e-3f) { d = Vector3d(1, 0, 0); dist = 1e-3f; }

            if (dist < R) {
                // yakınlık arttıkça kuvvet artar (0..1)
                float strength = k * (R - dist) / R;
                Eigen::Vector3d dir = d / dist;
                Eigen::Vector3d f = dir * strength;
                push[i] += f;
                push[j] -= f;
            }
        }
    }

    for (size_t i = 0; i < targets.size(); ++i) {
        Eigen::Vector3d p = push[i];
        if (p.norm() > mx) p = p.normalized() * mx;
        targets[i] += p;   // formasyon hedefini bozmadan, sadece yakınlaşmada iter
    }
}

// ── Formasyon offsetleri ───────────────────────────────────────
std::vector<Eigen::Vector3d> SwarmCommander::get_formation_offsets(FormationType type) {
    std::vector<Eigen::Vector3d> o;
    float g = std::max(_state.gap, _cfg.min_formation_gap_m);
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
            // n drone'u tek hat üzerinde simetrik yerleştir
            for (int i = 0; i < n; ++i) {
                float idx = i - (n - 1) / 2.0f;
                o.push_back({0.0f, idx * g, 0.0f});
            }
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

    AngleAxisd Yaw  (+y, Vector3d::UnitZ());
    AngleAxisd Pitch( p, Vector3d::UnitY());
    AngleAxisd Roll ( r, Vector3d::UnitX());
    return (Yaw * Pitch * Roll).toRotationMatrix();
}

// ── dt-tabanlı seyir ───────────────────────────────────────────
bool SwarmCommander::step_centroid_toward(const Eigen::Vector3d& target) {
    Vector3d diff = target - _state.centroid;
    diff.z() = 0;
    float dist = diff.norm();
    if (dist < _cfg.arrive_radius_m) return true;
    float step = std::min(_cfg.nav_speed_mps * _last_dt, dist);
    _state.centroid += diff.normalized() * step;
    return false;
}

// ── Yaw slew-rate limiti ───────────────────────────────────────
void SwarmCommander::slew_yaw_toward(float target_deg) {
    float err = MathUtils::wrap180(target_deg - _state.yaw);
    float max_step = _cfg.yaw_slew_dps * _last_dt;
    float step = std::clamp(err, -max_step, max_step);
    _state.yaw = MathUtils::wrap180(_state.yaw + step);
    if (_state.yaw < 0) _state.yaw += 360.0f;
}

// ── Manevra açısı slew ─────────────────────────────────────────
void SwarmCommander::slew_maneuver_toward(float pitch_deg, float roll_deg) {
    float max_step = _cfg.maneuver_slew_dps * _last_dt;
    float pe = std::clamp(pitch_deg - _state.pitch_maneuver, -max_step, max_step);
    float re = std::clamp(roll_deg  - _state.roll_maneuver,  -max_step, max_step);
    _state.pitch_maneuver += pe;
    _state.roll_maneuver  += re;
}

float SwarmCommander::bearing_to(const Eigen::Vector3d& from,
                                  const Eigen::Vector3d& to) const {
    float dn = static_cast<float>(to.x() - from.x());
    float de = static_cast<float>(to.y() - from.y());
    float bearing_deg = std::atan2(de, dn) * static_cast<float>(MathUtils::RAD_TO_DEG);
    if (bearing_deg < 0.0f) bearing_deg += 360.0f;
    return bearing_deg;
}

Eigen::Vector3d SwarmCommander::find_landing_zone(const std::string& color) const {
    for (const auto& lz : _landing_zones)
        if (lz.color == color) return lz.position_ned;
    std::cerr << "[Commander] UYARI: Landing zone bulunamadi: " << color << "\n";
    return _state.centroid + Vector3d(10, 0, 0);
}

void SwarmCommander::advance_to_next_qr() {
    int next = _pending_qr.next_qr_id;
    if (next == 0) {
        log("Son QR tamamlandı -> Eve dönüş");
        transition(MissionPhase::RETURN_HOME);
        return;
    }
    _current_qr_id = next;
    if (_qr_map.count(next)) {
        _nav_target = _qr_map.at(next).position_ned;
        _nav_target.z() = _state.centroid.z();
        _yaw_cmd = bearing_to(_state.centroid, _nav_target);
        log("Sonraki QR: " + std::to_string(next));
    }
    transition(MissionPhase::NAVIGATE_TO_QR);
}

void SwarmCommander::transition(MissionPhase next, float duration_s) {
    if (next == MissionPhase::DRONE_SEPARATION) _separation_started = false;
    _phase          = next;
    _phase_timer    = 0.0f;
    _phase_duration = duration_s;
}

void SwarmCommander::log(const std::string& msg) const {
    std::cout << "[Commander] " << msg << std::endl;
}