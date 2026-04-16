#include "SwarmCommander.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <cmath>

using namespace Teknofest;

SwarmCommander::SwarmCommander() {
    // Başlangıç değerleri zaten Common.hpp içinde struct varsayılanı olarak tanımlı
}

void SwarmCommander::add_member(std::shared_ptr<SwarmMember> member) {
    _members.push_back(member);
}

void SwarmCommander::tick() {
    if (_members.empty()) return;

    // 1. Mevcut formasyon şablonunu (offsetleri) al
    std::vector<Eigen::Vector3d> offsets = get_formation_offsets(_state.formation);

    // 2. Manevra ve Yönelim matrisini birleşik olarak hesapla
    Eigen::Matrix3d R = get_rotation_matrix();

    // 3. Her bir İHA için hedef koordinatı hesapla ve gönder
    for (size_t i = 0; i < _members.size(); ++i) {
        if (i >= offsets.size()) break;

        // Formül: Global Hedef = Sürü Merkezi + (Döndürülmüş Ofset)
        // Bu çarpım; hem Yaw (yön) hem de Pitch/Roll (eğim) manevralarını aynı anda uygular.
        Eigen::Vector3d rotated_offset = R * offsets[i];
        Eigen::Vector3d final_target = _state.centroid + rotated_offset;

        // İHA'nın kendi sınıfına komutu gönder
        _members[i]->update_target(final_target, _state.yaw);
    }
}

Eigen::Matrix3d SwarmCommander::get_rotation_matrix() {
    using namespace Eigen;

    // Dereceleri radyana çeviriyoruz
    double r = _state.roll_maneuver * MathUtils::DEG_TO_RAD;
    double p = _state.pitch_maneuver * MathUtils::DEG_TO_RAD;
    double y = _state.yaw * MathUtils::DEG_TO_RAD;

    // Rotasyon sıralaması: Önce Manevralar (X ve Y), en son Yönelim (Z)
    // Şartname: "Sürü merkezi sabit tutularak eğim verilir"
    AngleAxisd rollAngle(r, Vector3d::UnitX());
    AngleAxisd pitchAngle(p, Vector3d::UnitY());
    AngleAxisd yawAngle(y, Vector3d::UnitZ());

    // Birleşik rotasyon matrisi
    return (yawAngle * pitchAngle * rollAngle).toRotationMatrix();
}

std::vector<Eigen::Vector3d> SwarmCommander::get_formation_offsets(FormationType type) {
    std::vector<Eigen::Vector3d> offsets;
    float g = _state.gap; // İHA'lar arası mesafe (Örn: 5m)

    switch (type) {
        case FormationType::OKBASI:
            offsets.push_back({0, 0, 0});      // 1. İHA (Lider/Merkez)
            offsets.push_back({-g, -g, 0});    // 2. İHA (Sol Arka)
            offsets.push_back({-g, g, 0});     // 3. İHA (Sağ Arka)
            break;

        case FormationType::CIZGI:
            offsets.push_back({0, -g, 0});     // Sol
            offsets.push_back({0, 0, 0});      // Orta
            offsets.push_back({0, g, 0});      // Sağ
            break;

        case FormationType::V_TIPI:
            offsets.push_back({0, 0, 0});      // Ön merkez
            offsets.push_back({-g, -g, 0});    // Sol kanat
            offsets.push_back({-2*g, -2*g, 0});// Sol uç (Eğer 3'ten fazlaysa)
            // Not: İHA sayısına göre burayı dinamik yapabilirsin
            break;

        default:
            // Varsayılan olarak Okbaşı
            offsets.push_back({0, 0, 0});
            offsets.push_back({-g, -g, 0});
            offsets.push_back({-g, g, 0});
            break;
    }
    return offsets;
}

void SwarmCommander::apply_mission_update(const QRData& data) {
    // Şartname: "Yalnızca kendi takım ID'sine uygun olanı dikkate al"
    // (Burada team_id kontrolünü main.cpp'de veya burada yapabilirsin)
    
    _state.formation = data.new_formation;
    _state.centroid.z() = data.new_altitude; // İrtifa değişimi
    _state.pitch_maneuver = data.maneuver_pitch;
    _state.roll_maneuver = data.maneuver_roll;
    
    std::cout << "[Commander] Görev Güncellendi: Formasyon " << (int)_state.formation 
              << ", Irtifa: " << _state.centroid.z() << std::endl;
}

void SwarmCommander::update_centroid(const Eigen::Vector3d& new_centroid) {
    _state.centroid = new_centroid;
}

void SwarmCommander::update_yaw(float new_yaw) {
    _state.yaw = new_yaw;
}