#pragma once

#include "Common.hpp"
#include "SwarmMember.hpp"
#include <vector>
#include <memory>
#include <Eigen/Dense>

/**
 * @brief Sürü Zekası ve Strateji Sınıfı.
 * Tüm İHA'ların ortak yönetiminden ve manevra hesaplamalarından sorumludur.
 */
class SwarmCommander {
public:
    SwarmCommander();
    ~SwarmCommander() = default;

   
    void add_member(std::shared_ptr<SwarmMember> member);
    

    void tick();

    
    void apply_mission_update(const Teknofest::QRData& data);
    
    
    void set_swarm_mode(bool is_joystick);
    void update_centroid(const Eigen::Vector3d& new_centroid);
    void update_yaw(float new_yaw);

private:
    
    std::vector<std::shared_ptr<SwarmMember>> _members;

    Teknofest::SwarmState _state;

   
    
    /**
     * @brief Seçili formasyon tipine göre İHA'ların (0,0,0) merkezli offsetlerini döner.
     */
    std::vector<Eigen::Vector3d> get_formation_offsets(Teknofest::FormationType type);

    /**
     * @brief Eigen kullanarak Pitch, Roll ve Yaw için birleşik rotasyon matrisi üretir.
     */
    Eigen::Matrix3d get_rotation_matrix();
};