#include <mavsdk/mavsdk.h>
#include <iostream>
#include <vector>
#include <chrono>
#include <thread>
#include "SwarmCommander.hpp"
#include "SwarmMember.hpp"
#include "VisionSystem.hpp"

using namespace mavsdk;
using namespace std::chrono;

int main() {
    Mavsdk mavsdk;
    SwarmCommander commander;
    VisionSystem vision;

    //Sim portları
    std::vector<std::string> connection_urls = {
        "udp://:14540", // İHA 0
        "udp://:14541", // İHA 1
        "udp://:14542"  // İHA 2
    };

    std::cout << "[Main] İHA'lara bağlanılıyor..." << std::endl;

    for (int i = 0; i < connection_urls.size(); ++i) {
        ConnectionResult res = mavsdk.add_any_connection(connection_urls[i]);
        if (res != ConnectionResult::Success) {
            std::cerr << "[Hata] " << connection_urls[i] << " bağlantısı başarısız!" << std::endl;
            return -1;
        }

        
        auto system = mavsdk.systems().back(); 
        while (!system->has_autopilot()) {
            std::this_thread::sleep_for(seconds(1));
        }

        
        auto member = std::make_shared<SwarmMember>(system, i);
        commander.add_member(member);
        std::cout << "[Main] İHA " << i << " sisteme eklendi." << std::endl;
    }

   
    std::cout << "[Main] Kalkış hazırlığı başlıyor..." << std::endl;
    // Not: Burada her member için prepare_for_mission() çağrılmalı (Arkadaş 2'nin yazdığı kısım)
    // commander.prepare_all(); // gibi bir yardımcı fonksiyon eklenebilir.

    
    std::cout << "[Main] Görev döngüsü aktif." << std::endl;
    
    while (true) {
        auto start_time = steady_clock::now();

        // A. Görüntü İşleme (Yunusun Kısmı)
        // cv::Mat frame = vision.get_latest_frame();
        // auto qr_data = vision.scan_for_qr(frame);

        // B. Görev Mantığı: QR okunduysa Beyne ilet
        /*
        if (qr_data.next_qr_id != -1 && qr_data.team_id == BIZIM_ID) {
            commander.apply_mission_update(qr_data);
        }
        */

        // C. Sürü Geometrisini Güncelle ve İHA'lara Komut Bas
        // Şartnameye göre : "Sürü, QR noktasına doğru ilerler ve heading düzeltilir."
        //  centroid'i bir sonraki QR koordinatına doğru yavaşça hareket ettir.
        commander.tick();

        
        auto end_time = steady_clock::now();
        auto elapsed = duration_cast<milliseconds>(end_time - start_time);
        if (elapsed < milliseconds(50)) {
            std::this_thread::sleep_for(milliseconds(50) - elapsed);
        }
    }

    return 0;
}