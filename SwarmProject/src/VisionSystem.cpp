#include "VisionSystem.hpp"
#include <iostream>
#include <cmath>
#include <thread>
#include <chrono>

#ifdef HAS_GZ_TRANSPORT
  #include <gz/transport/Node.hh>
  #include <gz/msgs/image.pb.h>
#endif

VisionSystem::VisionSystem() {
    std::cout << "[VisionSystem] Initialized\n";
}

VisionSystem::~VisionSystem() {
    _running = false;
    if (_cap.isOpened()) _cap.release();
}

bool VisionSystem::initialize_camera(int camera_id) {
    _cap.open(camera_id);
    if (!_cap.isOpened()) {
        std::cerr << "[VisionSystem] Kamera açılamadı: " << camera_id << "\n";
        return false;
    }
    _cap.set(cv::CAP_PROP_FRAME_WIDTH,  640);
    _cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    _gz_mode = false;
    std::cout << "[VisionSystem] USB kamera açıldı id=" << camera_id << "\n";
    return true;
}

// ── Gazebo topic subscriber — ayrı thread'de node kur ────────────────────────
// Static global gz::transport::Node MAVSDK ile çakışıyor.
// Çözüm: thread-local node kullan.
bool VisionSystem::subscribe_gz_topic(const std::string& topic_name) {
    _gz_mode = true;

    std::thread([this, topic_name]() {
#ifdef HAS_GZ_TRANSPORT
        gz::transport::Node node;  // thread-local, static değil

        std::function<void(const gz::msgs::Image&)> cb =
            [this](const gz::msgs::Image& msg) {
                if (msg.data().empty() || msg.width()==0 || msg.height()==0) return;

                int w    = static_cast<int>(msg.width());
                int h    = static_cast<int>(msg.height());
                int step = msg.step()>0 ? static_cast<int>(msg.step()) : w*3;
                const uint8_t* data =
                    reinterpret_cast<const uint8_t*>(msg.data().data());

                static bool first = true;
                if (first) {
                    first = false;
                    std::cout << "[VisionSystem] Image geldi: " << w << "x" << h
                              << " fmt=" << (int)msg.pixel_format_type()
                              << " step=" << step << "\n";
                }

                cv::Mat bgr;
                switch (msg.pixel_format_type()) {
                    case gz::msgs::PixelFormatType::RGB_INT8: {
                        cv::Mat raw(h,w,CV_8UC3,const_cast<uint8_t*>(data),step);
                        cv::cvtColor(raw, bgr, cv::COLOR_RGB2BGR); break;
                    }
                    case gz::msgs::PixelFormatType::RGBA_INT8: {
                        cv::Mat raw(h,w,CV_8UC4,const_cast<uint8_t*>(data),step);
                        cv::cvtColor(raw, bgr, cv::COLOR_RGBA2BGR); break;
                    }
                    case gz::msgs::PixelFormatType::BGR_INT8: {
                        cv::Mat raw(h,w,CV_8UC3,const_cast<uint8_t*>(data),step);
                        bgr = raw.clone(); break;
                    }
                    case gz::msgs::PixelFormatType::BGRA_INT8: {
                        cv::Mat raw(h,w,CV_8UC4,const_cast<uint8_t*>(data),step);
                        cv::cvtColor(raw, bgr, cv::COLOR_BGRA2BGR); break;
                    }
                    default: {
                        if (msg.data().size() >= (size_t)(w*h*3)) {
                            cv::Mat raw(h,w,CV_8UC3,const_cast<uint8_t*>(data));
                            cv::cvtColor(raw, bgr, cv::COLOR_RGB2BGR);
                        } else return;
                    }
                }
                if (bgr.empty()) return;
                std::lock_guard<std::mutex> lock(_frame_mutex);
                _latest_frame = bgr;
            };

        bool ok = node.Subscribe(topic_name, cb);
        if (!ok) {
            std::cerr << "[VisionSystem] Subscribe basarisiz: " << topic_name << "\n";
            return;
        }
        std::cout << "[VisionSystem] Subscribe OK: " << topic_name << "\n";

        while (_running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
#else
        std::cout << "[VisionSystem] gz-transport yok\n";
#endif
    }).detach();

    std::cout << "[VisionSystem] Subscribe thread basladi: " << topic_name << "\n";
    return true;
}

bool VisionSystem::capture_frame(cv::Mat& frame) {
    if (_gz_mode) {
        std::lock_guard<std::mutex> lock(_frame_mutex);
        if (_latest_frame.empty()) return false;
        frame = _latest_frame.clone();
        return true;
    }
    if (!_cap.isOpened()) return false;
    return _cap.read(frame);
}

#ifdef HAS_GZ_TRANSPORT
void VisionSystem::on_gz_image(const gz::msgs::Image& msg) {
    // Thread içinde direkt handle ediliyor, bu fonksiyon artık kullanılmıyor
    (void)msg;
}
#endif

void VisionSystem::on_gz_image_raw(const uint8_t* data, int w, int h, int ch) {
    cv::Mat raw(h,w,(ch==4)?CV_8UC4:CV_8UC3,const_cast<uint8_t*>(data));
    cv::Mat bgr;
    if (ch==4) cv::cvtColor(raw,bgr,cv::COLOR_RGBA2BGR);
    else       cv::cvtColor(raw,bgr,cv::COLOR_RGB2BGR);
    std::lock_guard<std::mutex> lock(_frame_mutex);
    _latest_frame = bgr;
}

bool VisionSystem::scan_and_decode(cv::Mat frame, int team_id, Teknofest::QRData& out) {
    if (frame.empty()) return false;
    cv::Mat gray;
    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
    cv::equalizeHist(gray, gray);
    std::vector<cv::Point2f> pts;
    std::string raw = _qr_detector.detectAndDecode(gray, pts);
    if (raw.empty()) {
        cv::Mat big;
        cv::resize(frame, big, cv::Size(), 2.0, 2.0, cv::INTER_LINEAR);
        cv::Mat g2; cv::cvtColor(big, g2, cv::COLOR_BGR2GRAY);
        raw = _qr_detector.detectAndDecode(g2, pts);
    }
    if (raw.empty()) return false;
    std::cout << "[VisionSystem] QR: " << raw.substr(0,60) << "\n";
    Teknofest::QRData p = parse_qr_json(raw, team_id);
    if (p.qr_id <= 0) return false;
    out = p;
    return true;
}

static std::string jget(const std::string& j,const std::string& k){
    auto p=j.find("\""+k+"\"");if(p==std::string::npos)return"";
    p=j.find(':',p);if(p==std::string::npos)return"";
    p=j.find_first_not_of(" \t\n\r",p+1);if(p==std::string::npos)return"";
    if(j[p]=='"'){auto e=j.find('"',p+1);return e==std::string::npos?"":j.substr(p+1,e-p-1);}
    auto e=j.find_first_of(",}\n",p);auto v=j.substr(p,e-p);
    while(!v.empty()&&std::isspace(v.back()))v.pop_back();return v;
}
static bool  jbool(const std::string& j,const std::string& k){return jget(j,k)=="true";}
static float jfloat(const std::string& j,const std::string& k){
    auto s=jget(j,k);if(s.empty()||s=="null")return 0.f;
    try{return std::stof(s);}catch(...){return 0.f;}}
static int jint(const std::string& j,const std::string& k){
    auto s=jget(j,k);if(s.empty()||s=="null")return -1;
    try{return std::stoi(s);}catch(...){return -1;}}
static std::string blk(const std::string& j,const std::string& k){
    auto p=j.find("\""+k+"\"");if(p==std::string::npos)return"";
    auto b=j.find('{',p);if(b==std::string::npos)return"";
    int d=0;for(size_t i=b;i<j.size();++i){
        if(j[i]=='{')++d;else if(j[i]=='}'){--d;if(d==0)return j.substr(b,i-b+1);}}
    return"";}

Teknofest::QRData VisionSystem::parse_qr_json(const std::string& s, int tid) {
    Teknofest::QRData d; d.team_id=tid; d.qr_id=jint(s,"qr_id");
    auto qb=blk(s,"sonraki_qr");
    if(!qb.empty()) d.next_qr_id=jint(qb,"team_"+std::to_string(tid));
    auto g=blk(s,"gorev"); if(g.empty()) return d;
    auto fb=blk(g,"formasyon");
    if(!fb.empty()){d.formation_active=jbool(fb,"aktif");
        if(d.formation_active){auto t=jget(fb,"tip");
            if(t=="OKBASI")d.new_formation=Teknofest::FormationType::OKBASI;
            else if(t=="CIZGI")d.new_formation=Teknofest::FormationType::CIZGI;
            else if(t=="V")d.new_formation=Teknofest::FormationType::V_TIPI;
            auto gs=jget(fb,"mesafe");if(!gs.empty()&&gs!="null")
                try{d.formation_gap=std::stof(gs);}catch(...){}}}
    auto mb=blk(g,"manevra_pitch_roll");
    if(!mb.empty()){d.maneuver_active=jbool(mb,"aktif");
        d.maneuver_pitch_deg=jfloat(mb,"pitch_deg");d.maneuver_roll_deg=jfloat(mb,"roll_deg");}
    auto ib=blk(g,"irtifa_degisim");
    if(!ib.empty()){d.altitude_active=jbool(ib,"aktif");d.new_altitude_m=jfloat(ib,"deger");}
    d.wait_seconds=jfloat(g,"bekleme_suresi_s");
    auto sb=blk(g,"suruden_ayrilma");if(sb.empty())sb=blk(s,"suruden_ayrilma");
    if(!sb.empty()){d.separation_active=jbool(sb,"aktif");d.leave_drone_id=jint(sb,"ayrilacak_drone_id");
        d.landing_color=jget(sb,"hedef_renk");d.separation_wait_s=jfloat(sb,"bekleme_suresi_s");}
    std::cout<<"[VisionSystem] Parse OK qr_id="<<d.qr_id<<" next="<<d.next_qr_id<<"\n";
    return d;
}

Teknofest::QRData VisionSystem::scan_for_qr(cv::Mat f){Teknofest::QRData r;scan_and_decode(f,1,r);return r;}

cv::Point3f VisionSystem::detect_landing_pad(cv::Mat frame, std::string color) {
    if(frame.empty())return{0,0,0};
    cv::Mat hsv;cv::cvtColor(frame,hsv,cv::COLOR_BGR2HSV);cv::Mat mask;
    if(color=="kirmizi"){cv::Mat m1,m2;
        cv::inRange(hsv,cv::Scalar(0,120,70),cv::Scalar(10,255,255),m1);
        cv::inRange(hsv,cv::Scalar(170,120,70),cv::Scalar(180,255,255),m2);mask=m1|m2;}
    else if(color=="mavi")cv::inRange(hsv,cv::Scalar(100,150,70),cv::Scalar(130,255,255),mask);
    else return{0,0,0};
    cv::Mat k=cv::getStructuringElement(cv::MORPH_ELLIPSE,cv::Size(5,5));
    cv::morphologyEx(mask,mask,cv::MORPH_CLOSE,k);cv::morphologyEx(mask,mask,cv::MORPH_OPEN,k);
    std::vector<std::vector<cv::Point>>c;
    cv::findContours(mask,c,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
    if(c.empty())return{0,0,0};
    auto it=std::max_element(c.begin(),c.end(),[](const auto&a,const auto&b){return cv::contourArea(a)<cv::contourArea(b);});
    double area=cv::contourArea(*it);if(area<100.)return{0,0,0};
    cv::Moments M=cv::moments(*it);if(M.m00==0)return{0,0,0};
    float cx=M.m10/M.m00,cy=M.m01/M.m00,d=2.f*std::sqrt((float)area/M_PI);
    return{cx,cy,d>0?(KNOWN_PAD_DIAMETER*FOCAL_LENGTH)/d:0.f};
}