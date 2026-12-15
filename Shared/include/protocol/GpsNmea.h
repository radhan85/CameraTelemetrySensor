#ifndef GPS_NMEA_H
#define GPS_NMEA_H
#include <string>
#include <sstream>
#include <vector>
#include <cmath>
#include <cstdint>
namespace Protocol {
struct GpsFix { double latitude=0, longitude=0, altitudeM=0; int fixQuality=0, satellites=0; bool valid=false; };
inline bool isGpsFixFresh(int64_t lastReadingMs, int64_t nowMs,
                          int64_t staleMs=5000) {
    return lastReadingMs > 0 && nowMs >= lastReadingMs &&
           nowMs-lastReadingMs <= staleMs;
}
inline bool parseNmea(const std::string& sentence, GpsFix& out) {
    if (sentence.size() < 10 || sentence[0] != '$') return false;
    const auto star=sentence.find('*'); if (star==std::string::npos || star+2>=sentence.size()) return false;
    unsigned char sum=0; for(size_t i=1;i<star;++i) sum^=static_cast<unsigned char>(sentence[i]);
    try { if (std::stoi(sentence.substr(star+1,2),nullptr,16)!=sum) return false; } catch(...) { return false; }
    std::vector<std::string> f; std::stringstream ss(sentence.substr(1,star-1)); std::string field;
    while(std::getline(ss,field,',')) f.push_back(field);
    if (f.empty()) return false;
    try {
      GpsFix fix;
      if (f[0].size()>=3 && f[0].substr(f[0].size()-3)=="GGA") {
        if(f.size()<10) return false; fix.fixQuality=std::stoi(f[6]); fix.satellites=std::stoi(f[7]);
        auto coord=[](const std::string& v,const std::string& hemi){ double n=std::stod(v); double d=std::floor(n/100), m=n-d*100; double r=d+m/60; return (hemi=="S"||hemi=="W")?-r:r; };
        if(f[2].empty()||f[4].empty()) return false; fix.latitude=coord(f[2],f[3]); fix.longitude=coord(f[4],f[5]);
        fix.altitudeM=f[9].empty()?0:std::stod(f[9]);
        fix.valid=fix.fixQuality>0 && fix.satellites>0;
        if(std::abs(fix.latitude)>90||std::abs(fix.longitude)>180 ||
           fix.altitudeM<-12000 || fix.altitudeM>100000 ||
           fix.fixQuality<0 || fix.fixQuality>8 ||
           fix.satellites<0 || fix.satellites>99 ||
           !std::isfinite(fix.latitude)||!std::isfinite(fix.longitude)||
           !std::isfinite(fix.altitudeM)) return false;
        out=fix; return true;
      }
    } catch(...) { return false; }
    return false;
}
}
#endif
