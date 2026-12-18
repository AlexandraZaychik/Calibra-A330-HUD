// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <cmath>
#include <string>
#include <limits>

namespace port {
constexpr double absent=std::numeric_limits<double>::quiet_NaN();
inline double checked(double x,double lo,double hi) {
    return x>=lo && x<=hi ? x : absent;
}
inline double mhz(double v) {
    if (v>1e8) v/=1e6;
    else if (v>1e5) v/=1000;
    else if (v>1e4) v/=100;
    return checked(v,108,111.95);
}
struct Pfd {
    double ldev=absent,vdev=absent;
    bool npa=false;
    bool trkFpa=false;
    double selectedFpa=absent;
    double loc=absent, gs=absent, course=absent, slope=absent, freq=absent, dme=absent;
    std::wstring ident;
    double speed=absent, altitude=absent, v1=absent, vr=absent, v2=absent;
    double vls=absent, vmax=absent, vfe=absent, vf=absent, vs=absent, gd=absent;
    double vmo=absent;
    double prot=absent, alpha=absent, stall=absent, flap=absent, yaw=absent;
    double drift=absent, fpa=absent, pitch=absent, bank=absent, vertical=absent;
    double fdPitch=absent, fdRoll=absent;
    bool stdBaro=false, fl=false, managed=false, altManaged=false, takeoff=false;
    bool metric=false, altConstraint=false;
    double currentM=absent, targetM=absent;
    bool boxAP=false, boxFD=false, boxThr=false, stallMode=false;
    bool attOK=true, altOK=true, iasOK=true, hdgOK=true;
    int brake=0;

    template<class Reader> void readCalibra(Reader& r,const float* bugs,bool ground) {
        auto n=[&](const char* key){return r.number(key,absent);};
        auto v=[](double x){return checked(x,30,450);};
        speed=v(n("sim/cockpit2/autopilot/airspeed_dial_kts"));
        altitude=checked(n("sim/cockpit2/autopilot/altitude_dial_ft"),0,50000);
        stdBaro=fl=n("sim/cockpit2/gauges/actuators/barometer_setting_is_std_pilot")==1;
        metric=n("laminar/A333/autopilot/metric_mode")==1;
        trkFpa=n("sim/cockpit2/autopilot/trk_fpa")==1;
        if(trkFpa) selectedFpa=checked(n("sim/cockpit2/autopilot/fpa"),-9.9,9.9);
        flap=checked(n("sim/cockpit2/controls/flap_handle_request_ratio"),0,1);
        v1=v(bugs[0]); vr=v(bugs[1]); v2=v(bugs[2]); gd=v(bugs[5]);
        takeoff=ground && std::isfinite(v1);
        vmax=v(n("laminar/A333/PFD/airspeed_ind/vmo_mmo"));
        vfe=v(n("laminar/A333/PFD/airspeed_ind/next_flap_speed"));
        auto type=n("sim/cockpit2/radios/indicators/nav1_type");
        // NAV1 type is a bit mask. IZW reports ILS + glideslope (8 | 32).
        if(!(type>=0 && type<=65535) || !(int(type)&(8|16))) return;
        freq=mhz(n("sim/cockpit/radios/nav1_freq_hz"));
        course=checked(n("sim/cockpit2/radios/actuators/nav1_course_deg_mag_pilot"),0,360);
        if(n("sim/cockpit2/radios/indicators/nav1_display_horizontal")==1)
            loc=checked(n("sim/cockpit2/radios/indicators/nav1_hdef_dots_pilot"),-10,10);
        if(n("sim/cockpit2/radios/indicators/nav1_display_vertical")==1)
            gs=checked(n("sim/cockpit2/radios/indicators/nav1_vdef_dots_pilot"),-10,10);
        if(n("sim/cockpit2/radios/indicators/nav1_has_dme")==1)
            dme=checked(n("sim/cockpit2/radios/indicators/nav1_dme_distance_nm"),0,399);
        for(char ch:r.layer("sim/cockpit2/radios/indicators/nav1_nav_id"))
            if((ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')) ident+=ch;
        if(ident.size()>5) ident.clear();
    }

};
}
