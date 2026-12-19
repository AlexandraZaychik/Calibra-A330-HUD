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
    bool npa=false, npaValid=false;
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
    std::wstring marker;
    bool spoilers=false;
    enum class Reverse { Stowed, Transit, Deployed, Failed };
    Reverse reversers[2]{};
    double headingTarget=absent, econMin=absent, econMax=absent, profile=absent;
    bool betaTarget=false;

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

    template<class Reader> void read(Reader& r) {
        auto n=[&](std::string key){return r.number(key,absent);};
        auto a=[&](std::string key){return n("AirbusFBW/"+key);};
        auto p=[&](std::string key){return n("toliss_airbus/pfdoutputs/general/"+key);};
        auto c=[&](std::string key){return n("toliss_airbus/pfdoutputs/captain/"+key);};
        auto v=[](double x){return checked(x,30,450);};
        // Dots from XP when available. Never equate a missing receiver with a centred beam.
        freq=mhz(p("ils_frequency"));
        const double nav=mhz(n("sim/cockpit/radios/nav1_freq_hz"));
        const bool paired=std::isfinite(freq) && std::abs(freq-nav)<.005;
        auto deviation=[&](bool verticalAxis){
            auto prefix=std::string("sim/cockpit2/radios/indicators/nav1_");
            auto valid=a(verticalAxis?"GSonCapt":"LOConCapt");
            if (valid==0) return absent;
            if (paired && n(prefix+(verticalAxis?"display_vertical":"display_horizontal"))==1) {
                double dots=checked(n(prefix+(verticalAxis?"vdef_dots_pilot":"hdef_dots_pilot")),-10,10);
                if (std::isfinite(dots)) return dots;
            }
            return valid==1 ? checked(a(verticalAxis?"GSvalCapt":"LOCvalCapt"),-5,5) : absent;
        };
        npa=a("NPAScalesCapt")>0;
        ldev=vdev=absent;
        npaValid=npa && a("NPAValid")==1;
        if(npaValid && n("sim/cockpit/radios/gps_fromto")==1) {
            ldev=checked(n("sim/cockpit2/radios/indicators/gps_hdef_dots_pilot"),-10,10);
            if(n("sim/cockpit/radios/gps_has_glideslope")==1)
                vdev=checked(n("sim/cockpit/radios/gps_vdef_dot"),-10,10);
        }
        loc=deviation(false); gs=deviation(true);
        course=checked(a("ILSCrs"),0,360);
        slope=checked(std::abs(p("ils_slope")),1,8);
        double reference=a("HDGTRKmode");
        if(!std::isfinite(reference)) reference=n("sim/cockpit2/autopilot/trk_fpa");
        trkFpa=reference==1;
        selectedFpa=trkFpa?checked(n("sim/cockpit2/autopilot/fpa"),-9.9,9.9):absent;
        dme=checked(p("dme_distance"),0.001,399);
        if(paired && n("sim/cockpit2/radios/indicators/nav1_has_dme")==1) {
            auto nm=checked(n("sim/cockpit2/radios/indicators/nav1_dme_distance_nm"),0,399);
            if(std::isfinite(nm)) dme=nm;
        }
        ident.clear();
        if (a("ILS1IDValid")==1) {
            for(char ch:r.layer("AirbusFBW/ILS1ID"))
                if ((ch>='A'&&ch<='Z')||(ch>='0'&&ch<='9')) ident+=ch;
            if(ident.size()>5) ident.clear();
        }
        speed=v(p("ap_speed_value")); altitude=checked(p("ap_alt_target_value"),0,50000);
        v1=v(n("toliss_airbus/performance/V1")); v2=v(n("toliss_airbus/performance/V2"));
        vr=v(p("VR_value")); vls=v(p("VLS_value")); vmax=v(p("VMax_value"));
        vfe=v(p("VFENext_value")); vf=v(p("VF_value")); vs=v(p("VS_value"));
        gd=v(p("VGreenDot_value")); prot=v(p("VAProt_value")); alpha=v(p("VAlphaMax_value"));
        vmo=v(a("VMO"));
        stall=v(p("VSW_value")); stallMode=a("ShowStallWarnSpeed")==1;
        flap=checked(a("FlapLeverRatio"),0,1); yaw=checked(a("YawBar1"),-1,1);
        stdBaro=a("BaroStdCapt")==1; fl=a("AltitudeTargetIsFL")==1;
        econMin=v(a("EconSpdMinCapt")); econMax=v(a("EconSpdMaxCapt"));
        betaTarget=a("UseBetaTarget")==1;
        const double phase=a("APPhase");
        profile=(phase==4 || phase==5)?checked(a("DescentProfileAlt_FMS1"),1,50000):absent;
        headingTarget=a("HDGdashed")==0?checked(n("sim/cockpit2/autopilot/heading_dial_deg_mag_pilot"),0,360):absent;
        managed=a("SPDmanaged")==1; altManaged=a("ALTmanaged")==1;
        metric=a("MetricAlt")==1;
        altConstraint=a("ALTisCstr")==1;
        currentM=metric?checked(a("ALTCapt_M"),-1000,20000):absent;
        // FCUALT_M belongs to the selected altitude, not an intervening FG constraint.
        targetM=metric && !altConstraint && std::abs(p("ap_altitude_reference")-altitude)<1
            ?checked(a("FCUALT_M"),0,20000):absent;
        takeoff=p("show_to_speeds")==1;
        boxAP=p("ap_engage_boxed")==1; boxFD=p("fd_engage_boxed")==1;
        boxThr=p("athr_engage_boxed")==1;
        attOK=a("CaptATTValid")!=0; altOK=a("CaptALTValid")!=0;
        iasOK=a("CaptIASValid")!=0; hdgOK=a("CaptHDGValid")!=0;
        brake=a("AutoBrkMax")>0?3:a("AutoBrkMed")>0?2:a("AutoBrkLo")>0?1:0;
        drift=checked(c("drift_angle"),-90,90); fpa=checked(c("flight_path_angle"),-90,90);
        pitch=checked(c("pitch_angle"),-90,90); bank=checked(c("roll_angle"),-180,180);
        vertical=checked(c("vertical_speed"),-15000,15000);
        fdPitch=checked(p("fd1_pitch_cmd"),-30,30); fdRoll=checked(p("fd1_roll_cmd"),-45,45);
    }
};
}
