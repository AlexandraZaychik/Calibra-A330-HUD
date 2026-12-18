// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "mcdu.hpp"
#include <XPLMDataAccess.h>
#include <XPLMUtilities.h>
#include <XPLMProcessing.h>
#include <unordered_map>

namespace port {
struct Avionics {
    std::unordered_map<std::string,XPLMDataRef> refs;
    Destination dest;
    double nextPoll=0, nextBind=0, lastTime=-1;
    XPLMDataRef find(const std::string& name) {
        auto [it,inserted]=refs.try_emplace(name,nullptr);
        if (inserted) it->second=XPLMFindDataRef(name.c_str());
        return it->second;
    }
    double number(const std::string& name,double fallback=0) {
        auto ref=find(name);
        if (!ref) return fallback;
        int type=XPLMGetDataRefTypes(ref);
        double v=type&xplmType_Int?XPLMGetDatai(ref):type&xplmType_Float?XPLMGetDataf(ref):
                 type&xplmType_Double?XPLMGetDatad(ref):fallback;
        return std::isfinite(v)?v:fallback;
    }
    std::string layer(const std::string& name) {
        auto ref=find(name);
        if (!ref) return {};
        char data[129]{};
        int type=XPLMGetDataRefTypes(ref);
        if (type&xplmType_Data) XPLMGetDatab(ref,data,0,128);
        else if (type&xplmType_IntArray) {
            int values[128]{};
            int n=XPLMGetDatavi(ref,values,0,128);
            for (int i=0;i<std::min(n,128);i++) data[i]=char(values[i]);
        }
        std::string line(data);
        for (char& c:line) if (c<32 || c>126) c=' ';
        return line;
    }
    Screen read(int unit) {
            auto prefix="sim/cockpit2/radios/indicators/fms_cdu"+std::to_string(unit)+"_text_line";
            return calibraScreen([&](int i){return layer(prefix+std::to_string(i));});
    }
    void poll(double now) {
        if (now<nextPoll) return;
        nextPoll=now+.2;
        if (now>=nextBind) {
            nextBind=now+10;
            std::erase_if(refs,[](const auto& entry){return !entry.second;});
        }
        double t=number("sim/time/total_flight_time_sec");
        if (t<lastTime) dest={};
        lastTime=t;
        dest.observe(read(1),read(2));
    }
    void sample(Frame& f) {
        auto& s=f.s;
        s.lat=number("sim/flightmodel/position/latitude");
        s.lon=number("sim/flightmodel/position/longitude");
        s.alt_ft=number("sim/flightmodel/position/elevation")/.3048;
        f.simTime=number("sim/time/total_flight_time_sec");
        f.iasRateKtsSec=number("sim/cockpit2/gauges/indicators/airspeed_acceleration_kts_sec_pilot",absent);
        {
            float bugs[12]{};
            if(auto ref=find("sim/cockpit2/gauges/actuators/airspeed_bugs"))
                XPLMGetDatavf(ref,bugs,0,12);
            f.p.readCalibra(*this,bugs,s.on_ground);
        }
        f.gear=number("sim/cockpit2/controls/gear_handle_down")>0;
        if (dest.confirmed.size()>=6) {
            f.airport=dest.confirmed.substr(0,4);
            f.runway=dest.confirmed.substr(4);
        }
        auto ap=[&](const char* key){return int(number(std::string("sim/cockpit2/autopilot/")+key));};
        f.fd=ap("flight_director_mode")>0;
        auto mode=[&](const char* key){return int(number(std::string("laminar/A333/PFD/FMAs/")+key,-1));};
        int aps=-1,fds=-1;
        const int phase=int(number("laminar/A333/data/flight_phase",-1));
        {
            aps=mode("autopilot_12_status");
            fds=mode("flight_dir_12_status");
            if(aps>=0) f.ap=aps>0;
            if(fds>=0) f.fd=(fds&1)!=0;
            f.ls=number("laminar/A333/status/capt_ls_bars")==1;
            f.fmsApproach=phase==6 || mode("final_app_status")==1;
        }
        f.pitchOrder=number("sim/cockpit/autopilot/flight_director_pitch",999);
        f.bankOrder=number("sim/cockpit/autopilot/flight_director_roll",999);
        f.fdValid=std::abs(f.pitchOrder)<90 && std::abs(f.bankOrder)<90;
        int vm=ap("altitude_mode"),lm=ap("heading_mode");
        f.gps=ap("gpss_status")==2 || lm==13;
        std::string one,two,three;
        f.athrArmed=false;
        f.goAround=!s.on_ground && vm==10 && s.vs_fpm>0;
        if(phase==7 && !s.on_ground) f.goAround=true;
        f.autoland=f.ap && vm==17;
        {
            auto field=[](std::string text){text.resize(9,' ');return text;};
            std::string vert=vm==4?"V/S":vm==5?"LVL CHG":vm==6?"ALT":vm==8?"G/S":
                vm==9?"VNAV":vm==10?"TOGA":vm==17?"FLARE":vm==19?"FPA":"";
            std::string lat=lm==1?"HDG":lm==2?(f.ls?"LOC":"NAV"):lm==13?"NAV":lm==16?"ROLL OUT":lm==18?"TRK":"";
            std::string athr=ap("autothrottle_on")?(ap("autothrottle_enabled")==1?"SPEED":"A/THR"):"";
            std::string status=f.ap?"AP":"";
            {
                if(aps>=0) status=aps==3?"AP1+2":aps==2?"AP2":aps==1?"AP1":"";
                if(mode("man_toga_status")==1) athr="MAN TOGA";
                else if(mode("man_flex_status")==1) athr="MAN FLX";
                else if(mode("man_mct_status")==1) athr="MAN MCT";
                else if(mode("thr_clb_status")==1) athr="THR CLB";
                if(lm==2 && f.ls && mode("loc_star_status")==0) lat="LOC*";
                if(vm==8 && f.ls && mode("gs_star_status")==0) vert="G/S*";
                if(vm==6 && mode("alt_star_status")==1) vert="ALT*";
                if(mode("ga_trk_status")==1) lat="GA TRK";
                if(mode("final_app_status")==1) {vert="FINAL APP";lat.clear();f.gps=true;}
            }
            one=field(athr)+field(f.fd||f.ap?vert:"")+field(f.fd||f.ap?lat:"")+field("")+field(status);
            two=field("")+field(ap("glideslope_status")==1?"G/S":ap("altitude_hold_status")==1?"ALT":"")+
                field(ap("nav_status")==1?(f.ls?"LOC":"NAV"):"")+field("");
            f.armed.assign(two.begin(),two.end());
            bool fd2=fds>=2;
            two+=field(f.fd?(fd2?"1FD2":"1FD-"):fd2?"-FD2":"");
            std::string minima=f.dh>0?"DH "+std::to_string(int(f.dh)):f.mda>0?"MDA "+std::to_string(int(f.mda)):"";
            three=std::string(27,' ')+field(minima)+field(ap("autothrottle_enabled")?"A/THR":"");
        }
        f.fma={std::wstring(one.begin(),one.end()),std::wstring(two.begin(),two.end()),std::wstring(three.begin(),three.end())};
    }
};
}
