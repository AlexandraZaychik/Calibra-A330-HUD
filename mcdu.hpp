// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include <regex>
#include <optional>
#include <string>

namespace port {
inline std::string trim(std::string s) {
    auto start=s.find_first_not_of(" ");
    return start==s.npos?"":s.substr(start,s.find_last_not_of(" ")-start+1);
}
inline void mergeLayer(std::string& out,const std::string& layer) {
    if (out.size()<layer.size()) out.resize(layer.size(),' ');
    for (size_t i=0;i<layer.size();++i) {
        if (layer[i]==' ') continue;
        out[i]=(out[i]==' '||out[i]==layer[i])?layer[i]:'?';
    }
}
enum class GpsPrimary { Unknown, Available, Lost };
inline GpsPrimary gpsMessage(const std::string& line) {
    if(line.find("GPS")==line.npos) return GpsPrimary::Unknown;
    std::string msg;
    for(char ch:line) {
        if(ch==' ' && (msg.empty() || msg.back()==' ')) continue;
        msg+=ch;
    }
    if(!msg.empty() && msg.back()==' ') msg.pop_back();
    if(msg.find("GPS PRIMARY LOST")!=msg.npos) return GpsPrimary::Lost;
    // Never clear a latched loss on partial, conflicting or unrelated text.
    return msg=="GPS PRIMARY" ? GpsPrimary::Available : GpsPrimary::Unknown;
}
struct Screen {
    std::string title,subtitle,label6,cont6,label1,cont1,markers;
    GpsPrimary gps=GpsPrimary::Unknown;
};
// An acknowledged loss may disappear from the scratchpad. Wait for an
// explicit recovery. Positive indications otherwise apply only while visible.
inline GpsPrimary gpsStatus(GpsPrimary previous,GpsPrimary a,GpsPrimary b) {
    if(a==GpsPrimary::Lost || b==GpsPrimary::Lost) return GpsPrimary::Lost;
    if(a==GpsPrimary::Available || b==GpsPrimary::Available) return GpsPrimary::Available;
    return previous==GpsPrimary::Lost ? previous : GpsPrimary::Unknown;
}
template<class ReadLine> Screen calibraScreen(ReadLine read) {
    auto line=[&](int i){return trim(read(i));};
    Screen s{line(0),"",line(11),line(12),line(1),line(2),""};
    if(s.title.starts_with("FROM")) s.subtitle=s.title;
    for(int i=1;i<=13;++i) {
        auto text=line(i);
        if(s.gps!=GpsPrimary::Lost) s.gps=gpsStatus(GpsPrimary::Unknown,s.gps,gpsMessage(text));
        for(auto flag:{"TMPY","TEMPY","SEC F-PLN","SECONDARY"})
            if(text.find(flag)!=text.npos) s.markers+=flag;
    }
    return s;
}
struct Destination {
    std::string confirmed, pending;
    int consecutive=0;
    void observe(const Screen& a,const Screen& b) {
        static const std::regex endpoint("^([A-Z]{4})([0-9]{1,2}[LCR]?)?( +.*)?$");
        std::optional<std::string> candidate;
        bool conflict=false;
        std::string init;
        for (auto* screen:{&a,&b}) {
            const auto& s=*screen;
            auto flags=s.title+" "+s.subtitle+" "+s.markers;
            if (flags.find("TMPY")!=flags.npos || flags.find("TEMPY")!=flags.npos ||
                flags.find("SEC")!=flags.npos || flags.find('?')!=flags.npos) continue;
            if (s.title=="INIT" && s.label1.find("FROM/TO")!=s.label1.npos) {
                auto pos=s.cont1.rfind('/');
                if (pos!=s.cont1.npos && pos+5<=s.cont1.size()) init=s.cont1.substr(pos+1,4);
            }
            if (!s.label6.starts_with("DEST") ||
                (!s.subtitle.starts_with("FROM") && s.label6.find("DIST")==s.label6.npos)) continue;
            std::smatch m;
            std::string value;
            if (std::regex_match(s.cont6,m,endpoint)) {
                auto id=m[1].str(), name=m[2].str();
                if (!name.empty() && id!="PPOS" && id!="NONE") {
                    int n=std::stoi(name);
                    if (name.size()==1 || (name.size()==2 && !std::isdigit(name[1]))) name="0"+name;
                    if (n>=1 && n<=36) value=id+name;
                }
            }
            if (candidate && *candidate!=value) conflict=true;
            candidate=value;
        }
        if (!init.empty() && !confirmed.starts_with(init)) confirmed.clear();
        if (conflict || (candidate && !init.empty() && !candidate->starts_with(init))) {
            *this={}; return;
        }
        if (!candidate) { pending.clear(); consecutive=0; return; }
        if (*candidate!=confirmed) confirmed.clear();
        if (pending!=*candidate) { pending=*candidate; consecutive=0; }
        if (++consecutive>=2) { confirmed=pending; consecutive=2; }
    }
};
}
