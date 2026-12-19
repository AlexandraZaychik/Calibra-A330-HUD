// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "npa.hpp"

namespace port {
struct NdTitle {
    std::string modes, runway, variant;
    bool operator==(const NdTitle&) const = default;
    bool matches(const std::string& type,const std::string& id) const {
        if(type.size()!=1 || modes.find(type)==std::string::npos) return false;
        auto base=type+runway;
        if(variant.empty()) return id==base;
        return id==base+"-"+variant || (runway.size()==3 && id==base+variant);
    }
};

inline std::optional<NdTitle> parseNd(std::string text) {
    std::erase_if(text,[](char c){return c==' ' || c=='\r' || c=='\n';});
    // Only correct O in the two mandatory numeric positions. Never repair
    // the approach type, parallel runway or procedure suffix by guessing.
    static const std::regex format("^(ILS|RNP|RNV|RNAV|VOR|VOR/DME|NDB|LOC)([O0-9]{2})([LCR]?)(?:-([A-Z]))?$");
    std::smatch m;
    if(!std::regex_match(text,m,format)) return {};
    std::string number=m[2];
    std::replace(number.begin(),number.end(),'O','0');
    if(number=="00" || number>"36") return {};
    const auto type=m[1].str();
    const auto modes=type=="ILS"?"I":type=="LOC"?"L":type=="VOR"?"VD":
        type=="VOR/DME"?"D":type=="NDB"?"NQ":type=="RNP"?"RH":"R";
    return NdTitle{modes,number+m[3].str(),m[4].str()};
}

struct NdProfile {
    std::string id,fix;
    double fpa=absent, touchdown=absent;
};

// XP runway records use D[D]DMMSSss. A named MAP such as UU500 must
// independently agree with the actual threshold before using its altitude.
inline double ndCoordinate(const std::string& raw,bool latitude) {
    const int digits=latitude?2:3;
    if(raw.size()!=digits+7 || raw.find_first_not_of("0123456789",1)!=std::string::npos) return absent;
    int sign=raw[0]==(latitude?'N':'E')?1:raw[0]==(latitude?'S':'W')?-1:0;
    auto d=cifpNumber(raw.substr(1,digits)),m=cifpNumber(raw.substr(1+digits,2)),s=cifpNumber(raw.substr(3+digits));
    if(!sign || !d || !m || !s || *m>=60 || *s>=6000) return absent;
    double angle=*d+*m/60.+*s/360000.;
    return angle<=(latitude?90:180)?sign*angle:absent;
}

inline bool ndAtThreshold(const std::filesystem::path& nav,const std::string& airport,
                          const std::string& fix,const std::string& region,double lat,double lon) {
    if(!std::isfinite(lat) || !std::isfinite(lon) || fix.empty()) return false;
    std::ifstream input(nav/"earth_fix.dat");
    bool found=false;
    for(std::string row;std::getline(input,row);) {
        if(row.find(airport)==row.npos || row.find(fix)==row.npos) continue;
        std::istringstream values(row);
        double a,b;
        std::string name,icao,area;
        if(!(values>>a>>b>>name>>icao>>area) || name!=fix || icao!=airport || area!=region) continue;
        auto delta=enu(lat,lon,a,lon+wrap180(b-lon));
        // Implementation tolerance in metres, not a published FCOM limit.
        if(!(std::hypot(delta.x,delta.y)<=75)) return false;
        found=true;
    }
    return found;
}

inline NdProfile ndLookup(const std::filesystem::path& root,const std::string& airport,const NdTitle& title) {
    if(root.empty() || airport.size()!=4 || airport.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ")!=airport.npos) return {};
    auto nav=navigationDirectory(root);
    std::ifstream input(nav/"CIFP"/(airport+".dat"));
    std::optional<int> elevation;
    double lat=absent,lon=absent;
    std::array<std::string,29> map{};
    std::string id;
    const auto rw="RW"+title.runway;
    for(std::string row;std::getline(input,row);) {
        if(row.starts_with("RWY:") && trim(row.substr(0,row.find(',')))=="RWY:"+rw) {
            auto fields=cifpFields(row);
            if(elevation || !(elevation=cifpNumber(fields[3]))) return {};
            // Different nav cycles use either ';N...' or ',N...' here.
            auto start=fields[7].find_first_of("NS");
            if(start!=std::string::npos) {
                lat=ndCoordinate(fields[7].substr(start),true);
                lon=ndCoordinate(fields[8],false);
            } else {
                lat=ndCoordinate(fields[8],true);
                lon=ndCoordinate(fields[9],false);
            }
        } else if(row.starts_with("APPCH:")) {
            auto fields=cifpFields(row);
            if(!fields[3].empty() || !title.matches(fields[1],fields[2])) continue;
            if(!id.empty() && id!=fields[2]) return {}; // e.g. R and H both plausible
            id=fields[2];
            // The fourth character marks the MAP. Do not treat the missed
            // approach's FA leg referencing the same runway as another final.
            if(fields[8].size()!=4 || fields[8][3]!='M' || fields[8][2]=='M') continue;
            if(!map[0].empty()) return {};
            map=fields;
        }
    }
    if(!elevation || id.empty() || map[0].empty()) return {};
    NdProfile p{id,map[4]};
    auto angle=cifpNumber(map[28]);
    if(!angle || *angle > -100 || *angle < -800) return p;
    p.fpa=*angle/100.;
    if(id[0]=='I' || id[0]=='L') return p; // never synthesize raw ILS touchdown
    auto altitude=cifpNumber(map[23]);
    if(!altitude || !map[22].empty()) return p;
    double height=double(*altitude)-*elevation;
    if(height<20 || height>100) return p;
    if(map[4]!=rw && map[4]!="RWY"+title.runway &&
       !ndAtThreshold(nav,airport,map[4],map[5],lat,lon)) return p;
    p.touchdown=height*.3048/std::tan(rad(-p.fpa));
    return p;
}

struct NdResult {
    std::string destination;
    double time=-1;
    bool observed=false;
    NdProfile profile;
    bool usable(const Frame& f) const {
        if(time<0 || f.time<time || f.time-time>3 || f.goAround || profile.id.empty()) return false;
        return f.ls==(profile.id[0]=='I' || profile.id[0]=='L');
    }
    void supplyDestination(Frame& f) const {
        if(!f.airport.empty() || !f.runway.empty() || destination.size()<6 || !usable(f)) return;
        f.airport=destination.substr(0,4);
        f.runway=destination.substr(4);
    }
    void apply(Frame& f) const {
        if(destination.empty() || destination!=f.airport+f.runway) return;
        f.ndObserved=observed;
        if(!usable(f)) return;
        f.procedure=profile.id;
        f.procedureFpa=profile.fpa;
        if(!f.ls) {
            if(f.fmsApproach) f.p.npa=true;
            if(f.geometry && f.gps && profile.touchdown>0 && profile.touchdown<f.geometry->runway.length)
                f.npaTouchdownM=profile.touchdown;
        }
    }
};

struct NdResolver {
    std::filesystem::path root;
    NdResult result;
    std::optional<NdTitle> pending;
    bool lookedUp=false;
    std::vector<std::string> candidates;
    NdResult update(const std::vector<std::string>& nearby,double time,const std::string& left,const std::string& right) {
        if(candidates!=nearby || time<result.time || time-result.time>3) {
            candidates=nearby;
            result={};
            pending.reset();
            lookedUp=false;
        }
        result.time=time;
        auto a=parseNd(left),b=parseNd(right);
        if(!left.empty() || !right.empty()) result.observed=true;
        if((!left.empty() && !a) || (!right.empty() && !b) || (a && b && *a!=*b))
            a=b=std::nullopt;
        auto title=a?a:b;
        if(!title || title!=pending) {
            result.destination.clear();
            result.profile={};
            pending=title;
            lookedUp=false;
        } else if(!lookedUp) {
            // An ND title has no ICAO. Require a unique local procedure.
            for(const auto& key:candidates) {
                if(key.size()<6 || key.substr(4)!=title->runway || key==result.destination) continue;
                auto match=ndLookup(root,key.substr(0,4),*title);
                if(match.id.empty()) continue;
                if(!result.destination.empty()) {
                    result.destination.clear();
                    result.profile={};
                    break;
                }
                result.destination=key;
                result.profile=std::move(match);
            }
            lookedUp=true;
        }
        return result;
    }
};

// XP exposes the final approach segment directly on aircraft using its FMS.
// Resolve on the render worker, never read CIFP files in an XPLM callback.
struct FasReader {
    std::filesystem::path root;
    NdResolver resolver{root};
    std::string previous;
    double next=0;
    NdResult update(const Frame& f,const Runways& db) {
        if(f.fasId.empty()) {
            if(!previous.empty()) { resolver=NdResolver{root}; previous.clear(); }
            return {};
        }
        if(previous==f.fasId && f.time<next && f.time>=resolver.result.time) return resolver.result;
        previous=f.fasId;
        next=f.time+.25;
        static const std::regex format("^(RNV|RNAV|RNP)([0-9]{2}[LCR]?)-?([A-Z]?)$");
        std::smatch m;
        if(!std::regex_match(previous,m,format)) { resolver=NdResolver{root}; return {}; }
        std::string title=m[1].str()+m[2].str();
        if(m[3].length()) title+="-"+m[3].str();
        std::vector<std::string> keys;
        const auto runway=m[2].str();
        for(const auto& r:db.rows)
            if(r.name==runway && Runways::inRange(f.s,r)) keys.push_back(r.icao+r.name);
        return resolver.update(keys,f.time,title,"");
    }
};
}
