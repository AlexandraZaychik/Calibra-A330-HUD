// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "approach_geometry.hpp"
#include <cwchar>

namespace port {
using Canvas=hud::Batch;
inline std::wstring digits(double v,const wchar_t* fmt=L"%.0f") {
    wchar_t buf[32]{};
    std::swprintf(buf,32,fmt,v);
    return buf;
}
inline void ring(Canvas& b,double x,double y,double r,bool solid=false) {
    Polyline p;
    for(int i=0;i<20;i++) p.push_back({x+r*std::cos(i*kPi/10),y+r*std::sin(i*kPi/10)});
    if(solid) b.fill(p,true); else b.line(p,2.6,true,true);
}
inline Vec2 direction(const SimState& s,double az,double elevation) {
    auto a=rad(az),e=rad(elevation);
    auto d=aircraft_rotation(s).tmul({std::sin(a)*std::cos(e),std::cos(a)*std::cos(e),std::sin(e)});
    if(d.z<.1) return {-9999,-9999};
    constexpr double focal=36.5714*180/kPi;
    return {640+focal*d.x/d.z,329.143-focal*d.y/d.z};
}
constexpr double tapeMid=510.5, shortMid=317., fullSpan=181.6;
inline Polyline needle(double dots,bool vertical,double centre=510.,double locY=820.,double spacing=54.) {
    Polyline out;
    if(!std::isfinite(dots)) return out;
    double offset=std::clamp(dots,-2.,2.)*spacing;
    for(Vec2 p:Polyline{{0,-11},{-15,0},{0,11},{15,0},{0,-11}}) {
        if((dots>2 && p.x>0)||(dots< -2 && p.x<0)) continue;
        out.push_back(vertical?Vec2{1000+p.y,centre+offset+p.x}:Vec2{640+offset+p.x,locY+p.y});
    }
    // Drop the duplicate endpoint for either half-diamond.
    if(dots< -2) out.erase(out.begin());
    if(dots>2) out.pop_back();
    return out;
}
inline void landingScale(Canvas& b,const Frame& f,bool horizontalOnly) {
    const auto& p=f.p;
    const bool low=f.phase==Phase::Taxi;
    const bool landing=landingDisplay(f);
    const double locY=low?621.:landing?786.:820., spacing=low?34.:54.;
    const double centre=f.xwind?shortMid:tapeMid;
    auto scale=[&](double dots,bool vertical,bool blink){
        if(blink && std::fmod(f.simTime,.5)>.25) return;
        for(int i:{-2,-1,1,2}) ring(b,vertical?1000:640+i*spacing,vertical?centre+i*spacing:locY,low?6:5);
        if(vertical) b.line(Polyline{{978,centre},{1022,centre}},3,true);
        else b.line(Polyline{{640,locY-18},{640,locY+18}},3,true);
        auto diamond=needle(dots,vertical,centre,locY,spacing);
        if(!diamond.empty()) b.line(diamond,3,true);
    };
    const auto& mode=f.fma[0];
    auto has=[&](const wchar_t* token){return mode.find(token)!=mode.npos;};
    bool cat=(has(L"CAT 2")||has(L"CAT2")||has(L"CAT 3")||has(L"CAT3")) &&
        f.s.radio_alt_ft>=15 && f.s.radio_alt_ft<=1000;
    scale(p.loc,false,cat && (has(L"LOC")||has(L"LAND")||has(L"FLARE")) && std::abs(p.loc)>.25);
    if(horizontalOnly) return;
    scale(p.gs,true,cat && (has(L"G/S")||has(L"LAND")) && std::abs(p.gs)>1);
    if(!p.ident.empty()) b.text(64,758,p.ident,23,hud::kStart,true);
    if(std::isfinite(p.freq)) b.text(64,785,digits(p.freq,L"%.2f"),23,hud::kStart,true);
    if(std::isfinite(p.dme)) b.text(78,812,digits(p.dme,L"%.1f")+L" NM",23,hud::kStart,true);
    if(std::isfinite(p.course)&&std::isfinite(p.freq)&&p.hdgOK) {
        auto q=direction(f.s,p.course+f.s.hdg_true-f.s.hdg_mag,0);
        if(q.x>15 && q.x<1265) {
            b.line(Polyline{{q.x,q.y},{q.x,q.y-54}},3,true);
            b.line(Polyline{{q.x-11,q.y-18},{q.x+11,q.y-18}},3,true);
        }
    }
}
}

namespace port {
inline double targetSpeed(const Frame& f) {
    return f.phase!=Phase::Rollout && f.p.takeoff && std::isfinite(f.p.v2)?f.p.v2:f.p.speed;
}
inline void box(Canvas& b,double x,double y,double w,double h,bool fill=false) {
    Polyline points{{x-w,y-h},{x+w,y-h},{x+w,y+h},{x-w,y+h}};
    if(fill) b.fill(points,true); else b.line(points,2.5,true,true);
}
// DSC-34-SURV-70a-20-30, PDF 13-14. Trend is the predicted IAS change in 10 s.
inline bool speedTrendVisible(bool visible,double change) {
    return std::isfinite(change) && (visible ? std::abs(change)>=1 : std::abs(change)>2);
}
inline std::wstring metricDigits(double meters,double feet) {
    if(!std::isfinite(meters)) meters=10*std::round(feet*.03048);
    return digits(meters==0?0:meters,L"%05.0f");
}
// Both short tapes sit just above the aircraft reference. Keep baro and wind
// anchored to the full display (DSC-34-SURV-70a-20-40, PDF 40, 42).

constexpr double speedHalf=21*4.25, altHalf=250*.32;
// Keep the horizon out of the two instrument strips, including in a bank.
// Work in the same angular canvas as the flight path symbols.
inline void flightHorizon(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    const bool reduced=f.declutter==2;
    const bool shortSpeed=f.xwind || reduced;
    const double mid=shortSpeed?shortMid:tapeMid;
    const double sh=shortSpeed?speedHalf:fullSpan, ah=f.xwind?altHalf:fullSpan;
    const bool altitude=!reduced && f.phase!=Phase::Rollout;
    Polyline left{{50,mid-sh},{168,mid-sh},{168,mid+sh},{50,mid+sh}};
    const double altBottom=mid+ah+(f.xwind && f.p.altitude<f.s.ind_alt_ft-250 && !f.p.metric?34:0);
    Polyline right{{1024,mid-ah},{1157,mid-ah},{1157,altBottom},{1024,altBottom}};
    Polyline line{direction(s,s.hdg_true-30,0),direction(s,s.hdg_true+30,0)};
    for(const auto& part:clip_segments_outside(line,left)) {
        if(!altitude) b.line(part,2.6,true);
        else for(const auto& segment:clip_segments_outside(part,right)) b.line(segment,2.6,true);
    }
    if(reduced || !f.p.hdgOK) return;
    auto obscured=[&](Vec2 p) {
        return (p.x>=50 && p.x<=188 && std::abs(p.y-mid)<=sh+3) ||
               (altitude && p.x>=1024 && p.x<=1157 && p.y>=mid-ah-3 && p.y<=altBottom+3);
    };
    const int start=int(std::floor(s.hdg_mag/5))*5;
    for(int h=start-20;h<=start+20;h+=5) {
        double az=s.hdg_true+h-s.hdg_mag;
        auto tick=direction(s,az,0);
        auto end=direction(s,az,h%10?-.22:-.35);
        if(obscured(tick) || obscured(end)) continue;
        b.line(Polyline{tick,end},2.4,true);
        if(h%10) continue;
        auto label=direction(s,az,-.76);
        if(obscured(label)) continue;
        auto l=direction(s,az-.5,0),r=direction(s,az+.5,0);
        b.text(label.x,label.y+8,digits((h+360)%360/10,L"%02.0f"),21,hud::kMid,true,
               deg(std::atan2(r.y-l.y,r.x-l.x)),0);
    }
}
// DSC-34-SURV-70a-20-30 PDF 12-13. The track diamond is needed near
// the horizon. The wider landing band includes the sampled 3-degree final.
inline void headingReferences(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    auto at=[&](double az,double offset){return direction(s,az,offset/36.5714);};
    b.line(Polyline{at(s.hdg_true,16),at(s.hdg_true,-15)},2.6,true);
    if(!std::isfinite(s.trk_true) || s.gs_kt<=0 ||
       std::abs(deg(std::atan2(s.vy_fps*.3048,s.gs_kt*1852./3600)))>(landingDisplay(f)?3.5:1.)) return;
    double t=s.trk_true;
    if(std::abs(wrap180(t-s.hdg_true))>12.) return;
    b.line(Polyline{at(t,-17),at(t+.2,-25),at(t,-33),at(t-.2,-25)},2.6,true,true);
}
inline void tapes(Canvas& b,hud::Scene& inverse,const Frame& f,double airTime,bool altVisible,double trend) {
    const auto& p=f.p;
    const auto& s=f.s;
    const double mid=f.xwind?shortMid:tapeMid;
    const double x=141, a=1113;
    if(altVisible && p.altOK) {
        const double span=f.xwind?altHalf:fullSpan, top=mid-span, bot=mid+span;
        // DSC-34-SURV-70a-20-30 PDF 19-20. Reserve two target rows above the baro.
        const double baroY=tapeMid+fullSpan+(p.metric?100:72);
        if(p.stdBaro || s.baro_mb>0) {
            const double bx=p.metric && p.stdBaro?a-39:a-18;
            b.text(bx,baroY,p.stdBaro?L"STD":L"QNH "+digits(s.baro_mb),26,hud::kMid,true);
            if(p.stdBaro) box(b,bx,baroY-10,31,17);
        }
        if(p.metric && std::isfinite(s.ind_alt_ft))
            b.text(a-5,baroY+36,metricDigits(p.currentM,s.ind_alt_ft)+L" M",26,hud::kMid,true);
        if(std::isfinite(p.altitude)) {
            double y=mid-(p.altitude-s.ind_alt_ft)*.32;
            bool outside=f.xwind?(y<top || y>bot):(y<top+17 || y>bot-17);
            auto label=p.fl?L"FL"+digits(p.altitude/100,L"%03.0f"):digits(p.altitude);
            if(p.metric) {
                const bool above=p.altitude>s.ind_alt_ft;
                // Keep the lower metric pair clear of the horizon under short tapes.
                const double first=above?top-44:tapeMid+fullSpan+29;
                auto meters=metricDigits(p.targetM,p.altitude)+L"M";
                label+=L"/";
                b.text(a-10,first,above?meters:label,26,hud::kMid,true);
                b.text(a-10,first+31,above?label:meters,26,hud::kMid,true);
                if(p.altConstraint) box(b,a-10,first+6,57,31);
            } else if(outside) b.text(a-18,y<mid?top-10:bot+30,label,27,hud::kMid,true);
            if(!outside) {
                // At capture, the rolling digits supply the value. Bracket
                // their left edge instead of placing a target on the VS needle.
                if(!s.on_ground && std::abs(p.altitude-s.ind_alt_ft)<10) {
                    const double left=a-(std::abs(s.ind_alt_ft)>=10000?90:78);
                    for(double side:{-1.,1.}) {
                        double edge=mid+side*38;
                        b.line(Polyline{{left+28,edge},{left,edge},{left,mid+side*7},
                                         {left+7,mid}},p.altManaged?6:3,true);
                    }
                } else if(!p.metric && !s.on_ground) {
                    double tx=a-129;
                    box(b,tx,y,47,16,p.altManaged);
                    if(p.altManaged) { inverse.has_main=true; inverse.rgb[1]=0; inverse.outline=0; }
                    (p.altManaged?inverse.main:b).text(tx,y+8,label,23,hud::kMid,true);
                } else {
                    box(b,a+(s.on_ground?53:-96),y,12,15,p.altManaged);
                    if(!p.metric) b.text(a-156,y+8,label,22,hud::kEnd,true);
                }
            }
        }
    }
    if(!p.iasOK) return;
    const double span=f.xwind?speedHalf:fullSpan, top=mid-span, bot=mid+span;
    const double ias=std::max(30.,s.ias_kt);
    auto pos=[&](double v){return mid-(v-ias)*4.25;};
    auto inside=[&](double y){return f.xwind?(y>=top && y<=bot):(y>=top+4 && y<=bot-4);};
    {
        b.line(Polyline{{x,top},{x,bot}},3,true);
        for(double edge:{top,bot}) b.line(Polyline{{x-(s.on_ground?60:79),edge},{x+20,edge}},3,true);
        for(int v=std::max(30,int(ias/10)*10-40);v<=ias+43;v+=10) {
            double tick=pos(v);
            if(!inside(tick) || (f.xwind && std::abs(tick-mid)<26)) continue;
            b.line(Polyline{{x-8,tick},{x,tick}},3,true);
            if(v%20==0)
                b.text(x-19,std::clamp(tick,top+14,bot-14)+9,digits(v,L"%03.0f"),26,hud::kEnd,true);
        }
        b.line(Polyline{{x-88,mid},{x-77,mid}},3,true);
        if(f.xwind) {
            box(b,x-39,mid,30,16);
            b.text(x-39,mid+9,digits(ias,L"%03.0f"),27,hud::kMid,true);
        }
        b.line(Polyline{{x-(f.xwind?9:23),mid},{x+10,mid}},3,true);
        b.fill({{x+8,mid},{x+19,mid-5},{x+19,mid+5}},true);
        if(trend!=0) {
            double tip=std::clamp(pos(std::max(30.,ias+trend)),top,bot);
            double base=tip+std::copysign(std::min(13.,std::abs(tip-mid)),trend);
            if(f.xwind) {
                b.line(Polyline{{x-77,mid},{x-77,tip},{x-83,base},{x-77,tip},{x-71,base}},2.5,true);
            } else if(s.on_ground) {
                b.line(Polyline{{x-11,mid},{x-11,tip}},2.5,true);
                b.line(Polyline{{x-17,base},{x-11,tip},{x-5,base}},2.5,true);
            } else {
                b.line(Polyline{{x-15,mid},{x-15,base}},3,true);
                b.fill({{x-15,tip},{x-20,base},{x-10,base}},true);
            }
        }
        if(s.mach>.5) b.text(x,tapeMid+fullSpan+83,digits(s.mach,L"%.3f").substr(1),26,hud::kMid,true);
    }
    double target=targetSpeed(f),y=pos(target);
    // DSC-34-SURV-70a-20-50, PDF 44/46. Reserve separate rows for V2 and V1.
    const bool groundTO=s.on_ground && p.takeoff && !f.xwind;
    if(groundTO && std::isfinite(p.v2) && y<top+4) {
        // Reverse video above the tape. Keep the same projection and clipping.
        inverse.has_main=true;
        inverse.rgb[1]=0;
        inverse.outline=0;
        b.fill({{x-30,top-30},{x+18,top-30},{x+18,top},{x-30,top}},true);
        inverse.main.text(x-6,top-6,digits(target),24,hud::kMid,true);
    } else if(inside(y)) {
        Polyline triangle{{x-3,y},{x+26,y-14},{x+26,y+14}};
        if(p.managed) b.fill(triangle,true); else b.line(triangle,3,true,true);
    } else if(std::isfinite(target))
        b.text(x,y<mid?top-9:bot+30,digits(target),26,hud::kMid,true);
    if(f.phase==Phase::Rollout) return; // No airborne limits or stale takeoff flags.
    if(!s.on_ground && airTime>=10 && !p.stallMode && pos(p.vls)<bot) {
        double start=std::max(top,pos(p.vls));
        box(b,x+6,(bot+start)/2,5,(bot-start)/2);
        if(pos(p.prot)<bot) b.line(Polyline{{x+6,std::max(top,pos(p.prot))},{x+6,bot}},8,true,false,true);
        if(pos(p.alpha)<bot) b.line(Polyline{{x+6,std::max(top,pos(p.alpha))},{x+6,bot}},9,true);
    }
    if(p.stallMode && airTime>=5 && pos(p.stall)<bot)
        b.line(Polyline{{x+6,std::max(top,pos(p.stall))},{x+6,bot}},9,true);
    if(pos(p.vmax)>top)
        b.line(Polyline{{x+6,top},{x+6,std::min(bot,pos(p.vmax))}},9,true,false,true);
    if(inside(pos(p.vmo+6))) {
        double limit=pos(p.vmo+6);
        b.line(Polyline{{x+12,limit},{x+27,limit}},4,true);
    }
    if(s.on_ground && p.takeoff && std::isfinite(p.v1) && pos(p.v1)<bot) {
        y=pos(p.v1);
        if(y<top+4)
            b.text(x+7,top+26,digits(p.v1),24,hud::kStart,true);
        else {
            b.line(Polyline{{x-5,y},{x+15,y}},3,true);
            b.text(x+18,std::clamp(y,top+15,bot-13)+8,L"1",24,hud::kStart,true);
        }
    }
    if((p.takeoff||f.goAround)&&inside(pos(p.vr))) ring(b,x+3,pos(p.vr),9);
    if(p.flap==0 && inside(pos(p.gd))) ring(b,x+18,pos(p.gd),8);
    if(p.flap>.1 && p.flap<.9) {
        bool slat=p.flap<.4;
        y=pos(slat?p.vs:p.vf);
        if(inside(y)) b.text(x+17,y+7,slat?L"S":L"F",24,hud::kStart,true);
    }
    if(p.flap<.9 && s.ind_alt_ft<15000 && inside(pos(p.vfe)))
        for(double d:{-4.,4.}) b.line(Polyline{{x+3,pos(p.vfe)+d},{x+25,pos(p.vfe)+d}},3,true);
}
// The convex glass clips the texture after rendering. Intersect its vertical
// sections at both outer arms, allowing for stroke width and a small inset.
inline double energyY(const Polyline& rim,double x,double requested) {
    double top=164, bottom=974;
    for(double edge:{x-74,x+74}) {
        double low=1024, high=0;
        for(size_t i=0;i<rim.size();++i) {
            auto a=rim[i], b=rim[(i+1)%rim.size()];
            if(a.x>b.x) std::swap(a,b);
            if(edge<a.x || edge>b.x || a.x==b.x) continue;
            double y=a.y+(edge-a.x)*(b.y-a.y)/(b.x-a.x);
            low=std::min(low,y);
            high=std::max(high,y);
        }
        if(low<high) {
            top=std::max(top,low+16);
            bottom=std::min(bottom,high-16);
        }
    }
    return top<=bottom?std::clamp(requested,top,bottom):std::clamp(requested,164.,974.);
}

// DSC-34-SURV-70a-20-30 PDF 24-25. Keep the tips just outside the 48-unit wings.
inline void energy(Canvas& b,const Frame& f,const Guidance& g,double x,double y,double rawX,double rawY) {
    const double dy=36.5714*g.energyDegrees(f.s.on_ground);
    const double ey=energyY(f.paneCanvas,x,rawY-dy);
    const bool limited=!f.s.on_ground && std::abs(g.energyRate)>6;
    for(double k:{-1.,1.}) {
        const Vec2 tip{x+k*53,ey};
        if(!limited && x==rawX && ey==rawY-dy) {
            b.line(Polyline{{x+k*69,ey-11},tip,{x+k*69,ey+11}},3,true);
        } else {
            // The renderer's standard 18-unit dash would fill almost an entire arm.
            for(double side:{-1.,1.}) {
                const Vec2 arm{k*16,side*11};
                // Shorter than one dash: use flat caps so the gaps survive downsampling.
                for(double t:{0.,.4,.8})
                    b.line(Polyline{tip+t*arm,tip+(t+.2)*arm},3,true,false,true);
            }
        }
    }
    const double delta=f.s.ias_kt-targetSpeed(f);
    if(f.s.on_ground||!f.p.iasOK||!std::isfinite(delta)||std::abs(delta)<.5) return;
    const double h=std::clamp(delta,-20.,20.)*3;
    b.line(Polyline{{x-46,y},{x-46,y-h},{x-36,y-h},{x-36,y}},3,true,false,std::abs(delta)>20);
    if(std::abs(delta)>10) {
        double t=y-std::copysign(30.,delta);
        b.line(Polyline{{x-46,t},{x-36,t}},2,true);
    }
}
}

namespace port {
inline bool rolling(const Frame& f) {
    return f.phase==Phase::Rollout || f.phase==Phase::Rejected;
}
// DSC-34-SURV-70a-20-30, PDF 34. The readout uses true north, the arrow is nose-relative.
inline void windIndicator(Canvas& b,const Frame& f) {
    const auto& s=f.s;
    if(f.phase==Phase::Taxi || f.declutter==2) return;
    const double x=landingDisplay(f)?322:s.on_ground?295:362;
    if(!std::isfinite(s.wind_dir) || !std::isfinite(s.wind_kt) || s.wind_kt<0) {
        b.text(x,246,L"---/--",23,hud::kMid,true);
        return;
    }
    double wd=std::fmod(std::round(s.wind_dir)+360.,360.);
    b.text(x,246,digits(wd,L"%03.0f")+L"/"+digits(s.wind_kt),23,hud::kMid,true);
    if(s.wind_kt<=2 || !f.p.hdgOK) return;
    double angle=rad(s.wind_dir-s.hdg_true),dx=-std::sin(angle),dy=std::cos(angle);
    auto pt=[&](double along,double side){return Vec2{x+along*dx-side*dy,275+along*dy+side*dx};};
    b.line(Polyline{pt(-17,0),pt(17,0)},3,true);
    b.fill({pt(17,0),pt(3,-7),pt(3,7)},true);
}
inline void groundSymbols(Canvas& b,const Frame& f,const Guidance& g) {
    if(f.phase==Phase::Taxi) b.text(207,437,L"GS "+digits(f.s.gs_kt),24,hud::kStart,true);
    const bool low=f.phase==Phase::Taxi;
    // Negative pitch rungs: short outer hook and two separated horizontal strokes.
    if(!rolling(f) && !f.taxiReduced && f.p.attOK) {
        for(int pitch : {-5,-10,-15}) {
            for(double side : {-1.,1.}) {
                auto at=[&](double offset) {
                    return direction(f.s,f.s.hdg_true+side*offset,pitch);
                };
                auto outer=at(3.85);
                if(outer.y<130 || outer.y>1000) continue;
                b.line(Polyline{{outer.x,outer.y-11},outer,at(3.68)},3.4,true);
                b.line(Polyline{at(3.51),at(3.09)},3.4,true);
                b.line(Polyline{at(2.93),at(2.43)},3.4,true);
                auto label=at(4.13);
                b.text(label.x,label.y+9,digits(pitch),27,side<0?hud::kEnd:hud::kStart,true);
            }
        }
    }
    if(!rolling(f)) {
        const double y=low?842.:909.;
        b.line(Polyline{{578,y},{702,y}},3,true);
        b.line(Polyline{{640,y},{640,y-26}},3,true);
    }
    const auto& mode=f.fma[0];
    bool runwayMode=f.phase==Phase::Takeoff && mode.find(L"RWY")!=mode.npos && mode.find(L"RWY TRK")==mode.npos;
    bool rolloutMode=rolling(f) && mode.find(L"ROLL OUT")!=mode.npos;
    if(f.p.attOK && f.p.hdgOK && std::isfinite(f.p.loc) && (runwayMode || rolloutMode)) {
        auto q=direction(f.s,f.s.hdg_true,0);
        b.line(Polyline{{q.x-13,q.y+57},{q.x,q.y+76},{q.x+13,q.y+57}},3,true,true);
        if(f.fd && std::isfinite(f.p.yaw)) {
            double x=q.x+f.p.yaw*180,y=q.y+119;
            b.line(Polyline{{x-6,y+27},{x-6,y-15},{x,y-28},{x+6,y-15},{x+6,y+27}},3,true,true);
        }
    }
    if(!rolling(f)) return;
    b.text(207,437,L"GS "+digits(f.s.gs_kt),24,hud::kStart,true);
    if(g.accel>=0) return;
    // Approximate scale in m/s^2. The manual does not specify the display gain.
    for(int i=1;i<=3;i++) {
        if(f.p.brake && i!=3 && i!=f.p.brake) continue;
        double y=f.phase==Phase::Rollout?495+70.*i:510+60.*i;
        if(i==3) b.line(Polyline{{191,y-9},{223,y-9}},3,true);
        b.text(277,y,i==1?L"LOW":i==2?L"MED":L"MAX",24,hud::kMid,true);
        if(i==f.p.brake) box(b,277,y-9,30,16);
    }
    double y=490+std::clamp(-g.accel*42.,0.,265.);
    b.line(Polyline{{190,490},{224,490}},3,true);
    if(y>495) b.line(Polyline{{207,490},{207,y},{192,y-19},{207,y},{222,y-19}},3,true);
}
// DSC-34-SURV-70a-20-30, PDF 31 and 33. Signed elevation, not measured FPV.
inline double finalFpa(const Frame& f) {
    if(f.ls && std::isfinite(f.p.slope)) return -f.p.slope;
    return f.p.trkFpa?f.p.selectedFpa:-3.;
}
inline bool showFinalFpa(const Frame& f,const Guidance& g) {
    return !f.s.on_ground && f.phase==Phase::Flight && f.fmsApproach &&
        (f.ls || (f.gps && ((!f.fd && !f.ap) || f.declutter==2))) &&
        !f.goAround && !g.flare && f.p.attOK && std::isfinite(finalFpa(f));
}
inline void finalFpaSymbol(Canvas& b,const Frame& f) {
    const double angle=finalFpa(f);
    auto at=[&](double offset){return direction(f.s,f.s.trk_true+offset,angle);};
    auto left=at(-2.8), right=at(2.8);
    if(left.x==-9999 || right.x==-9999) return;
    b.line(Polyline{left,at(-1.65)},2.6,true);
    b.line(Polyline{at(1.65),right},2.6,true);
    b.text(right.x+8,right.y+8,f.ls?L"LS":digits(angle,L"%.1f"),22,hud::kStart,true);
}
inline void approach(Canvas& b,const Frame& f,const Guidance& g,const Runway* runway) {
    if(!runway || !f.ls || !f.p.attOK || !f.p.hdgOK) return;
    const auto& s=f.s;
    const auto& p=f.p;
    const auto& r=*runway;
    double crs=std::isfinite(p.course)?p.course+s.hdg_true-s.hdg_mag:r.hdg;
    if(std::abs(wrap180(crs-r.hdg))>15) return;
    auto offset=f.geometry->centre;
    auto eye=aircraft_rotation(s)*Vec3{s.cam_eye_x,s.cam_eye_y,s.cam_eye_z};
    double a=rad(r.hdg),h=s.alt_ft*.3048+eye.z-r.alt_m;
    double along=(offset.x-eye.x)*std::sin(a)+(offset.y-eye.y)*std::cos(a);
    double right=axisRight(offset,eye,r.hdg);
    if(h<=0 || along<=0) return;
    // The transmitter anchors the beam even on an offset approach. Dots
    // control validity and flashing only, never a guessed angular scale.
    if(f.geometry->station && std::isfinite(p.course) && std::isfinite(p.loc) &&
       !(g.excessSince>=0 && f.simTime-g.excessSince>2 && std::fmod(f.simTime,.5)>.25)){
        auto station=*f.geometry->station;
        double farDistance=(station.x-eye.x)*std::sin(rad(crs))+(station.y-eye.y)*std::cos(rad(crs));
        double beamOffset=axisRight(station,eye,crs);
        auto axis=[&](double d) {
            auto range=std::hypot(d,beamOffset);
            return direction(s,crs+deg(std::atan2(beamOffset,d)),-deg(std::atan2(h+range*range/(2*kEarthRadius),range)));
        };
        auto near=axis(std::max(h*2.5,10.)),far=axis(farDistance);
        if(farDistance>0 && near.x>-5000 && far.x>-5000) b.line(Polyline{near,far},2.6,true);
    }
    // Estimated G/S angular scale, positive needle down. Reject off-pavement intersections.
    if(!std::isfinite(p.gs) || !std::isfinite(p.loc) || std::abs(p.gs)>2) return;
    const double descent=-finalFpa(f)+p.gs*.35;
    if(!(descent>0)) return;
    double dist=h/std::tan(rad(descent));
    if(std::abs(dist-along)>r.length*.5) return;
    // FCOM DSC-34-SURV-70a-20-30 P 24/30 (2). Project both edges so
    // the touchdown bars bank with the runway. Keep a visible gap at range.
    auto edge=[&](double lateral) {
        return direction(s,r.hdg+deg(std::atan2(lateral,dist)),
                         -deg(std::atan2(h,std::hypot(dist,lateral))));
    };
    auto left=edge(right-r.width*.5),rightEdge=edge(right+r.width*.5);
    if(left.x<-5000 || rightEdge.x<-5000) return;
    double dx=rightEdge.x-left.x,dy=rightEdge.y-left.y;
    double span=std::hypot(dx,dy);
    if(!(span>0)) return;
    double inset=std::min(8.,(span-8.)*.5);
    for(int side:{-1,1}) {
        auto anchor=side<0?left:rightEdge;
        auto at=[&](double d) {
            return Vec2{anchor.x+side*dx*d/span,anchor.y+side*dy*d/span};
        };
        b.line(Polyline{at(-inset),at(16.-inset)},3,true);
    }
}
inline void reducedSpeed(Canvas& b,const Frame& f) {
    const double v=f.s.ias_kt;
    const double mid=shortMid;
    b.text(105,mid+10,digits(v,L"%03.0f"),28,hud::kMid,true);
    box(b,105,mid,30,16);
    b.line(Polyline{{141,mid-speedHalf},{141,mid+speedHalf}},3,true);
    for(double y:{mid-speedHalf,mid+speedHalf}) b.line(Polyline{{65,y},{161,y}},3,true);
    for(int i=std::max(30,int(v/10)*10-20);i<=v+21;i+=10) {
        double y=mid-(i-v)*4.25;
        if(std::abs(y-mid)<26 || std::abs(y-mid)>speedHalf-4) continue;
        b.line(Polyline{{131,y},{151,y}},3,true);
        if(i%20==0) b.text(122,y+8,digits(i,L"%03.0f"),24,hud::kEnd,true);
    }
}
}

namespace port {
inline void nonPrecision(Canvas& b,const Pfd& p) {
    for(int i:{-2,-1,1,2}) {
        double d=i*54.;
        b.line(Polyline{{640+d,815},{640+d,825}},3,true);
        b.line(Polyline{{995,510+d},{1005,510+d}},3,true);
    }
    b.line(Polyline{{640,800},{640,840}},3,true);
    b.line(Polyline{{980,510},{1020,510}},3,true);
    if(std::isfinite(p.ldev)) box(b,640+54*std::clamp(p.ldev,-2.,2.),820,9,15);
    if(std::isfinite(p.vdev)) box(b,1000,510+54*std::clamp(p.vdev,-2.,2.),15,9);
}
}
