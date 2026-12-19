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
    const double tip=std::copysign(15.,dots);
    Polyline shape{{0,-11},{tip,0},{0,11}};
    if(std::abs(dots)<=2) {shape.push_back({-tip,0});shape.push_back({0,-11});}
    for(auto p:shape)
        out.push_back(vertical?Vec2{1000+p.y,centre+offset+p.x}:Vec2{640+offset+p.x,locY+p.y});
    return out;
}
inline void landingScale(Canvas& b,const Frame& f,const Guidance& g,bool horizontalOnly) {
    const auto& p=f.p;
    const bool low=f.phase==Phase::Taxi;
    const bool landing=landingDisplay(f);
    const double locY=low?621.:landing?786.:820., spacing=low?34.:54.;
    const double centre=f.xwind?shortMid:tapeMid;
    auto scale=[&](double dots,bool vertical,double since){
        if(!Guidance::steadyOrBright(since,f.simTime)) return;
        if(!std::isfinite(dots) && !f.s.on_ground) {
            if(vertical) {
                for(int j=0;j<3;++j) b.text(1000,centre-17+25*j,std::wstring(1,L"G/S"[j]),24,hud::kMid,true);
            } else b.text(640,locY+9,L"LOC",25,hud::kMid,true);
            return;
        }
        for(int i:{-2,-1,1,2}) ring(b,vertical?1000:640+i*spacing,vertical?centre+i*spacing:locY,low?6:5);
        if(vertical) b.line(Polyline{{978,centre},{1022,centre}},3,true);
        else b.line(Polyline{{640,locY-18},{640,locY+18}},3,true);
        auto diamond=needle(dots,vertical,centre,locY,spacing);
        if(!diamond.empty()) b.line(diamond,3,true);
    };
    scale(p.loc,false,g.locScaleSince);
    if(horizontalOnly) return;
    scale(p.gs,true,g.gsScaleSince);
    if(!p.marker.empty()) b.text(1090,891,p.marker,23,hud::kMid,true);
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

constexpr double speedHalf=10*4.25, altHalf=250*.32;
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
    const bool gsScale=!reduced && !s.on_ground && (f.ls || f.p.npa) && f.phase!=Phase::Takeoff;
    if(gsScale) for(int j:{0,3}) right[j].x=972;
    Polyline line{direction(s,s.hdg_true-30,0),direction(s,s.hdg_true+30,0)};
    for(const auto& part:clip_segments_outside(line,left)) {
        if(!altitude) b.line(part,2.6,true);
        else for(const auto& segment:clip_segments_outside(part,right)) b.line(segment,2.6,true);
    }
    if(reduced || !f.p.hdgOK) return;
    auto obscured=[&](Vec2 p) {
        return (gsScale && p.x>949 && p.x<1030 && std::abs(p.y-mid)<150) ||
               (!reduced && f.fmsApproach && p.x>184 && p.x<320 && std::abs(p.y-mid+48)<52) ||
               (p.x>=50 && p.x<=188 && std::abs(p.y-mid)<=sh+3) ||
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
    if(std::isfinite(f.p.headingTarget)) {
        const double offset=wrap180(f.p.headingTarget-s.hdg_mag);
        auto q=at(s.hdg_true+std::clamp(offset,-12.,12.),0);
        if(std::abs(offset)<=12)
            b.line(Polyline{{q.x,q.y-2},{q.x-10,q.y-20},{q.x+10,q.y-20}},3,true,true);
        else b.text(q.x,q.y-12,digits(f.p.headingTarget,L"%03.0f"),23,hud::kMid,true);
    }
    if(!std::isfinite(s.trk_true) || s.gs_kt<=0) return;
    double t=s.trk_true;
    // Do not put a second diamond inside the FPV (CSN 24508, fig 135).
    const double path=deg(std::atan2(s.vy_fps*.3048,s.gs_kt*1852./3600));
    if(std::abs(path)>(landingDisplay(f)?3.5:1.)) return;
    const auto marker=at(t,-25), fpv=direction(s,t,path);
    if(std::hypot(marker.x-fpv.x,marker.y-fpv.y)<26) return;
    if(std::abs(wrap180(t-s.hdg_true))>12.) return;
    b.line(Polyline{at(t,-17),at(t+.2,-25),at(t,-33),at(t-.2,-25)},2.6,true,true);
}
// CSN 13228. The bug lives between the G/S scale and the rolling window.
inline void altitudeBug(Canvas& b,double y,bool managed,double right) {
    constexpr double left=1029;
    for(double k:{-1.,1.}) {
        Polyline part{{left+5,y},{left,y+k*6},{left,y+k*29},{right,y+k*29},{right,y+k*11}};
        if(managed) {
            b.fill({{left+5,y},{left,y+k*6},{left,y+k*29},{left+10,y+k*29},{left+10,y}},true);
            if(right>left+10) b.fill({{left+10,y+k*11},{left+10,y+k*29},{right,y+k*29},{right,y+k*11}},true);
        }
        b.line(part,2.5,true);
    }
}
inline void reverseLabel(Canvas& b,hud::Scene& inverse,double x,double y,const std::wstring& str,double size) {
    box(b,x,y-size*.35,str.size()*size*.31+4,size*.51,true);
    inverse.has_main=true; inverse.rgb[1]=0; inverse.outline=0;
    inverse.main.text(x,y,str,size,hud::kMid,true);
}
// DSC-34-SURV-70a-20-30, PDF 14-15. Continuous sides with alternating
// filled and hollow cells. Keep the first solid block on the speed limit.
inline void speedBand(Canvas& b,double x,double top,double bottom,bool upper) {
    if(!(bottom>top)) return;
    const double length=bottom-top;
    box(b,x,(top+bottom)/2,5,length/2);
    for(double d=0;d<length;d+=20) {
        const double h=std::min(12.,length-d);
        box(b,x,upper?bottom-d-h/2:top+d+h/2,5,h/2,true);
    }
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
        // FMS profile deviation uses the altitude tape, independently of the NPA box.
        const double diff=p.profile-s.ind_alt_ft;
        if(std::isfinite(diff) && !(std::abs(p.profile-p.altitude)<120) && !f.xwind && !f.goAround && !s.on_ground) {
            const double side=diff>0?-1.:1., py=mid+side*span;
            if(std::abs(diff)<=540) ring(b,1038,mid-diff*.32,7);
            else {
                Polyline arc;
                for(int i=0;i<=12;++i) arc.push_back({1038+8*std::cos(i*kPi/12),py-side*8*std::sin(i*kPi/12)});
                b.line(arc,2.5,true,true);
                b.text(1025,py+7,digits(std::min(99.,std::abs(diff)/100),L"%02.0f"),21,hud::kEnd,true);
            }
        }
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
            } else if(outside) {
                const double base=y<mid?top-10:bot+30;
                if(p.altManaged) reverseLabel(b,inverse,a-18,base,label,27);
                else b.text(a-18,base,label,27,hud::kMid,true);
            }
            if(!outside) {
                const bool close=std::abs(y-mid)<51;
                altitudeBug(b,y,p.altManaged,close?(std::abs(s.ind_alt_ft)>=10000?1041.:1053.):1058.);
                // Multiples of 500 already have tape numerals. Keep the drum unobstructed.
                if(std::abs(y-mid)>34 && std::abs(std::remainder(p.altitude,500.))>=90)
                    b.text(a-12,y+8,digits(p.altitude/100),23,hud::kEnd,true);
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
    if(!s.on_ground && p.managed && f.fma[0].find(L"DES")!=std::wstring::npos &&
       p.econMin<target && target<p.econMax)
        for(double speed:{p.econMin,p.econMax}) if(inside(pos(speed)))
            b.line(Polyline{{x+3,pos(speed)},{x+28,pos(speed)}},5,true);
    if(!s.on_ground && f.fmsApproach && !f.goAround && !f.xwind && std::isfinite(s.gs_kt))
        b.text(207,mid-42,L"GS "+digits(s.gs_kt),24,hud::kStart,true);
    if(f.phase==Phase::Rollout) return; // No airborne limits or stale takeoff flags.
    if(!s.on_ground && airTime>=10 && !p.stallMode && pos(p.vls)<bot) {
        double start=std::max(top,pos(p.vls));
        box(b,x+6,(bot+start)/2,5,(bot-start)/2);
        if(pos(p.prot)<bot) speedBand(b,x+6,std::max(top,pos(p.prot)),bot,false);
        if(pos(p.alpha)<bot) b.line(Polyline{{x+6,std::max(top,pos(p.alpha))},{x+6,bot}},9,true);
    }
    if(p.stallMode && airTime>=5 && pos(p.stall)<bot)
        speedBand(b,x+6,std::max(top,pos(p.stall)),bot,false);
    if(pos(p.vmax)>top)
        speedBand(b,x+6,top,std::min(bot,pos(p.vmax)),true);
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
    if(f.phase==Phase::Taxi || f.declutter==2 || !f.p.iasOK || !(s.ias_kt>100)) return;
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
            Polyline bar{{x-6,y+27},{x-6,y-15},{x,y-28},{x+6,y-15},{x+6,y+27}};
            if(f.p.betaTarget) b.fill(bar,true); else b.line(bar,3,true,true);
        }
    }
    if(!rolling(f)) return;
    b.text(207,437,L"GS "+digits(f.s.gs_kt),24,hud::kStart,true);
    for(int i=0;i<2;++i) {
        using R=Pfd::Reverse;
        auto r=f.p.reversers[i];
        if(r==R::Stowed) continue;
        double x=i?669:611;
        constexpr double cy=213;
        if(r==R::Transit) {
            for(double side:{-1.,1.}) for(double start:{-16.,-4.,8.}) {
                b.line(Polyline{{x+start,cy+16*side},{x+start+8,cy+16*side}},2.5,true);
                b.line(Polyline{{x+16*side,cy+start},{x+16*side,cy+start+8}},2.5,true);
            }
        } else {
            box(b,x,cy,16,16);
            if(r==R::Deployed) b.text(x,cy+9,L"R",24,hud::kMid,true);
            else for(double side:{-1.,1.})
                b.line(Polyline{{x-16,cy+side*16},{x+16,cy-side*16}},2.5,true);
        }
    }
    if(g.accel>=0) return;
    if(f.p.brake==1 || f.p.brake==2) {
        const double y=f.p.brake==1?565.:635.;
        box(b,277,y-9,30,16);
        b.text(277,y,f.p.brake==1?L"LOW":L"MED",24,hud::kMid,true);
    }
    double y=490+std::clamp(-g.accel*42.,0.,265.);
    if(f.phase==Phase::Rejected && f.p.brake==3) b.text(207,y+30,L"RTO",23,hud::kMid,true);
    b.line(Polyline{{190,490},{224,490}},3,true);
    if(y>495) b.line(Polyline{{207,490},{207,y},{192,y-19},{207,y},{222,y-19}},3,true);
}
// DSC-34-SURV-70a-20-30, PDF 31 and 33. Signed elevation, not measured FPV.
inline double finalFpa(const Frame& f) {
    if(f.ls && std::isfinite(f.p.slope)) return -f.p.slope;
    if(std::isfinite(f.procedureFpa)) return f.procedureFpa;
    return f.p.trkFpa?f.p.selectedFpa:-3.;
}
inline bool showFinalFpa(const Frame& f,const Guidance& g) {
    return !f.s.on_ground && f.phase==Phase::Flight && f.fmsApproach &&
        (f.ls || (f.p.trkFpa && std::isfinite(f.p.selectedFpa) && !std::isfinite(f.procedureFpa)) ||
         ((f.gps || f.p.npa) && ((!f.fd && !f.ap) || f.declutter==2))) &&
        !f.goAround && !g.flare && f.p.attOK && std::isfinite(finalFpa(f));
}
inline void finalFpaSymbol(Canvas& b,hud::Scene& inverse,const Frame& f,const Guidance& g) {
    // During the temporary FPD selection cue, the director owns the value.
    // Avoid drawing two points and two angles at the same elevation.
    if(!f.ls && !std::isfinite(f.procedureFpa) && g.showDirector &&
       f.simTime<g.fpaUntil && f.fma[0].find(L"FPA")!=std::wstring::npos) return;
    const double angle=finalFpa(f);
    auto at=[&](double offset){return direction(f.s,f.s.trk_true+offset,angle);};
    // CSN 24508, illustration 135. The 5 degree rung is 112 image pixels
    // below the horizon. Each LS segment spans about 47 px beyond a 56 px gap.
    const double inner=f.ls?2.5:1.65, outer=f.ls?4.6:2.8;
    auto left=at(-outer), right=at(outer);
    if(left.x==-9999 || right.x==-9999) return;
    // Only the short touchdown ticks may straddle a runway edge. Trim the
    // longer FPA strokes against the projected outline on wide/offset finals.
    Polyline pavement;
    if(f.ls && f.geometry) {
        const auto& r=f.geometry->runway;
        const auto& s=f.s;
        const auto eye=aircraft_rotation(s)*Vec3{s.cam_eye_x,s.cam_eye_y,s.cam_eye_z};
        const double a=rad(r.hdg);
        const auto c=f.geometry->centre;
        for(auto sign:Polyline{{-1,-1},{1,-1},{1,1},{-1,1}}) {
            const double d=sign.y*r.length*.5,w=sign.x*r.width*.5;
            double east=c.x-eye.x+d*std::sin(a)+w*std::cos(a);
            double north=c.y-eye.y+d*std::cos(a)-w*std::sin(a);
            double range=std::hypot(east,north);
            double height=s.alt_ft*.3048+eye.z-r.alt_m+range*range/(2*kEarthRadius);
            auto q=direction(s,deg(std::atan2(east,north)),-deg(std::atan2(height,range)));
            if(q.x==-9999) {pavement.clear(); break;}
            pavement.push_back(q);
        }
    }
    auto segment=[&](Polyline points) {
        if(pavement.empty()) b.line(points,2.6,true,false,!f.ls);
        else for(const auto& part:clip_segments_outside(points,pavement)) b.line(part,2.6,true);
    };
    segment({left,at(-inner)});
    segment({at(inner),right});
    if(f.ls) reverseLabel(b,inverse,right.x+25,right.y+10,L"LS",25);
    else {
        const bool proc=std::isfinite(f.procedureFpa);
        const bool selected=!proc && f.p.trkFpa && std::isfinite(f.p.selectedFpa);
        const auto label=digits(angle,proc||selected?L"%.1f":L"%.0f")+L"\u00b0";
        if(selected) b.text(right.x+8,right.y+8,label,22,hud::kStart,true);
        else reverseLabel(b,inverse,right.x+42,right.y+8,label,22);
        if(selected && f.fd && f.simTime<g.fpaUntil) {
            auto q=at(0);ring(b,q.x,q.y,5,true);
        }
    }
}
inline void approach(Canvas& b,const Frame& f,const Guidance& g,const Runway* runway,double runwayTurn) {
    if(!runway || !f.p.attOK || !f.p.hdgOK) return;
    const auto& s=f.s;
    const auto& p=f.p;
    const auto& r=*runway;
    double crs=f.ls && std::isfinite(p.course)?p.course+s.hdg_true-s.hdg_mag+runwayTurn:r.hdg;
    if(std::abs(wrap180(crs-r.hdg))>15) return;
    auto offset=f.geometry->centre;
    auto eye=aircraft_rotation(s)*Vec3{s.cam_eye_x,s.cam_eye_y,s.cam_eye_z};
    double a=rad(r.hdg),h=s.alt_ft*.3048+eye.z-r.alt_m;
    double along=(offset.x-eye.x)*std::sin(a)+(offset.y-eye.y)*std::cos(a);
    double right=axisRight(offset,eye,r.hdg);
    if(h<=0 || along<=0) return;
    // The transmitter anchors the beam even on an offset approach. LOC
    // dots control validity and flashing only.
    if(f.ls && f.geometry->station && std::isfinite(p.course) && std::isfinite(p.loc) &&
       !(g.excessSince>=0 && f.simTime-g.excessSince>2 && !Guidance::blinkOn(f.simTime-g.excessSince-2))){
        auto station=*f.geometry->station;
        double farDistance=(station.x-eye.x)*std::sin(rad(crs))+(station.y-eye.y)*std::cos(rad(crs));
        double beamOffset=axisRight(station,eye,crs);
        auto axis=[&](double d) {
            auto range=std::hypot(d,beamOffset);
            return direction(s,crs+deg(std::atan2(beamOffset,d)),-deg(std::atan2(h+range*range/(2*kEarthRadius),range)));
        };
        // FIG-030-01: the LOC extension ends at the approach threshold.
        const double threshold=along-r.length*.5;
        const double stop=std::min(farDistance,locThresholdDistance(threshold,beamOffset,crs-r.hdg));
        const double start=std::max(h*2.5,10.);
        if(threshold>0 && stop>start) {
            auto near=axis(start),far=axis(stop);
            // End at the lateral deviation strip; keep the threshold end
            // projected in the aircraft frame even when banking or crabbed.
            const double limit=landingDisplay(f)?798.:832.;
            if(near.y>limit && far.y<limit)
                near=far+((limit-far.y)/(near.y-far.y))*(near-far);
            if(near.x>-5000 && far.x>-5000 && far.y<limit) b.line(Polyline{near,far},2.6,true);
        }
    }
    double dist;
    if(f.ls) {
        // CSN 24508 fig 135: a 45 px G/S needle displacement gives a
        // 27 px touchdown displacement. This is a visual gain, not a
        // receiver calibration. Zero deviation always sits on final FPA.
        if(!std::isfinite(p.gs) || !std::isfinite(p.loc) ||
           !Guidance::steadyOrBright(g.gsExcessSince,f.simTime)) return;
        const double descent=-finalFpa(f)+std::clamp(p.gs,-2.,2.)*(54.*.60/36.5714);
        if(!(descent>0)) return;
        dist=h/std::tan(rad(descent));
    } else {
        if(!std::isfinite(f.npaTouchdownM)) return;
        dist=along-r.length*.5+f.npaTouchdownM;
    }
    if(!(dist>0)) return;
    // CSN 24508 / 135. Only the paved part of either sideline can carry
    // a tick. Do not pin an out-of-runway intersection to a false target.
    auto edge=[&](double lateral) {
        if(f.ls && std::abs(lateral)>=dist) return Vec2{-9999,-9999};
        const double forward=f.ls?std::sqrt(dist*dist-lateral*lateral):dist;
        if(std::abs(forward-along)>r.length*.5) return Vec2{-9999,-9999};
        return direction(s,r.hdg+deg(std::atan2(lateral,forward)),
                         -deg(std::atan2(h,std::hypot(forward,lateral))));
    };
    const auto left=edge(right-r.width*.5),rightEdge=edge(right+r.width*.5);
    if(left.x<-5000 || rightEdge.x<-5000) return;
    const auto delta=rightEdge-left;
    const double span=std::hypot(delta.x,delta.y);
    // Both ticks point inward. Preserve a central gap as perspective narrows.
    const double length=std::min(f.ls?22.:16.,.5*(span-6.));
    if(!(length>1.5)) return;
    const auto inward=(1./span)*delta;
    b.line(Polyline{left+1.5*inward,left+length*inward},3,true);
    b.line(Polyline{rightEdge-1.5*inward,rightEdge-length*inward},3,true);
}
inline void reducedSpeed(Canvas& b,const Frame& f) {
    const double v=f.s.ias_kt;
    const double mid=shortMid;
    b.text(105,mid+10,digits(v,L"%03.0f"),28,hud::kMid,true);
    box(b,105,mid,30,16);
    b.line(Polyline{{141,mid-speedHalf},{141,mid+speedHalf}},3,true);
    for(double y:{mid-speedHalf,mid+speedHalf}) b.line(Polyline{{65,y},{161,y}},3,true);
    for(int i=std::max(30,int(v/10)*10-10);i<=v+10;i+=10) {
        double y=mid-(i-v)*4.25;
        if(std::abs(y-mid)<26 || std::abs(y-mid)>speedHalf-4) continue;
        b.line(Polyline{{131,y},{151,y}},3,true);
        if(i%20==0) b.text(122,y+8,digits(i,L"%03.0f"),24,hud::kEnd,true);
    }
}
}

namespace port {
inline void nonPrecision(Canvas& b,const Frame& f) {
    const auto& p=f.p;
    for(bool vertical:{false,true}) {
        const double dots=vertical?p.vdev:p.ldev;
        auto at=[&](double d,double side){return vertical?Vec2{1000+side,(f.xwind?shortMid:tapeMid)+d}:Vec2{640+d,820+side};};
        for(int i:{-2,-1,1,2}) {auto q=at(i*54.,0);ring(b,q.x,q.y,5);}
        b.line(Polyline{at(0,-18),at(0,18)},3,true);
        if(!std::isfinite(dots)) continue;
        double d=54*std::clamp(dots,-2.,2.);
        if(std::abs(dots)<=2) {
            auto q=at(d,0);box(b,q.x,q.y,vertical?15:9,vertical?9:15);
        } else {
            double edge=d+std::copysign(9.,d);
            b.line(Polyline{at(d,-15),at(edge,-15),at(edge,15),at(d,15)},3,true);
        }
    }
}
}
