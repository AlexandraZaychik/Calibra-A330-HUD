// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "symbols.hpp"

namespace birdie::hud {
void altitude_frame(Batch&, const Settings&, double);
}

namespace port {
// DSC-34-SURV-70a-20-30 p.18. Limit in the aircraft plane before applying head rotation.
inline void vectorSymbol(hud::Batch& batch, const Frame& frame, const Model& model,const Guidance& guidance) {
    // Stationary track is undefined. Blend from the nose on the horizon
    // to measured track without changing the speed used for acceleration.
    const auto& s=frame.s;
    auto q=direction(s,s.hdg_true,0);
    double u=q.x,w=q.y;
    if(!s.on_ground || s.gs_kt>2) {
        if(!model.velocity() || norm_xy(*model.velocity())<=1) {
            if(!s.on_ground) return;
        } else {
            auto v=aircraft_rotation(s).tmul(*model.velocity());
            if(v.z<=0) return;
            constexpr double focal=36.5714*180/kPi;
            const double k=s.on_ground?std::clamp((s.gs_kt-2.)/3.,0.,1.):1.;
            u+=k*(640+focal*v.x/v.z-u);
            w+=k*(329.143-focal*v.y/v.z-w);
        }
    }
    if(!frame.s.on_ground && std::isfinite(frame.p.drift) && std::isfinite(frame.p.fpa)){
        auto q=direction(frame.s,frame.s.hdg_true+frame.p.drift,frame.p.fpa);
        if(std::hypot(q.x-u,q.y-w)<30) {u=q.x;w=q.y;}
    }
    double x = std::clamp(u, 255., frame.ls?895.:990.), y = std::clamp(w, 164., 974.);
    batch.set_xform({});
    if(!rolling(frame)) energy(batch,frame,guidance,x,y,u,w);
    director(batch,frame,guidance,u,w);
    if (guidance.pulse) {
        for (double dx:{-25.,25.})
            batch.fill(Polyline{{x+dx-9,y-6},{x+dx,y-28},{x+dx+9,y-6}},true);
    }
    const double ra=frame.s.radio_alt_ft;
    if (!frame.s.on_ground && ra>=0 && ra<2500) {
        int step=ra>=50?10:ra>=10?5:1;
        double size=ra>400?24:ra<frame.dh+100?34:30;
        auto value=std::to_wstring(std::lround(ra/step)*step);
        double base=std::min(y+(landingDisplay(frame)?68.:91.),978.);
        batch.text(x,base,value,size,hud::kMid,true);
        if (ra<frame.dh+100) batch.text(x+1.5,base,value,size,hud::kMid,true);
        if (frame.phase!=Phase::Takeoff && !frame.goAround && frame.dh>0 && ra<=frame.dh)
            batch.text(x,base+34,L"DH",28,hud::kMid,true);
    }
    bool clipped = x != u || y != w;
    auto stroke = [&](Polyline points, bool close = false) {
        if (!clipped) {
            batch.line(points, 3.5, true, close);
            return;
        }
        // Short segments remain distinct even when the HUD is zoomed out.
        if (close) points.push_back(points.front());
        double distance = 0;
        for (size_t i = 1; i < points.size(); ++i) {
            auto a = points[i-1], d = points[i] - a;
            double len = std::hypot(d.x, d.y);
            for (double dash = -std::fmod(distance, 12.); dash < len; dash += 12.) {
                double begin = std::max(0., dash), end = std::min(len, dash+7);
                if (end > begin)
                    batch.line(Polyline{a + (begin/len)*d, a + (end/len)*d}, 3.5, true);
            }
            distance += len;
        }
    };
    constexpr double r = 16;
    if (frame.ap) stroke({{x-r,y},{x,y-r},{x+r,y},{x,y+r}}, true);
    else {
        Polyline circle;
        for (int i=0; i<32; ++i) circle.push_back({x+r*std::cos(i*kPi/16),y+r*std::sin(i*kPi/16)});
        stroke(circle,true);
    }
    stroke({{x-r,y},{x-48,y}});
    stroke({{x+r,y},{x+48,y}});
    stroke({{x,y-r},{x,y-32}});
}

struct Hud {
    bool trendVisible=false;
    Settings settings;
    Model model{settings};
    render::D2DRenderer renderer;
    Guidance guidance;
    Hud() {
        // Keep a faint contrast edge over bright scenery. The text halo
        // composites four times, so full opacity produces a heavy black rim.
        settings.hud_outline=.32;
        settings.text_size=1.04;
        settings.show_bird = false;
        settings.show_flare = false;
        settings.show_runway=true;
        settings.show_glide=false; // Draw the two Airbus segments in the aircraft frame.
        settings.show_tdz=false;
    }
    bool render(Frame f, std::vector<uint8_t>& pixels) {
        if(std::abs(f.p.pitch+f.s.pitch_deg)<.5) f.s.pitch_deg=-f.p.pitch;
        if(std::abs(f.p.bank+f.s.bank_deg)<.5) f.s.bank_deg=-f.p.bank;
        if(std::abs(f.p.vertical-f.s.vy_fps*60)<100) f.s.vy_fps=f.p.vertical/60;
        guidance.update(f);
        auto rw=f.geometry?&f.geometry->runway:nullptr;
        if(f.declutter==2) f.xwind=false;
        // Use Birdie's altitude drum and VS together. Its stock X-WIND
        // transform suppresses VS and displaces the drum horizontally.
        settings.xwind_mode=false;
        settings.alt_dy=f.xwind?(shortMid-tapeMid)/36.5714:0.;
        settings.alt_len=f.xwind?altHalf/fullSpan:1.;
        bool roll=rolling(f), reduced=f.declutter==2, ground=f.s.on_ground;
        bool normal=!reduced&&!f.taxiReduced;
        const bool enroute=f.phase==Phase::Flight && !ground && !f.fmsApproach && !f.gear;
        const bool compact=enroute || landingDisplay(f);
        settings.line_w=compact?.88:ground?.94:1.;
        settings.roll_dy=compact?.4:0.;
        settings.hud_outline=ground?.26:.32;
        // Keep the upstream speed scale for rejected takeoffs.
        settings.show_speed=normal && f.p.iasOK && f.phase==Phase::Rejected;
        settings.show_gs=false; // Ground speed and wind have independent phase rules.
        settings.show_alt=normal && !roll && f.p.altOK;
        settings.sty_alt="airbus";
        settings.show_roll=normal && !ground && f.p.attOK;
        settings.show_vs=normal && !ground;
        settings.show_hdg=!reduced && f.p.hdgOK && f.p.attOK;
        settings.show_att=normal && !ground && f.p.attOK;
        const bool maskedHorizon=(normal || (reduced && landingDisplay(f))) && (!ground || f.phase==Phase::Rollout) && f.p.attOK && f.p.iasOK &&
                                 (f.p.altOK || ground) && std::abs(f.s.pitch_deg)<40;
        settings.show_horizon=f.p.attOK && !maskedHorizon;
        if(maskedHorizon) settings.show_hdg=false;
        settings.sty_ladder=compact?"compact_airbus":"airbus";
        settings.show_pitch_minor=false;
        settings.ladder_step_deg=ground||reduced||!f.p.attOK?0:5;
        settings.line_span_deg=6.5;
        settings.line_gap_deg=1.5;
        const bool initialClimb=!ground && f.phase==Phase::Takeoff;
        if(!f.p.attOK || !f.p.hdgOK) rw=nullptr;
        if(f.ls && rw && std::isfinite(f.p.course) &&
           std::abs(wrap180(f.p.course+f.s.hdg_true-f.s.hdg_mag-rw->hdg))>15) rw=nullptr;
        model.update(f.s, f.time);
        // The port draws RA below its own FPV. Suppress the stock side readout and overlapping threshold label.
        auto display=f.s;
        display.radio_alt_ft=-1;
        display.baro_mb=0;
        Runway outline;
        if (rw) {
            outline=*rw; outline.name.clear();
            // Adapt XP metres to Birdie's geodetic interface at a neutral origin.
            // Its inverse ENU conversion then preserves the projected offsets.
            display.lat=display.lon=0;
            auto ll=offset_latlon(0,0,f.geometry->centre.x,f.geometry->centre.y);
            outline.lat=ll.x; outline.lon=ll.y;
        }
        auto scene = hud::build_scene(model, display, f.width, f.height, f.ox, f.oy, settings, rw?&outline:nullptr, {}, f.time);
        if (!scene.clip) return false;
        // Keep the moving ladder out of the three fixed FMA rows.
        scene.glow=0;
        if (!f.glass.empty()) scene.border=std::make_pair(f.glass,0.);
        hud::Scene labels;
        labels.has_main=true;
        labels.outline=scene.outline;
        labels.clip=scene.clip;
        labels.border=scene.border;
        const double focal=.5*f.height/std::tan(rad(f.s.cam_vfov)*.5);
        labels.main=hud::Batch(scene.main.homography(),focal*rad(1.)/36.5714);
        labels.main.set_finish(settings.line_w,settings.text_size);
        hud::Scene frame;
        if(settings.show_alt) {
            frame=labels;
            hud::altitude_frame(frame.main,settings,display.ind_alt_ft);
        }
        hud::Scene inverse;
        inverse.main=labels.main;
        auto& b=labels.main;
        windIndicator(b,f);
        if(settings.show_alt && !ground && !initialClimb && !f.goAround &&
           f.mda>0 && f.s.ind_alt_ft<=f.mda)
            b.text(928,(f.xwind?shortMid:tapeMid)+10,L"MDA",25,hud::kMid,true);
        const double trend=model.filters().trend10();
        trendVisible=f.p.iasOK && speedTrendVisible(trendVisible,trend);
        if(normal && f.phase!=Phase::Rejected) tapes(b,inverse,f,guidance.airTime,settings.show_alt,trendVisible?trend:0.);
        if(reduced && f.p.iasOK) reducedSpeed(b,f);
        if(reduced && f.p.attOK){
            for(double side:{-1.,1.}) {
                // Leave clearance around RA and the final FPA on approach.
                const double centre=compact?f.s.hdg_true:f.s.trk_true;
                auto at=[&](double a,double el=-5.) {
                    return direction(f.s,centre+side*(a+(compact?0.:1.35)),el);
                };
                auto label=at(3.7);
                if(label.x==-9999) continue;
                for(double a:{2.,2.45,2.9})
                    b.line(Polyline{at(a),at(a+.28)},2.6,true);
                b.line(Polyline{at(3.35),at(3.35,-4.7)},2.6,true);
                b.text(label.x,label.y+8,L"-5",22,hud::kMid,true);
            }
        }
        if(guidance.flag(0,f.simTime)) b.text(640,370,L"ATT",34,hud::kMid,true);
        if(guidance.flag(1,f.simTime)) b.text(640,425,L"HDG",29,hud::kMid,true);
        if(guidance.flag(2,f.simTime)) b.text(126,520,L"SPD",32,hud::kMid,true);
        if(guidance.flag(3,f.simTime) && normal && !roll) b.text(1100,520,L"ALT",32,hud::kMid,true);
        if(f.p.npa && !ground && !initialClimb && !reduced && !f.ls) nonPrecision(b,f.p);
        if(ground) groundSymbols(b,f,guidance);
        if(!reduced && !initialClimb && (f.ls || (ground && std::isfinite(f.p.loc))))
            landingScale(b,f,ground);
        if(showFinalFpa(f,guidance)) finalFpaSymbol(b,f);
        approach(b,f,guidance,rw);
        annunciations(labels.main,f,guidance);
        if (f.declutter!=2) {
            auto& b=scene.main;
            b.set_xform({});
            scene.clip=Polyline{b.map(0,130),b.map(1280,130),b.map(1280,1024),b.map(0,1024)};
        }
        if(maskedHorizon) {
            scene.main.set_xform({});
            flightHorizon(scene.main,f);
        }
        if(!ground && !reduced && f.p.attOK && f.p.hdgOK) headingReferences(scene.main,f);
        if(f.p.attOK && f.p.hdgOK) vectorSymbol(scene.main, f, model,guidance);
        auto commands=hud::commands(scene,f.brightness);
        if(frame.has_main) {
            frame.clip=scene.clip;
            const double opacity=guidance.altitudeFrameBright(f.simTime)?1.:.35;
            hud::append_commands(commands,frame,f.brightness*opacity);
        }
        hud::append_commands(commands,labels,f.brightness);
        if(inverse.has_main) {
            inverse.clip=labels.clip;
            inverse.border=labels.border;
            hud::append_commands(commands,inverse,f.brightness);
        }
        return renderer.render_to_memory(commands, f.width, f.height, pixels);
    }
};
}


