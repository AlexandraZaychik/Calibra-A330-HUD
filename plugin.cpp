// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include <windows.h>
#include <GL/gl.h>
#include <XPLMPlugin.h>
#include <XPLMProcessing.h>
#include <XPLMDataAccess.h>
#include <XPLMDisplay.h>
#include <XPLMGraphics.h>
#include <XPLMNavigation.h>
#include <XPLMUtilities.h>
#include <XPLMMenus.h>
#include <condition_variable>
#include <thread>
#include <atomic>
#include <cstring>
#include <filesystem>
#include "avionics.hpp"
#include "controls.hpp"

#include <cstdio>

namespace {
using namespace port;
Controls controls;
Avionics avionics;
constexpr bool calibra=true;
Runways runways;
struct StationCache {
    std::wstring id;
    int frequency=0;
    std::optional<Localizer> station;
    double retryAt=0;
    std::optional<Localizer> find(const Frame& f,const Runway& r) {
        if(!f.ls || !std::isfinite(f.p.freq) || f.p.ident.empty()) return {};
        int freq=int(std::lround(f.p.freq*100));
        if(id==f.p.ident && frequency==freq && f.time<retryAt) return station;
        id=f.p.ident; frequency=freq; station.reset();
        std::string ident;
        for(wchar_t ch:id) ident.push_back(static_cast<char>(ch)); // Pfd keeps ASCII A-Z and 0-9.
        float lat=float(r.lat),lon=float(r.lon);
        auto ref=XPLMFindNavAid(nullptr,ident.c_str(),&lat,&lon,&freq,xplm_Nav_ILS|xplm_Nav_Localizer);
        if(ref!=XPLM_NAV_NOT_FOUND) {
            char actual[64]{};
            int tuned=0;
            XPLMGetNavAidInfo(ref,nullptr,&lat,&lon,nullptr,&tuned,nullptr,actual,nullptr,nullptr);
            if(ident==actual && tuned==frequency) station=Localizer{lat,lon};
        }
        retryAt=f.time+(station?60:2);
        return station;
    }
} stations;
XPLMDataRef aircraftMatrix,viewType;
struct Input { const char* name; double SimState::*field; double factor=1; XPLMDataRef ref=nullptr; };
constexpr double knots=3600./1852, feet=1./0.3048;
Input inputs[]={
    {"sim/flightmodel/position/true_psi",&SimState::hdg_true},
    {"sim/flightmodel/position/mag_psi",&SimState::hdg_mag},
    {"sim/flightmodel/position/theta",&SimState::pitch_deg,-1},
    {"sim/flightmodel/position/phi",&SimState::bank_deg,-1},
    {"sim/flightmodel/position/hpath",&SimState::trk_true},
    {"sim/flightmodel/position/groundspeed",&SimState::gs_kt,knots},
    {"sim/flightmodel/position/local_vy",&SimState::vy_fps,feet},
    {"sim/flightmodel/position/y_agl",&SimState::agl_ft,feet},
    {"sim/flightmodel/position/beta",&SimState::beta_deg},
    {"sim/cockpit2/gauges/indicators/airspeed_kts_pilot",&SimState::ias_kt},
    {"sim/cockpit2/gauges/indicators/mach_pilot",&SimState::mach},
    {"sim/cockpit2/gauges/indicators/altitude_ft_pilot",&SimState::ind_alt_ft},
    {"sim/cockpit2/gauges/indicators/vvi_fpm_pilot",&SimState::vs_fpm},
    {"sim/cockpit2/gauges/indicators/radio_altimeter_height_ft_pilot",&SimState::radio_alt_ft},
    {"sim/cockpit2/gauges/actuators/barometer_setting_in_hg_pilot",&SimState::baro_mb,33.8638867},
    {"sim/weather/aircraft/wind_now_direction_degt",&SimState::wind_dir},
    {"sim/weather/aircraft/wind_now_speed_msc",&SimState::wind_kt,knots},
    {"sim/graphics/view/pilots_head_psi",&SimState::cam_yaw},
    {"sim/graphics/view/pilots_head_the",&SimState::cam_pitch},
    {"sim/graphics/view/pilots_head_phi",&SimState::cam_roll}
};
XPLMDataRef outside,vr,ground,projection,servos;
bool engaged(XPLMDataRef ref) {
    if (!ref) return false;
    return (XPLMGetDataRefTypes(ref)&xplmType_Int) ? XPLMGetDatai(ref)!=0 : XPLMGetDataf(ref)>.5f;
}
bool sample(Frame& f,Collimator& view,int w,int h) {
    if (XPLMGetDatai(viewType)!=1026 || w<100 || h<100 || XPLMGetDatai(outside) || XPLMGetDatai(vr)) return false;
    auto& s=f.s;
    for (auto& i:inputs) {
        double v=XPLMGetDataf(i.ref)*i.factor;
        if (!std::isfinite(v) && i.field!=&SimState::wind_dir && i.field!=&SimState::wind_kt) return false;
        s.*i.field=v;
    }
    s.cam_yaw=wrap180(s.cam_yaw);
    s.cam_pitch=wrap180(s.cam_pitch);
    if (std::abs(s.cam_yaw)>40 || std::abs(s.cam_pitch)>35) return false;
    s.cam_ok=s.cam_cockpit=true;
    s.on_ground=XPLMGetDatai(ground);
    f.time=XPLMGetElapsedTime();
    f.ap=engaged(servos);
    float m[16]{},aircraft[16]{};
    if (XPLMGetDatavf(projection,m,0,16)!=16 ||
        XPLMGetDatavf(aircraftMatrix,aircraft,0,16)!=16 || !view.update(aircraft,m,calibra)) return false;
    f.brightness=controls.brightness;
    f.xwind=controls.xwind>.5f;
    f.declutter=controls.declutter;
    avionics.sample(f);
    static PhaseLogic phases;
    phases.apply(f,controls.declutter);
    if(auto r=runways.select(f)) {
        f.geometry=projectApproach(s,*r,stations.find(f,*r),[](double lat,double lon,double alt){
            Vec3 v;
            XPLMWorldToLocal(lat,lon,alt,&v.x,&v.y,&v.z);
            return v;
        });
    }
    return true;
}

// Only the simulator thread touches XPLM and GL. Keep at most one pending sample.
struct Image {
    Frame frame;
    std::vector<uint8_t> pixels;
};
std::mutex lock;
std::condition_variable wake;
bool stopping=false, pending=false, ready=false;
Frame request;
Image result, front;
std::thread worker;
std::atomic_bool failed=false;
void renderLoop() try {
    Hud hud;
    if (!hud.renderer.init_offscreen()) { failed=true; return; }
    Image output;
    for (;;) {
        {
            std::unique_lock guard(lock);
            wake.wait(guard,[]{return stopping || pending;});
            if (stopping) return;
            output.frame=request;
            pending=false;
        }
        if (!hud.render(output.frame,output.pixels)) { failed=true; return; }
        std::lock_guard guard(lock);
        std::swap(output,result);
        ready=true;
    }
} catch (...) { failed=true; }

XPLMMenuID menu;
XPLMCommandRef toggle;
int parentItem,menuItem;
XPLMWindowID overlay=nullptr;
double nextLog=0;
bool visible=true,reported=false,firstFrame=true;
double lastSubmit=-1,validSince=0;
int onToggle(XPLMCommandRef,XPLMCommandPhase phase,void*) {
    if (phase==xplm_CommandBegin) {
        visible=!visible;
        validSince=XPLMGetElapsedTime();
        XPLMCheckMenuItem(menu,menuItem,visible?xplm_Menu_Checked:xplm_Menu_Unchecked);
    }
    return 1;
}
// XPLM owns texture binding state. Only upload when the worker publishes a frame.
int texture=0,textureWidth=0;
bool dirty=false;
using GenerateMipmap=void (APIENTRY *)(GLenum);
GenerateMipmap mipmap=nullptr;
void bindImage() {
    if (!texture) {
        XPLMGenerateTextureNumbers(&texture,1);
        for (auto name:{"glGenerateMipmap","glGenerateMipmapEXT"}) {
            auto proc=wglGetProcAddress(name);
            // Some Windows drivers use sentinel addresses for missing functions.
            auto addr=reinterpret_cast<uintptr_t>(proc);
            if (addr>3 && addr!=UINTPTR_MAX) {
                mipmap=reinterpret_cast<GenerateMipmap>(proc);
                break;
            }
        }
    }
    XPLMBindTexture2d(texture,0);
    if (!dirty) return;
    constexpr GLenum bgra=0x80E1, clampToBorder=0x812D;
    glPushClientAttrib(GL_CLIENT_PIXEL_STORE_BIT);
    glPixelStorei(GL_UNPACK_ALIGNMENT,4);
    glPixelStorei(GL_UNPACK_ROW_LENGTH,0);
    glPixelStorei(GL_UNPACK_SKIP_PIXELS,0);
    glPixelStorei(GL_UNPACK_SKIP_ROWS,0);
    const auto& f=front.frame;
    if (textureWidth!=f.width) {
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,clampToBorder);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,clampToBorder);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,mipmap?GL_LINEAR_MIPMAP_LINEAR:GL_LINEAR);
        glTexImage2D(GL_TEXTURE_2D,0,GL_RGBA8,f.width,f.height,0,bgra,GL_UNSIGNED_BYTE,front.pixels.data());
        textureWidth=f.width;
    } else {
        glTexSubImage2D(GL_TEXTURE_2D,0,0,0,f.width,f.height,bgra,GL_UNSIGNED_BYTE,front.pixels.data());
    }
    if (mipmap) mipmap(GL_TEXTURE_2D);
    glPopClientAttrib();
    dirty=false;
}

void draw(XPLMWindowID window,void*) {
    if (failed && !reported) {
        XPLMDebugString("[CalibraHUD] Offscreen rendering failed. Disable and re-enable the plugin to retry.\n");
        reported=true;
    }
    const double now=XPLMGetElapsedTime();
    controls.animate(now);
    avionics.poll(now);
    if (!visible || failed || controls.target>0 || controls.stow>.001 || controls.brightness<.01) {
        validSince=now;
        return;
    }
    int l,t,r,b;
    XPLMGetWindowGeometry(window,&l,&t,&r,&b);
    const int w=r-l,h=t-b;
    Frame f;
    Collimator view;
    if (!sample(f,view,w,h)) { validSince=XPLMGetElapsedTime(); return; }
    {
        std::lock_guard guard(lock);
        if (f.time-lastSubmit>=1./60) {
            // Redraw glyphs and curves at double density for close-up views.
            double density=.5*w*std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2])/Collimator::focal;
            request=f;
            const double threshold=front.frame.width>Collimator::width ? .85 : 1.0;
            view.prepare(request,density>threshold ? 2 : 1);
            pending=true; lastSubmit=f.time;
            wake.notify_one();
        }
        if (ready) { std::swap(front,result); ready=false; dirty=true; }
    }
    const auto& old=front.frame;
    if (front.pixels.empty() || old.time<validSince || f.time-old.time>.25) return;
    struct Vertex { Vec2 ndc; double q; };
    std::array<Vertex,16> vertices;
    for (size_t i=0;i<vertices.size();++i) {
        auto& v=vertices[i];
        if (!view.project(view.pane[i].x,view.pane[i].y,v.ndc,&v.q)) return;
    }
    XPLMSetGraphicsState(0,1,0,0,1,0,0);
    bindImage();
    glPushAttrib(GL_COLOR_BUFFER_BIT|GL_CURRENT_BIT|GL_POLYGON_BIT);
    glDisable(GL_CULL_FACE);
    glBlendFunc(GL_ONE,GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(1,1,1,1);
    // The overlay is orthographic. Interpolate (u/w,v/w,1/w) to recover
    // the exact projective map across the convex pane even during head turns.
    glBegin(GL_TRIANGLE_FAN);
    for (size_t i=0;i<vertices.size();++i) {
        auto [ndc,q]=vertices[i];
        glTexCoord4d(view.pane[i].x*q/Collimator::width,view.pane[i].y*q/Collimator::height,0,q);
        glVertex2d(l+w*.5*(1+ndc.x),b+h*.5*(1+ndc.y));
    }
    glEnd();
    glPopAttrib();
    if (now>=nextLog || firstFrame) {
        int lit=0;
        for (size_t i=1;i<front.pixels.size();i+=4) lit+=front.pixels[i]>30;
        char line[256];
        std::snprintf(line,sizeof line,"[CalibraHUD] Flight overlay %dx%d, lit=%d texture=%dx%d mipmap=%d zoomX=%.4f brightness=%.2f age=%.3f yaw=%.2f pitch=%.2f\n",
                      w,h,lit,old.width,old.height,int(mipmap!=nullptr),std::hypot(view.matrix[0][0],view.matrix[0][1],view.matrix[0][2]),old.brightness,now-old.time,f.s.cam_yaw,f.s.cam_pitch);
        XPLMDebugString(line);
        nextLog=now+60;
        firstFrame=false;
    }
}
bool createOverlay() {
    XPLMCreateWindow_t info{};
    info.structSize=sizeof info;
    XPLMGetScreenBoundsGlobal(&info.left,&info.top,&info.right,&info.bottom);
    info.layer=xplm_WindowLayerFlightOverlay;
    info.decorateAsFloatingWindow=xplm_WindowDecorationNone;
    info.visible=1;
    info.drawWindowFunc=draw;
    info.handleMouseClickFunc=[](XPLMWindowID,int,int,XPLMMouseStatus,void*){return 0;};
    info.handleRightClickFunc=info.handleMouseClickFunc;
    info.handleMouseWheelFunc=[](XPLMWindowID,int,int,int,int,void*){return 0;};
    info.handleCursorFunc=[](XPLMWindowID,int,int,void*)->XPLMCursorStatus{return xplm_CursorDefault;};
    info.handleKeyFunc=[](XPLMWindowID,char,XPLMKeyFlags,char,void*,int){};
    overlay=XPLMCreateWindowEx(&info);
    if (!overlay) return false;
    XPLMSetWindowGravity(overlay,0,1,1,0);
    return true;
}
}

PLUGIN_API int XPluginStart(char* name,char* sig,char* desc) {
    strcpy_s(name,256,"Calibra HUD");
    strcpy_s(sig,256,"eyderoe.calibra332hud");
    strcpy_s(desc,256,"Airbus HUD for Calibra A330-200 / X-Plane 12 (Birdie port)");
    toggle=XPLMCreateCommand("CalibraHUD/toggle","Toggle Calibra HUD");
    parentItem=XPLMAppendMenuItem(XPLMFindPluginsMenu(),"Calibra HUD",nullptr,0);
    menu=XPLMCreateMenu("Calibra HUD",XPLMFindPluginsMenu(),parentItem,nullptr,nullptr);
    menuItem=XPLMAppendMenuItemWithCommand(menu,"Show HUD",toggle);
    controls.start(menu);
    char file[2048]{};
    XPLMGetPluginInfo(XPLMGetMyID(),nullptr,file,nullptr,nullptr);
    auto dir=std::filesystem::path(file).parent_path().parent_path();
    runways.load((dir/"runways.txt").string());
    return 1;
}
PLUGIN_API int XPluginEnable() {
    for (auto& i:inputs) {
        i.ref=XPLMFindDataRef(i.name);
        if (!i.ref) {
            XPLMDebugString("[CalibraHUD] Missing dataref: ");
            XPLMDebugString(i.name); XPLMDebugString("\n");
            return 0;
        }
    }
    avionics={};
    if(calibra) XPLMDebugString("[CalibraHUD] Calibra A330-200 profile\n");
    stations={};
    aircraftMatrix=XPLMFindDataRef("sim/graphics/view/acf_matrix");
    viewType=XPLMFindDataRef("sim/graphics/view/view_type");
    if (!aircraftMatrix || !viewType) return 0;
    outside=XPLMFindDataRef("sim/graphics/view/view_is_external");
    vr=XPLMFindDataRef("sim/graphics/VR/enabled");
    ground=XPLMFindDataRef("sim/flightmodel/failures/onground_any");
    projection=XPLMFindDataRef("sim/graphics/view/projection_matrix_3d");
    servos=XPLMFindDataRef("sim/cockpit2/autopilot/servos_on");
    if (!outside||!vr||!ground||!projection||!servos) return 0;
    stopping=pending=ready=reported=false;
    firstFrame=true;
    failed=false;
    front={}; result={};
    lastSubmit=-1;
    validSince=nextLog=0;
    if (!createOverlay()) return 0;
    try { worker=std::thread(renderLoop); }
    catch (...) { XPLMDestroyWindow(overlay); overlay=nullptr; return 0; }
    XPLMRegisterCommandHandler(toggle,onToggle,1,nullptr);
    XPLMCheckMenuItem(menu,menuItem,visible?xplm_Menu_Checked:xplm_Menu_Unchecked);
    XPLMDebugString("[CalibraHUD] Enabled\n");
    return 1;
}
PLUGIN_API void XPluginDisable() {
    XPLMDestroyWindow(overlay); overlay=nullptr;
    XPLMUnregisterCommandHandler(toggle,onToggle,1,nullptr);
    { std::lock_guard guard(lock); stopping=true; }
    wake.notify_one();
    if (worker.joinable()) worker.join();
    if (texture) {
        GLuint id=texture;
        glDeleteTextures(1,&id);
        texture=textureWidth=0;
    }
    dirty=false;
}
PLUGIN_API void XPluginStop() {
    controls.stop();
    XPLMDestroyMenu(menu);
    XPLMRemoveMenuItem(XPLMFindPluginsMenu(),parentItem);
}
PLUGIN_API void XPluginReceiveMessage(XPLMPluginID sender,int msg,void* arg) {
    if (sender==XPLM_PLUGIN_XPLANE && ((msg==XPLM_MSG_PLANE_LOADED && !arg) || msg==XPLM_MSG_AIRPORT_LOADED)) {
        avionics.dest={};
        stations={};
    }
}

