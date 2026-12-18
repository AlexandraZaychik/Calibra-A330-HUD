// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#include "guidance.hpp"

namespace port {
// Reconstruct the two ends from runways.py's spherical midpoint table.
// Convert them and the transmitter through the same XP local tangent plane.
template<class World>
ApproachGeometry projectApproach(const SimState& s,const Runway& r,
                                 std::optional<Localizer> loc,World world) {
    auto unit=[](Vec3 v){ return (1./std::sqrt(dot(v,v)))*v; };
    auto origin=world(s.lat,s.lon,0.);
    auto up=unit(world(s.lat,s.lon,100.)-origin);
    auto east=unit(cross(world(s.lat+.001,s.lon,0.)-origin,up));
    auto north=cross(up,east);
    auto local=[&](double lat,double lon){
        auto v=world(lat,wrap180(lon),r.alt_m)-origin;
        return Vec2{dot(v,east),dot(v,north)};
    };
    const double half=deg(.5*r.length/6371000.);
    double dy=half*std::cos(rad(r.hdg)),dx=half*std::sin(rad(r.hdg))/std::cos(rad(r.lat));
    auto nearEnd=local(r.lat-dy,r.lon-dx),farEnd=local(r.lat+dy,r.lon+dx);
    auto delta=farEnd-nearEnd;
    ApproachGeometry out{r,.5*(nearEnd+farEnd),{}};
    out.runway.hdg=pymod(deg(std::atan2(delta.x,delta.y)),360.);
    out.runway.length=std::hypot(delta.x,delta.y);
    if(loc) {
        auto station=local(loc->lat,loc->lon);
        auto d=station-out.centre;
        if(std::hypot(d.x,d.y)<10000) out.station=station;
    }
    return out;
}

// Signed lateral distance of the beam from the eye, in metres, positive right.
inline double axisRight(Vec2 station,Vec3 eye,double course) {
    return (station.x-eye.x)*std::cos(rad(course))-(station.y-eye.y)*std::sin(rad(course));
}
}
