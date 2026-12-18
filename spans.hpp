#pragma once
#include <vector>
#include <cstdint>
#include <cstring>
namespace port {
// Direct2D returns premultiplied BGRA, top row first. Coalesce identical pixels
// on the worker so the simulator only draws visible horizontal spans.
struct Span { int x,end,y; uint8_t b,g,r,a; };
inline void makeSpans(const std::vector<uint8_t>& pixels,int w,int h,std::vector<Span>& spans) {
    spans.clear();
    if (pixels.size()!=size_t(w)*h*4) return;
    for (int y=0;y<h;y++) {
        const auto* row=pixels.data()+size_t(y)*w*4;
        for (int x=0;x<w;) {
            auto* px=row+4*x;
            int start=x++;
            if (!px[3]) continue;
            while (x<w && std::memcmp(px,row+4*x,4)==0) ++x;
            spans.push_back({start,x,y,px[0],px[1],px[2],px[3]});
        }
    }
}
}
