// SPDX-License-Identifier: GPL-3.0-only
#include "hud.hpp"
#include "nd.hpp"
#include <iostream>

// Local XP AIRAC 2612 r2 checks. Optional input is a sequence of raw
// CAPT/FO GL_RGBA pairs using NdStrip's dimensions and bottom-up ordering.
int main(int argc,char** argv) {
    using namespace port;
    if(argc<2) return 2;
    int failed=0,count=0;
    auto test=[&](bool ok,const char* name) {
        std::cout<<(ok?"PASS ":"FAIL ")<<name<<'\n';
        ++count;
        if(!ok) ++failed;
    };
    auto root=std::filesystem::path(argv[1]);
    {
        FasReader reader{root};
        Runways db;
        Runway r{};
        r.icao="ZUUU"; r.name="02L"; r.lat=30.578526; r.lon=103.94700455; r.hdg=21.84;
        db.rows.push_back(r);
        Frame f;
        f.s.lat=r.lat; f.s.lon=r.lon; f.s.trk_true=r.hdg; f.fasId="RNV02L";
        test(reader.update(f,db).destination.empty(),"A330 requires confirmation");
        f.time=.3;
        auto result=reader.update(f,db);
        test(result.destination=="ZUUU02L" && result.profile.fpa==-3,"A330 FAS resolves ZUUU");
        f.fasId="IFNW";
        test(reader.update(f,db).destination.empty(),"A330 rejects ILS ident for RNAV");
        f.fasId="RNV08Y"; r.icao="ZGDY"; r.name="08"; db.rows={r};
        reader.update(f,db); f.time+=.3;
        test(reader.update(f,db).profile.fpa==-2.8,"A330 procedure suffix");
    }
    auto lookup=[&](const char* airport,const char* name) {
        auto title=parseNd(name);
        return title?ndLookup(root,airport,*title):NdProfile{};
    };
    test(readNd({}).empty(),"empty strip");
    test(!parseNd("ILS37L-X") && !parseNd("ILS02L-?") && !parseNd("LS02L-X"),"reject invalid runway or ambiguous name");
    for(auto variant:{"X","Y","Z"}) {
        auto title=std::string("ILS02L-")+variant;
        auto p=lookup("ZUUU",title.c_str());
        test(p.id==std::string("I02L")+variant && p.fix=="RW02L" && p.fpa==-3 && !std::isfinite(p.touchdown),title.c_str());
    }
    test(lookup("ZUUU","ILS02L").id.empty() && lookup("ZUUU","ILS02L-B").id.empty(),"never guess suffix");
    auto a=lookup("ZGDY","RNP08-Y"),b=lookup("ZGDY","RNV08-Z");
    test(a.id=="R08-Y" && b.id=="R08-Z" && a.fpa==-2.8 && b.fpa==-3.2 &&
        a.touchdown>b.touchdown && b.touchdown>0,"same runway, two distinct angles and touchdown points");
    auto p=lookup("ZUUU","RNP02L");
    std::cout<<p.id<<" fix="<<p.fix<<" FPA="<<p.fpa<<" touchdown="<<p.touchdown<<" m\n";
    test(p.id=="R02L" && p.fix=="UU500" && p.fpa==-3 && std::abs(p.touchdown-290.797)<.01,"ZUUU named MAP verified via earth_fix");
    test(!ndAtThreshold(navigationDirectory(root),"ZUUU","UU500","ZU",31.,104.),"reject distant fix");
    test(std::abs(lookup("ZUCK","RNAV02L").touchdown-290.797)<.01,"ZUCK explicit runway fix");
    test(std::abs(lookup("ZBAA","RNP19-X").touchdown-290.797)<.01,"ZBAA padded runway name");
    auto vor=lookup("ZUUU","VOR02L");
    test(vor.id=="D02L" && vor.fpa==-3 && !std::isfinite(vor.touchdown),"VOR MAP off runway gives no touchdown");
    NdResolver resolver{root};
    auto update=[&](double t,const char* l,const char* r) {
        return resolver.update({"ZGDY08"},t,l,r);
    };
    test(update(1,"RNP08-Y","RNP08-Y").profile.id.empty(),"one sample insufficient");
    auto old=update(2,"RNP08-Y","RNP08-Y");
    Frame f;
    f.airport="ZGDY"; f.runway="08"; f.gps=f.fmsApproach=true; f.time=2;
    f.geometry=ApproachGeometry{}; f.geometry->runway.length=2500;
    auto fresh=f;
    old.apply(f);
    test(f.p.npa && f.procedure=="R08-Y" && finalFpa(f)==-2.8 && f.npaTouchdownM==a.touchdown,"exact procedure applied to HUD");
    f=fresh; f.gps=false; old.apply(f);
    test(!std::isfinite(f.npaTouchdownM) && !f.gps,"OCR does not assert GPS PRIMARY");
    f=fresh; f.time=5.1; old.apply(f);
    test(f.procedure.empty() && !std::isfinite(f.npaTouchdownM),"stale result expires");
    f=fresh; f.runway="26"; old.apply(f);
    test(f.procedure.empty() && !std::isfinite(f.npaTouchdownM),"new destination ignores stale result");
    test(update(3,"RNP08-Y","RNP08-Z").profile.id.empty(),"two sides disagree");
    test(update(4,"RNP08-Z","").profile.id.empty() && update(5,"RNP08-Z","").profile.id=="R08-Z","single visible side repeated");
    test(update(6,"RNP08-Y","").profile.id.empty(),"immediate invalidation on change");
    test(update(7,"RNP26-Z","").profile.id.empty() && update(8,"RNP26-Z","").profile.id.empty(),"other runway rejected");
    test(update(9,"","").observed && update(10,"","").profile.id.empty(),"loss clears exact profile");
    NdResolver conflict{root};
    for(int i=1;i<=2;i++) conflict.update({"ZUCK02L","ZUUU02L"},i,"RNP02L","");
    test(conflict.result.destination.empty() && conflict.result.profile.id.empty(),"ambiguous airports rejected");
    Frame empty{};
    empty.time=2;
    old.supplyDestination(empty);
    test(empty.airport+empty.runway=="ZGDY08","missing destination supplied");
    empty.airport="ZUUU"; empty.runway="02L";
    old.supplyDestination(empty);
    test(empty.airport+empty.runway=="ZUUU02L","MCDU wins over OCR");
    empty={}; empty.time=6;
    old.supplyDestination(empty);
    test(empty.airport.empty(),"expired OCR cannot supply a runway");
    empty.time=2; empty.ls=true;
    old.supplyDestination(empty);
    test(empty.airport.empty(),"ILS rejects non-precision fallback");
    if(argc>2) {
        std::ifstream data(argv[2],std::ios::binary);
        int n=0;
        NdStrip left,right;
        NdResult result;
        while(data.read(reinterpret_cast<char*>(left.rgba.data()),left.rgba.size()) &&
              data.read(reinterpret_cast<char*>(right.rgba.data()),right.rgba.size())) {
            auto l=readNd(left),r=readNd(right);
            result=resolver.update({"ZUUU02L"},++n,l,r);
            std::cout<<"ND "<<n<<" CAPT="<<l<<" FO="<<r<<" CIFP="<<result.profile.id<<'\n';
            test(parseNd(l) && parseNd(l)==parseNd(r),"live pair recognized");
        }
        f=fresh; f.time=n; f.airport="ZUUU"; f.runway="02L"; f.ls=true;
        result.apply(f);
        test(n>=2 && f.procedure=="I02LX" && finalFpa(f)==-3 && !std::isfinite(f.npaTouchdownM),"live pixels to ZUUU I02LX");
        f.p.slope=3.1;
        test(finalFpa(f)==-3.1,"valid ILS slope still takes precedence");
    }
    std::cout<<"checks="<<count<<" failed="<<failed<<'\n';
    return failed?1:0;
}
