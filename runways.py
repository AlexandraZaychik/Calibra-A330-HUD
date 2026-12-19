"""Generate a local simulator runway table, respecting scenery_packs.ini order."""
import math
from pathlib import Path
import sys

# apt.dat 1200: asphalt and concrete, including XP12 texture variants.
PAVED_SURFACES = {str(code) for code in (1, 2, *range(20, 39), *range(50, 58))}

def airports(path):
    ident=None
    with path.open('rb') as src:
        for line in src:
            if not line.startswith((b'1 ',b'100 ',b'1302 icao_code ',b'16 ',b'17 ',b'99')):
                continue
            p=line.decode('utf8','ignore').split()
            if not p: continue
            if p[0] in ('1','16','17','99'):
                if ident: yield ident,rows
                ident=None
                if p[0]=='1' and len(p)>=5:
                    ident=p[4]
                    rows=[]
                    elev=float(p[1])*.3048
            elif ident and p[0]=='1302' and len(p)>2:
                ident=p[2]
            elif ident and p[0]=='100' and len(p)>=21 and p[2] in PAVED_SURFACES:
                width=float(p[1])
                for i,j in [(8,17),(17,8)]:
                    lat,lon,disp=map(float,p[i+1:i+4])
                    la,lo=map(float,p[j+1:j+3])
                    north=math.radians(la-lat)*6371000
                    east=math.radians((lo-lon+180)%360-180)*6371000*math.cos(math.radians((la+lat)/2))
                    length=math.hypot(north,east)
                    if length-disp<700 or width<15: continue
                    ratio=(1+disp/length)/2
                    y=lat+(la-lat)*ratio
                    x=(lon+((lo-lon+180)%360-180)*ratio+180)%360-180
                    hdg=math.degrees(math.atan2(east,north))%360
                    rows.append(f'{p[i]} {y:.9f} {x:.9f} {elev:.2f} {hdg:.5f} {length-disp:.2f} {width}')
        if ident: yield ident,rows

def generate(root,out):
    seen=set()
    count=0
    with out.open('w',encoding='utf8',newline='\n') as dst:
        for line in (root/'Custom Scenery/scenery_packs.ini').read_text(encoding='utf-8-sig').splitlines():
            if not line.startswith('SCENERY_PACK '): continue
            pack=line[13:].strip()
            if pack=='*GLOBAL_AIRPORTS*': pack='Global Scenery/Global Airports'
            path=root/pack/'Earth nav data/apt.dat'
            if not path.exists(): continue
            for icao,rows in airports(path):
                if icao in seen or not rows: continue
                seen.add(icao)
                for row in rows:
                    dst.write(f'{icao} {row}\n')
                    count+=1
    print(len(seen),'airports,',count,'runway directions')
    if not count: raise RuntimeError('No runways')
if __name__=='__main__':
    generate(Path(sys.argv[1]),Path(sys.argv[2]))

