"""Baylands fixed-wing QGC plan -> Gazebo pose. Python 3 stdlib only."""
import json, math, os, sys, re, subprocess, time
from pathlib import Path
from xml.etree import ElementTree as ET

def point(ll):
    lat, lon = map(float,ll[:2])
    if not (-90 <= lat <= 90 and -180 <= lon <= 180) or (lat,lon)==(0,0):
        raise ValueError("Missing or invalid geographic coordinate")
    return math.radians(lat), math.radians(lon)

def ecef(lat,lon,h):
    f=1/298.257223563
    e2=f*(2-f)
    r=6378137/math.sqrt(1-e2*math.sin(lat)**2)
    return ((r+h)*math.cos(lat)*math.cos(lon),(r+h)*math.cos(lat)*math.sin(lon),
            (r*(1-e2)+h)*math.sin(lat))

def compute(plan,world,z):
    m=json.loads(Path(plan).read_text(encoding='utf-8-sig'))['mission']
    home=m['plannedHomePosition']
    tk=next((i for i in m['items'] if i.get('command')==22),None)
    if not tk or tk['frame'] not in (0,3,5,6,10,11):
        raise ValueError('Expected a global fixed-wing TAKEOFF (command 22)')
    takeoff=tk['params'][4:6]
    s=ET.parse(world).find("./world[@name='baylands']/spherical_coordinates")
    if s is None or s.findtext('surface_model','EARTH_WGS84').strip()!='EARTH_WGS84' or s.findtext('world_frame_orientation','ENU').strip()!='ENU' or float(s.findtext('heading_deg','0'))!=0:
        raise ValueError("Need a Baylands WGS84 ENU world with zero heading offset")
    lat,lon=point([s.findtext('latitude_deg'),s.findtext('longitude_deg')])
    h=float(s.findtext('elevation','0'))
    origin=ecef(lat,lon,h)
    def en(ll):
        dx,dy,dz=[a-b for a,b in zip(ecef(*point(ll),h),origin)]
        return (-math.sin(lon)*dx+math.cos(lon)*dy,
                -math.sin(lat)*(math.cos(lon)*dx+math.sin(lon)*dy)+math.cos(lat)*dz)
    x,y=en(home)
    u,v=en(takeoff)
    distance=math.hypot(u-x,v-y)
    if not all(map(math.isfinite,[x,y,z,distance])) or distance<1 or math.hypot(x,y)>10000:
        raise ValueError("Check world, plan and takeoff direction")
    yaw=math.atan2(v-y,u-x)
    return dict(east_m=x,north_m=y,world_z_m=z,heading_deg=(90-math.degrees(yaw))%360,
                yaw_rad=yaw, qz=math.sin(yaw/2),qw=math.cos(yaw/2),takeoff_distance_m=distance,
                takeoff_east_m=u,takeoff_north_m=v)

def check(name,p):
    # Check the actual spawned pose after settling. No live pose is sent to fusion.
    prev=None
    for _ in range(8):
        time.sleep(0.6)
        result=subprocess.run(['gz','model','-m',name,'--pose'],text=True,
                              capture_output=True,timeout=8,check=True)
        rows=re.findall(r'\[\s*([-+.0-9eE]+)\s+([-+.0-9eE]+)\s+([-+.0-9eE]+)\s*\]',result.stdout)
        if len(rows)<2: raise ValueError('Cannot parse gz model --pose')
        x,y,z,r,pitch,yaw=map(float,rows[-2]+rows[-1])
        if not all(map(math.isfinite,[x,y,z,r,pitch,yaw])): raise ValueError('Invalid model pose')
        if prev is not None and math.dist(prev,(x,y,z))<0.03 and abs(z-p['world_z_m'])>0.01:
            err=math.hypot(x-p['east_m'],y-p['north_m'])
            dh=abs(math.degrees(math.remainder(yaw-p['yaw_rad'],2*math.pi)))
            print(f'Settled pose x={x:.3f} y={y:.3f} z={z:.3f}, XY offset {err:.2f} m, heading error {dh:.2f} deg')
            if err>1 or dh>5 or max(abs(r),abs(pitch))>0.30 or abs(z-p['world_z_m'])>2:
                raise ValueError('Unexpected pose. Check terrain contact and alignment.')
            return
        prev=(x,y,z)
    raise ValueError('No settled pose detected. Check the terrain, simulation clock and PLANE_SPAWN_Z.')

def main():
    mode,plan,world,out,*params=sys.argv[1:]
    out=Path(out)
    p=compute(plan,world,float(os.environ.get('PLANE_SPAWN_Z','1')))
    if mode=='preview':
        print(json.dumps(p,indent=2))
    elif mode=='spawn':
        print(*(p[k] for k in ('east_m','north_m','world_z_m','heading_deg','qz','qw')))
    elif mode=='check':
        check(params[0],p)
        temp=out.with_suffix('.tmp')
        temp.write_text(json.dumps(p,indent=2)+'\n')
        temp.replace(out)
    else: raise ValueError('Expected preview, spawn or check')

if __name__=='__main__':
    main()
