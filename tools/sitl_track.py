#!/usr/bin/env python3
"""Fly ArduPlane SITL without a screen and record its 20 Hz position as a track for predict_compare.py.

  python3 tools/sitl_track.py N WIND_MPS survey|random|loiter [OUT_DIR]

N (0-9) picks the run's own ports from 36700 + 100 N, away from a live ground station, and the
random seed. Writes OUT_DIR/track_PLAN_WIND.csv, about 90 s for up to 700 s of flight. Needs
~/ardupilot with ArduPlane SITL built. Talks only to the simulator it starts.
"""
import math
import os
import random
import subprocess
import sys
import tempfile
import time

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as M
if len(sys.argv) < 4 or sys.argv[3] not in ('survey', 'random', 'loiter'):
    sys.exit(__doc__)
idx,wind,plan=int(sys.argv[1]),float(sys.argv[2]),sys.argv[3]
S = sys.argv[4] if len(sys.argv) > 4 else '.'
d = tempfile.mkdtemp(prefix='sitl_track_')
P=36700+100*idx
HOME=(40.0,30.0,100.0)
log=open(d+'/out.txt','w')
p=subprocess.Popen([os.path.expanduser('~/ardupilot/build/sitl/bin/arduplane'),'-w','--model','plane','--speedup','8','--home','40.0,30.0,100,0',
 '--defaults',os.path.expanduser('~/ardupilot/Tools/autotest/models/plane.parm'),'--base-port',str(P),'--rc-in-port',str(P+50),'--sim-port-in',str(P+51),'--sim-port-out',str(P+52)],cwd=d,stdout=log,stderr=log)
try:
    time.sleep(2)
    m=mavutil.mavlink_connection(f'tcp:127.0.0.1:{P}',source_system=255,retries=20)
    m.wait_heartbeat(timeout=30)
    def par(k,v): m.mav.param_set_send(1,1,k.encode(),v,9); time.sleep(.05)
    for k,v in dict(SIM_WIND_SPD=wind,SIM_WIND_DIR=240,SIM_WIND_TURB=wind/8,WP_RADIUS=40).items(): par(k,v)
    m.mav.request_data_stream_send(1,1,M.MAV_DATA_STREAM_POSITION,20,1)
    m.mav.command_long_send(1,1,M.MAV_CMD_SET_MESSAGE_INTERVAL,0,33,50000,0,0,0,0,0)
    r=random.Random(idx)
    def ll(e,n): return int((HOME[0]+n/111132)*1e7),int((HOME[1]+e/(111132*math.cos(math.radians(HOME[0]))))*1e7)
    it=[(16,0,0,0,0,0,0),(22,15,0,0,0,0,60)]
    if plan=='survey':
        for i in range(8):
            x=-350+i*100
            for y in ((250,900) if i%2==0 else (900,250)): it.append((16,0,0,0,0,x,y,100))
    elif plan=='random':
        for i in range(25): it.append((16,0,0,0,0,r.uniform(-900,900),r.uniform(-900,900),r.uniform(60,150)))
    elif plan=='loiter':
        for rad in (80,-120,200): it.append((18,5,0,rad,0,300,400,100))
    items=[]
    for i,t in enumerate(it):
        if len(t)==7: cmd,p1,p2,p3,p4,_,alt=t; x,y=ll(0,0)
        else: cmd,p1,p2,p3,p4,e,n,alt=t; x,y=ll(e,n)
        items.append(M.MAVLink_mission_item_int_message(1,1,i,3,cmd,0,1,p1,p2,p3,p4,x,y,alt))
    m.mav.mission_count_send(1,1,len(items))
    while True:
        q=m.recv_match(type=['MISSION_REQUEST','MISSION_REQUEST_INT','MISSION_ACK'],blocking=True,timeout=10)
        if q is None: raise SystemExit('no mission request')
        if q.get_type()=='MISSION_ACK': print('mission ack',q.type); break
        m.mav.send(items[q.seq])
    t0=time.time()
    while time.time()-t0<60:
        m.set_mode('AUTO'); m.mav.command_long_send(1,1,400,0,1,0,0,0,0,0,0)
        h=m.recv_match(type='HEARTBEAT',blocking=True,timeout=3)
        if h and h.get_srcComponent()==1 and h.base_mode&128 and h.custom_mode==10: break
        time.sleep(.5)
    else: raise SystemExit('did not arm')
    f=open(f'{S}/track_{plan}_{int(wind)}.csv','w'); n=0; last=0; tstart=None
    while time.time()-t0<240:
        x=m.recv_match(type=['GLOBAL_POSITION_INT','STATUSTEXT'],blocking=True,timeout=5)
        if x is None: break
        if x.get_type()=='STATUSTEXT':
            if 'Mission' in x.text and 'complete' in x.text.lower(): break
            continue
        if x.time_boot_ms<=last: continue
        last=x.time_boot_ms
        if x.relative_alt<40000 and n==0: continue
        tstart=tstart or last
        e=(x.lon/1e7-HOME[1])*111132*math.cos(math.radians(HOME[0])); nn=(x.lat/1e7-HOME[0])*111132
        f.write(f'{last/1000:.3f},{e:.3f},{nn:.3f},{x.relative_alt/1000:.3f},{x.vy/100},{x.vx/100},{-x.vz/100}\n'); n+=1
        if last-tstart>700000: break
    print(plan,wind,'points',n,'sim seconds',(last-tstart)/1000 if tstart else 0)
finally:
    p.terminate(); p.wait()
