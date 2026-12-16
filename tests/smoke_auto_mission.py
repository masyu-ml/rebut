"""HTTP/UDP integration with synthetic ArUco frames and simulated S3 status. No hardware."""
import json,socket,threading,subprocess,sys,time,urllib.request,urllib.error,tempfile,shutil,struct
from pathlib import Path
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1];cfg=json.loads((ROOT/'hub/config.json').read_text());key=cfg['link_key'];base='http://127.0.0.1:8765'
# Use an isolated config for simulated confirmation; do not enable the test bypass on the robot hub.
with tempfile.TemporaryDirectory() as td:
    hub=Path(td)/'hub';shutil.copytree(ROOT/'hub',hub);(hub/'config.json').write_text(json.dumps({**cfg,'allow_manual_label_test':True,'camera_ip_hint':'127.0.0.1'}));proc=subprocess.Popen([sys.executable,str(hub/'server.py')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
    robot=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);robot.bind(('127.0.0.1',5016));robot.settimeout(.1)
    state={'mode':'IDLE','mission':'','index':0,'total':0,'payload':'','hold':0};commands=[];stop=threading.Event();lock=threading.RLock();marker=[4]
    def send(msg):robot.sendto((key+'|'+msg).encode(),('127.0.0.1',5017))
    def status():send('STATUS|CUBENAV-NAV-01|{mode}|{mission}|{index}|{total}|00011000|0|1|1||1,1,1,0,0,1,1,1|1|1|{payload}|{hold}|0'.format(**state))
    def robot_run():
        while not stop.is_set():
            try:data,_=robot.recvfrom(1024)
            except socket.timeout:continue
            p=data.decode().split('|');cmd=p[1]
            with lock:
                commands.append(p[1:])
                if cmd=='PING':status()
                elif cmd=='PREP':
                    if p[3]=='PAYLOAD':state['payload']=p[4]
                    elif p[3]=='HANDOFF':state['hold']=int(p[4])
                    elif p[3]=='RESET':state.update(payload='',hold=0)
                    send('ACK|'+p[2]+'|PREP_ACCEPTED');status()
                elif cmd=='START':
                    if p[2]!=state['mission']:state.update(mission=p[2],mode='ANNOUNCE',index=0,total=len(p[3]))
                    send('ACK|'+p[2]+'|ACCEPTED');status()
                elif cmd=='STOP':state.update(mode='IDLE',payload='',hold=0);status()
    def camera_run():
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50);fid=0
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as c:
            while not stop.is_set():
                img=np.full((480,640),255,np.uint8);img[100:300,200:400]=cv2.aruco.generateImageMarker(dictionary,marker[0],200)
                _,encoded=cv2.imencode('.jpg',img);data=encoded.tobytes();fid+=1;n=(len(data)+1399)//1400
                for i in range(n):c.sendto(struct.pack('<IIII',fid,len(data),i,n)+data[i*1400:(i+1)*1400],('127.0.0.1',5005))
                stop.wait(.10)
    def get():
        with urllib.request.urlopen(base+'/api/state',timeout=3) as r:return json.load(r)
    def post(path,body):
        req=urllib.request.Request(base+path,data=json.dumps(body).encode(),headers={'Content-Type':'application/json','Origin':base})
        with urllib.request.urlopen(req,timeout=4) as r:return json.load(r)
    def wait(fn):
        for _ in range(100):
            try:
                if fn():return
            except OSError:pass
            time.sleep(.05)
        raise AssertionError('Timed out')
    def leg(kind):
        x=get();return x['leg_kind']==kind and x['ack'] and x['ack']['kind']=='ACK' and x['status']['mission']==x['mission']
    def setmode(mode,complete=False):
        with lock:
            state['mode']=mode
            if complete:state['index']=state['total']
            status()
    def marker_sent(mid,ident):
        with lock:return any(c[:3]==['MARKER',mid,str(ident)] for c in commands)
    rt=threading.Thread(target=robot_run,daemon=True);ct=threading.Thread(target=camera_run,daemon=True);rt.start();ct.start()
    try:
        wait(lambda:get() is not None)
        for _ in range(3):send('HELLO|CUBENAV-NAV-01');time.sleep(.15)
        wait(lambda:get()['connected'] and get()['camera_ready'])
        post('/api/confirm_payload',{'payload':'FRAGILE','supervised_manual':True});wait(lambda:get()['status']['payload']=='FRAGILE')
        post('/api/set_handoff',{'hold_seconds':5});wait(lambda:get()['status']['handoff_seconds']==5)
        r=post('/api/start',{'start':'D1','goal':'D4','goals':['D4','D3'],'aligned':True,'kind':'DELIVERY'});wait(lambda:leg('DELIVERY'));m=r['mission']
        assert r['route']['marker']==4
        setmode('TRACK');time.sleep(.55);assert not marker_sent(m,4),'Early marker accepted'
        marker[0]=1;setmode('WAIT_MARKER',True);time.sleep(.65);assert not marker_sent(m,1) and not marker_sent(m,4),'Wrong marker accepted'
        marker[0]=4;wait(lambda:marker_sent(m,4));setmode('HANDOFF_AUDIO');time.sleep(.3);assert get()['leg_kind']=='DELIVERY'
        setmode('HANDOFF_TIMER');time.sleep(.3);assert get()['leg_kind']=='DELIVERY'
        setmode('ARRIVED',True);wait(lambda:leg('NEXT'));m2=get()['mission'];assert m2!=m and get()['current_station']=='D4'
        setmode('UTURN');marker[0]=2;time.sleep(.55);assert not marker_sent(m2,2),'U-turn marker accepted'
        setmode('WAIT_MARKER',True);wait(lambda:marker_sent(m2,2));setmode('ARRIVED',True);wait(lambda:leg('RETURN'));m3=get()['mission'];assert m3!=m2
        marker[0]=0;setmode('TRACK',True);wait(lambda:marker_sent(m3,0));setmode('HANDOFF_AUDIO');time.sleep(.25);assert not get()['finished']
        with lock:state.update(mode='ARRIVED',payload='',hold=0);status()
        wait(lambda:get()['finished']);assert get()['current_station']=='D1' and get()['completed_deliveries']==2
        assert len({c[1] for c in commands if c[0]=='START'})==3
        # A stop before ARRIVED must prevent automatic continuation even if stale arrival telemetry appears.
        post('/api/confirm_payload',{'payload':'FRAGILE','supervised_manual':True});wait(lambda:get()['status']['payload']=='FRAGILE')
        post('/api/set_handoff',{'hold_seconds':5});wait(lambda:get()['status']['handoff_seconds']==5)
        post('/api/start',{'start':'D1','goal':'D2','aligned':True});wait(lambda:leg('DELIVERY'))
        post('/api/stop',{});wait(lambda:get()['status']['mode']=='IDLE');setmode('ARRIVED',True);time.sleep(.6);assert not get()['auto_run'] and get()['leg_kind']=='DELIVERY'
        print('PASS: HTTP/UDP multi-delivery itinerary, expected-marker gate, terminal WAIT_MARKER, handoff gating, autonomous next/return route, home verification and STOP cancellation (mock S3).')
    finally:
        stop.set();rt.join(1);ct.join(1);robot.close();proc.terminate();proc.wait(timeout=5)
