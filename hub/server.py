"""Local-only dashboard and UDP gateway. Python 3.10+, no mandatory packages."""
import json, socket, threading, time, uuid, sys, webbrowser
from pathlib import Path
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from planner import plan
from udp_camera import UDPCamera
from queue import Empty
from label_ai import LabelAI
from vision_overlay import encode_preview
import tempfile
ROOT=Path(__file__).resolve().parent
# Loopback by default; explicit trusted LAN interface only.
BIND='127.0.0.1'
if '--lan' in sys.argv:
    import ipaddress
    BIND=str(ipaddress.IPv4Address(sys.argv[sys.argv.index('--lan')+1]))
    if not ipaddress.ip_address(BIND).is_private or BIND=='0.0.0.0':raise ValueError('Use the laptop private LAN IPv4 address')
ALLOWED_ORIGINS={'http://'+BIND+':8765','http://127.0.0.1:8765'}
# The receiver, camera worker and HTTP handlers share mission state under LOCK.
CFG=json.loads((ROOT/'config.json').read_text()); KEY=CFG['link_key']; LOCK=threading.RLock()
NAV_PORT=5016; HUB_PORT=5017
UDP_CAM=UDPCamera(CFG.get('camera_ip_hint','')) if CFG.get('camera_source')=='udp' else None
preview_jpeg=None
AI=LabelAI()
state={'ip':None,'last_seen':0,'status':{},'ack':None,'plan':None,'mission':None,'camera_seen':0,'camera_error':'Camera not configured','camera_marker':None,'camera_marker_all':[],'manual':False,'start_pending':False,'home':None,'current_station':None,'leg_kind':None,'finished':False,'prep_busy':False,'prep_ack':None,'auto_run':False,'legs':[],'leg_number':0,'auto_error':'','completed_deliveries':0}
sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1);sock.bind(('',HUB_PORT));sock.settimeout(.12)

def send(msg,ip=None):
    ip=ip or state['ip']
    if ip: sock.sendto((KEY+'|'+msg).encode(),(ip,NAV_PORT))
def fresh(): return state['last_seen']>0 and time.monotonic()-state['last_seen']<2

# The receiver owns heartbeats and advances the itinerary from matching telemetry.
def receiver():
    last=0
    while True:
        now=time.monotonic()
        if now-last>.5:
            last=now
            with LOCK:
                try:
                    if state['ip']:
                        s=state['status']
                        active=s.get('mode') in ('TRACK','RECOVER','PAD_HOLD','ALIGN','TURN','STRAIGHT','UTURN','WAIT_MARKER')
                        if active and s.get('mission')==state['mission'] and not state['manual'] and now-state['camera_seen']>=2:
                            state.update(auto_run=False,auto_error='Camera lost during navigation')
                            send('STOP')
                        send('PING')
                    if state['auto_run'] and not fresh() and not state['start_pending']:
                        state.update(auto_run=False,auto_error='Robot connection lost; automatic continuation cancelled')
                    maybe_advance()
                    # ESP32 announces its subnet broadcast independently; this is fallback.
                    send('DISCOVER','255.255.255.255')
                except OSError: pass
        try: raw,addr=sock.recvfrom(1024)
        except (socket.timeout,OSError): continue
        p=raw.decode(errors='replace').split('|')
        if len(p)<3 or p[0]!=KEY: continue
        with LOCK:
            if p[1]=='HELLO' and p[2]=='CUBENAV-NAV-01':
                if not fresh() or state['ip']==addr[0]:
                    if state['ip']!=addr[0]: state.update(ip=addr[0],last_seen=0,status={})
                    send('PING')
            # STATUS field order is shared with firmware status(); keep both ends in sync.
            elif addr[0]==state['ip'] and p[1]=='STATUS' and p[2]=='CUBENAV-NAV-01' and len(p)==18:
                try:
                    state['status']={'mode':p[3],'mission':p[4],'index':int(p[5]),'total':int(p[6]),'mask':p[7],'error':float(p[8]),'sensor':p[9]=='1','audio':p[10]=='1','fault':p[11],'raw':[int(x) for x in p[12].split(',')],'motors':p[13]=='1','calibrated':p[14]=='1','payload':p[15],'handoff_seconds':int(p[16]),'hold_remaining_ms':int(p[17])}
                except (ValueError,IndexError): continue
                state['last_seen']=time.monotonic()
                if p[4]==state['mission']:
                    if p[3]=='FAULT': state.update(auto_run=False,auto_error=state['status']['fault'])
                    if p[3]=='IDLE' and not state['start_pending']: state['auto_run']=False
                    if state['plan'] and p[3]=='ARRIVED':
                        state['current_station']=state['plan']['path'][-1]
                        if state['leg_kind']=='RETURN':
                            state.update(finished=True,auto_run=False,completed_deliveries=max(0,len(state['legs'])-1))
                        else:
                            state['completed_deliveries']=max(state['completed_deliveries'],state['leg_number']+1)
                        maybe_advance()
            elif addr[0]==state['ip'] and p[1] in ('ACK','NACK') and len(p)>=4:
                reply={'kind':p[1],'mission':p[2],'message':p[3]}
                if p[2]==state['mission']:
                    state['ack']=reply;state['start_pending']=False
                    if p[1]=='NACK': state.update(auto_run=False,auto_error=reply['message'])
                elif state['prep_busy'] and p[2]==state.get('prep_id'): state['prep_ack']=reply
def camera():
    global preview_jpeg
    source=CFG.get('camera_source','')
    if source=='': return
    try:
        import cv2, numpy as np
        dictionary=cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco,CFG['camera_dictionary']))
        detector=cv2.aruco.ArucoDetector(dictionary,cv2.aruco.DetectorParameters())
    except Exception as e:
        with LOCK: state['camera_error']='Install OpenCV: '+str(e)
        return
    last_marker=None; count=0; last_mission=None;last_frame=0;was_stationary=None
    def process(frame, captured):
        nonlocal last_marker,count,last_mission,last_frame,was_stationary
        global preview_jpeg
        if frame is None or time.monotonic()-captured>=1: return
        # Use a separate bounded worker, and only infer handling while stationary.
        with LOCK: stationary=state['status'].get('mode') in (None,'IDLE','ARRIVED','FAULT')
        corners,ids,_=detector.detectMarkers(frame)
        station_by_id={v:k for k,v in CFG['marker_ids'].items()}
        markers=[] if ids is None else [{'id':int(i),'station':station_by_id.get(int(i)), 'corners':c.reshape(-1,2).tolist(), 'eligible_area':bool(abs(cv2.contourArea(c.reshape(-1,2)))>=CFG['marker_min_area'])} for c,i in zip(corners,ids.flatten())]
        seen=[m['id'] for m in markers if m['eligible_area']]
        if stationary: AI.offer(frame,captured,markers)
        elif was_stationary is not False: AI.invalidate(force=True)
        was_stationary=stationary
        # Native resolution detection; annotate before resizing and JPEG encoding.
        jpeg=encode_preview(frame,markers)
        with LOCK:
            preview_jpeg=jpeg
            state['camera_seen']=captured;state['camera_error']='';state['camera_marker']=seen;state['camera_marker_all']=markers
            s=state['status'];route=state['plan'];m=state['mission']
            # A camera observation alone is not arrival: the current leg must finish its junction sequence.
            eligible=route and m and s.get('mission')==m and s.get('mode') in ('TRACK','WAIT_MARKER') and s.get('index')==len(route['steps']) and not state['manual'] and fresh()
            marker=route['marker'] if eligible and route['marker'] in seen else None
            if m!=last_mission or marker is None or marker!=last_marker or captured-last_frame>0.75: count=0
            last_mission=m;last_marker=marker;last_frame=captured
            if marker is not None:
                count+=1
                if count>=CFG['marker_stable_frames']:
                    try: send(f'MARKER|{m}|{marker}')
                    except OSError: pass
    def unavailable(message):
        nonlocal count,last_marker
        global preview_jpeg
        count=0;last_marker=None
        AI.invalidate(force=True)
        with LOCK: state.update(camera_error=message,camera_seen=0,camera_marker=None,camera_marker_all=[]);preview_jpeg=None
    if UDP_CAM:
        threading.Thread(target=UDP_CAM.run,daemon=True).start()
        while True:
            try: captured,jpeg=UDP_CAM.queue.get(timeout=.4)
            except Empty:
                with LOCK: stale=not state['camera_seen'] or time.monotonic()-state['camera_seen']>=2
                if stale: unavailable(UDP_CAM.status()[1] or 'Waiting for decodable camera frames')
                continue
            try: process(cv2.imdecode(np.frombuffer(jpeg,dtype=np.uint8),cv2.IMREAD_COLOR),captured)
            except cv2.error as e: unavailable('Camera decode/processing error: '+str(e))
    else:
        while True:
            cap=cv2.VideoCapture(int(source) if str(source).isdigit() else source)
            if not cap.isOpened():
                unavailable('Camera connection failed; retrying');cap.release();time.sleep(2);continue
            while True:
                ok,frame=cap.read()
                if not ok: break
                try: process(frame,time.monotonic())
                except cv2.error as e: unavailable('Camera processing error: '+str(e))
                time.sleep(.02)
            cap.release();unavailable('Camera stream interrupted; reconnecting');time.sleep(1)

# Live state for the UI; no historical mission log is stored here.
def snapshot():
    with LOCK:
        return {'connected':fresh(),'ip':state['ip'],'status':state['status'],'ack':state['ack'],'route':state['plan'],'mission':state['mission'],'camera_ready':state['camera_seen']>0 and time.monotonic()-state['camera_seen']<2,'camera_ip':UDP_CAM.status()[0] if UDP_CAM else None,'camera_udp':UDP_CAM is not None,'camera_fps':UDP_CAM.preview()[2] if UDP_CAM else None,'camera_error':state['camera_error'],'camera_marker':state['camera_marker'],'camera_marker_all':state['camera_marker_all'],'manual':state['manual'],'start_pending':state['start_pending'],'nodes':CFG['nodes'],'edges':CFG['edges'],'stations':CFG['marker_ids'],'home':state['home'],'current_station':state['current_station'],'leg_kind':state['leg_kind'],'finished':state['finished'],'prep_busy':state['prep_busy'],'auto_run':state['auto_run'],'auto_error':state['auto_error'],'leg_number':state['leg_number'],'itinerary':[{'kind':leg['kind'],'path':leg['route']['path']} for leg in state['legs']],'completed_deliveries':state['completed_deliveries'],'ai':AI.snapshot()}

def prepare(what,value):
    if what=='PAYLOAD' and value not in ('FRAGILE','URGENT'): raise ValueError('Invalid handling class')
    if what=='HANDOFF' and (type(value) is not int or value not in (4,5,7,10,15,20,30)): raise ValueError('Invalid handoff duration')
    if what not in ('PAYLOAD','HANDOFF','RESET'): raise ValueError('Unknown preparation action')
    with LOCK:
        if not fresh() or not state['status'].get('audio'): raise ValueError('Navigation and WROOM audio must be online')
        if state['status'].get('mode') not in ('IDLE','ARRIVED','FAULT') or state['auto_run'] or state['start_pending'] or state['prep_busy']: raise ValueError('Robot is busy')
        req=uuid.uuid4().hex[:16];state.update(prep_busy=True,prep_id=req,prep_ack=None)
        try:send(f'PREP|{req}|{what}|{value}')
        except OSError:state['prep_busy']=False;raise
    try:
        deadline=time.monotonic()+2.0
        while time.monotonic()<deadline:
            with LOCK:
                ack=state['prep_ack']
                if ack:
                    if ack['kind']!='ACK':raise ValueError('Robot rejected confirmation: '+ack['message'])
                    return {'message':'Robot acknowledged '+what.lower(),'ack':ack}
            time.sleep(.025)
        raise ValueError('No robot acknowledgment. Check connection; do not assume confirmation.')
    finally:
        with LOCK:state['prep_busy']=False

# Preplan every leg, including the return, before sending the first START.
def build_itinerary(start_station, goals):
    if not isinstance(goals,list) or not 1<=len(goals)<=3 or any(not isinstance(g,str) for g in goals):
        raise ValueError('Select one to three delivery stations')
    if start_station not in CFG['marker_ids'] or start_station in goals or len(set(goals))!=len(goals):
        raise ValueError('Select distinct destinations other than the starting station')
    stops=[start_station]+goals+[start_station]
    return [{'kind':'DELIVERY' if i==0 else 'RETURN' if i==len(stops)-2 else 'NEXT','route':plan(CFG,a,b)} for i,(a,b) in enumerate(zip(stops,stops[1:]))]

# Caller holds LOCK. Each leg gets a fresh ID so stale telemetry cannot advance the queue.
def dispatch_leg(number):
    leg=state['legs'][number];route=leg['route'];m=uuid.uuid4().hex[:16]
    state.update(plan=route,mission=m,ack=None,start_pending=True,leg_kind=leg['kind'],leg_number=number,finished=False,auto_error='')
    try:
        send(f"START|{m}|{route['sequence']}|{route['marker']}|{state['status']['payload']}|{leg['kind']}")
    except OSError:
        state.update(auto_run=False,start_pending=False,auto_error='Could not send route')
        raise
    # One bounded retry of the identical command; S3 ACKs duplicate mission IDs.
    timer=threading.Timer(.8,retry_pending,args=(m,));timer.daemon=True;timer.start()
    timer=threading.Timer(2.5,expire_pending,args=(m,));timer.daemon=True;timer.start()
    return {'mission':m,'route':route,'message':'Mission dispatched; automatic return enabled'}

# Reuse the mission ID on retry; the firmware treats START as idempotent.
def retry_pending(m):
    with LOCK:
        if state['auto_run'] and state['start_pending'] and state['mission']==m:
            leg=state['legs'][state['leg_number']];route=leg['route']
            try:send(f"START|{m}|{route['sequence']}|{route['marker']}|{state['status']['payload']}|{leg['kind']}")
            except OSError:pass

def maybe_advance():
    # Called under LOCK by receiver; no browser polling/click required.
    s=state['status']
    if not state['auto_run'] or state['start_pending'] or state['finished'] or not fresh():return
    if s.get('mission')!=state['mission'] or s.get('mode')!='ARRIVED':return
    if state['leg_kind']=='RETURN':return
    if not state['camera_seen'] or time.monotonic()-state['camera_seen']>=2:
        state.update(auto_run=False,auto_error='Camera unavailable; automatic continuation cancelled')
        try:send('STOP')
        except OSError:pass
        return
    if not all(s.get(k) for k in ('sensor','audio','motors','calibrated')) or not s.get('payload') or not s.get('handoff_seconds'):
        state.update(auto_run=False,auto_error='Robot not ready for continuation');return
    try:dispatch_leg(state['leg_number']+1)
    except (OSError,IndexError,KeyError):state.update(auto_run=False,auto_error='Automatic next leg could not be sent')

def start(body):
    with LOCK:
        s=state['status']
        if body.get('kind','DELIVERY')!='DELIVERY':raise ValueError('Next legs are dispatched automatically')
        if not fresh() or not all(s.get(k) for k in ('sensor','motors','calibrated','audio')): raise ValueError('Navigation, sensor, audio and motor enable must be ready')
        if s.get('mode') not in ('IDLE','ARRIVED','FAULT') or state['auto_run'] or state['start_pending'] or state['prep_busy']:raise ValueError('Stop or wait for the current mission first')
        if body.get('aligned') is not True:raise ValueError('Place the robot at the starting station facing its outgoing path')
        if not state['camera_seen'] or time.monotonic()-state['camera_seen']>=2:raise ValueError('Camera unavailable')
        if s.get('payload') not in ('FRAGILE','URGENT') or not s.get('handoff_seconds'):raise ValueError('Confirm handling and collection time first')
        detected=AI.snapshot()
        if detected['ambiguous'] or (detected['candidate'] and detected['candidate']!=s['payload']):raise ValueError('Live detection conflicts with the confirmed class')
        goals=body.get('goals',[body.get('goal')]);legs=build_itinerary(body['start'],goals)
        state.update(home=body['start'],current_station=body['start'],legs=legs,leg_number=0,auto_run=True,auto_error='',completed_deliveries=0,manual=False)
        return dispatch_leg(0)
# A missing ACK is ambiguous: cancel continuation and request STOP.
def expire_pending(m):
    with LOCK:
        if state['mission']==m and state['start_pending']:
            state.update(start_pending=False,auto_run=False,auto_error='No robot ACK');state['ack']={'kind':'TIMEOUT','mission':m,'message':'No ACK; STOP and verify robot before retrying'}
            try:send('STOP')
            except OSError:pass
class Handler(BaseHTTPRequestHandler):
    def reply(self,data,code=200):
        b=json.dumps(data).encode();self.send_response(code);self.send_header('Content-Type','application/json');self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b)
    def latest_image(self):
        with LOCK:
            if not state['camera_seen'] or time.monotonic()-state['camera_seen']>=2:return None,None
            stationary=state['status'].get('mode') in (None,'IDLE','ARRIVED','FAULT')
            if stationary:
                annotated=AI.annotated_preview()
                if annotated:return annotated[0],('ai',annotated[1])
            return preview_jpeg,('aruco',state['camera_seen'])
    def do_GET(self):
        if self.path.split('?',1)[0]=='/api/camera.mjpg':
            self.send_response(200);self.send_header('Content-Type','multipart/x-mixed-replace; boundary=frame');self.send_header('Cache-Control','no-store');self.end_headers()
            last=None;empty_since=time.monotonic();self.connection.settimeout(3)
            try:
                while True:
                    b,seq=self.latest_image()
                    if b and seq!=last:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(b)).encode()+b'\r\n\r\n'+b+b'\r\n');self.wfile.flush();last=seq;empty_since=time.monotonic()
                    elif not b and time.monotonic()-empty_since>3: break
                    time.sleep(.025)
            except (OSError,ConnectionError): pass
            return
        if self.path=='/api/state': self.reply(snapshot());return
        if self.path=='/api/camera.jpg':
            b,_=self.latest_image()
            if not b: self.reply({'error':'No fresh camera frame'},503);return
            self.send_response(200);self.send_header('Content-Type','image/jpeg');self.send_header('Cache-Control','no-store');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b);return
        if self.path.split('?',1)[0] in ('/','/index.html'):
            b=(ROOT/'index.html').read_bytes();self.send_response(200);self.send_header('Content-Type','text/html; charset=utf-8');self.send_header('Content-Length',str(len(b)));self.end_headers();self.wfile.write(b);return
        self.reply({'error':'Not found'},404)
    def do_POST(self):
        # Restrict browser POSTs to configured origins. This is not user authentication.
        if self.headers.get('Origin') not in ALLOWED_ORIGINS: self.reply({'error':'Open the configured dashboard URL directly'},403);return
        try:
            n=int(self.headers.get('Content-Length',0));
            # The uploaded weights are loaded locally. Only accept models from a trusted source.
            if self.path=='/api/model':
                if not 0<n<=100*1024*1024:raise ValueError('Choose a trusted .pt model up to 100 MB')
                if self.headers.get('Content-Type')!='application/octet-stream':raise ValueError('Expected model file bytes')
                name=Path(self.headers.get('X-Model-Name','model.pt')).name
                if not name.lower().endswith('.pt') or len(name)>160:raise ValueError('Choose a .pt file')
                with LOCK:
                    if state['start_pending'] or state['status'].get('mode') not in (None,'IDLE','ARRIVED','FAULT'):raise ValueError('Stop the robot before loading a model')
                if AI.snapshot()['loading']:raise ValueError('Model loading already in progress')
                path=None
                try:
                    with tempfile.NamedTemporaryFile(suffix='.pt',delete=False) as f:
                        path=f.name;remaining=n
                        self.connection.settimeout(20)
                        while remaining:
                            b=self.rfile.read(min(65536,remaining))
                            if not b:raise ValueError('Incomplete model upload')
                            f.write(b);remaining-=len(b)
                    AI.submit(path,name);path=None
                finally:
                    if path:
                        try:Path(path).unlink()
                        except OSError:pass
                self.reply({'message':'Model received; wait for local YOLO load result'});return
            if not 0<=n<=8192: raise ValueError('Body too large')
            body=json.loads(self.rfile.read(n) or b'{}')
            if self.path=='/api/plan': result=plan(CFG,body['start'],body['goal'])
            elif self.path=='/api/start': result=start(body)
            elif self.path=='/api/confirm_payload':
                label=body.get('payload')
                with LOCK:
                    ai=AI.snapshot();camera_fresh=state['camera_seen']>0 and time.monotonic()-state['camera_seen']<2
                    if not (body.get('supervised_manual') is True and CFG.get('allow_manual_label_test',False)):
                        if not camera_fresh or not ai['label'] or ai['label']!=label:raise ValueError('Wait for a fresh, stable YOLO detection matching the selected label')
                result=prepare('PAYLOAD',label)
            elif self.path=='/api/set_handoff': result=prepare('HANDOFF',body.get('hold_seconds'))
            elif self.path=='/api/ai_confidence': AI.set_conf(body.get('confidence'));result={'message':'Detection confidence updated'}
            elif self.path=='/api/new_delivery':
                with LOCK:
                    if state['auto_run']: raise ValueError('Stop the active mission first')
                result=prepare('RESET','0')
                with LOCK:state.update(home=None,current_station=None,plan=None,mission=None,leg_kind=None,finished=False,ack=None,legs=[],leg_number=0,completed_deliveries=0,auto_run=False,auto_error='')
            elif self.path=='/api/finish': raise ValueError('Mission completes automatically at the verified home station')

            elif self.path=='/api/camera_control':
                if not UDP_CAM: raise ValueError('UDP camera mode required')
                kind=body.get('kind');ranges={'EXP':(0,1200),'GAIN':(0,30),'BRIGHTNESS':(-2,2),'CONTRAST':(-2,2),'QUALITY':(4,63),'AWB':(0,1)}
                if kind=='AUTO': command='CMD:AUTO'
                elif kind in ranges:
                    value=body.get('value');lo,hi=ranges[kind]
                    if type(value) is not int or not lo<=value<=hi: raise ValueError('Invalid camera setting')
                    command=f'CMD:{kind}:{value}'
                else: raise ValueError('Unknown camera setting')
                UDP_CAM.command(command);result={'message':'Camera command sent (no device acknowledgement)'}
            # Cancel the itinerary before sending STOP, so ARRIVED cannot launch another leg.
            elif self.path=='/api/stop':
                with LOCK:
                    state.update(auto_run=False,start_pending=False,auto_error='Stopped by operator')
                    for _ in range(3):send('STOP')
                result={'message':'STOP sent; confirm stopped status physically'}
            elif self.path=='/api/audio':
                with LOCK:
                    if not fresh(): raise ValueError('Navigation node offline')
                    send('AUDIO_TEST')
                result={'message':'Audio test requested'}
            elif self.path=='/api/manual_arrival':
                with LOCK:
                    s=state['status'];route=state['plan'];m=state['mission']
                    if not state['manual'] or not fresh() or not route or s.get('mission')!=m or s.get('mode')!='TRACK' or s.get('index')!=len(route['steps']): raise ValueError('Not eligible for supervised arrival confirmation')
                    if body.get('confirmed') is not True: raise ValueError('Visually verify the destination and stopping position')
                    send(f"MARKER|{m}|{route['marker']}")
                result={'message':'Manual arrival confirmation sent; verify robot stopped'}
            else:self.reply({'error':'Not found'},404);return
            self.reply(result)
        except (ValueError,KeyError,TypeError,OSError) as e: self.reply({'error':str(e)},400)
    def log_message(self,fmt,*args): pass
if __name__=='__main__':
    threading.Thread(target=AI.run,daemon=True).start();threading.Thread(target=receiver,daemon=True).start();threading.Thread(target=camera,daemon=True).start()
    print('CUBE-NAV operator dashboard: http://'+BIND+':8765',flush=True)
    httpd=ThreadingHTTPServer((BIND,8765),Handler)
    if '--open' in sys.argv: threading.Timer(.5,lambda:webbrowser.open('http://'+BIND+':8765')).start()
    try: httpd.serve_forever()
    except KeyboardInterrupt:
        with LOCK:
            for _ in range(3):send('STOP')
        print('Stop requested; confirm motors stopped.')
