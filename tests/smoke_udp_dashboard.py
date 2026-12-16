"""Run with OpenCV installed and dashboard closed; fake camera, no robot needed."""
import json, socket, struct, subprocess, sys, time, urllib.request
from pathlib import Path
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1]
# The test owns the local server and requires its ports to be free.
proc=subprocess.Popen([sys.executable,str(ROOT/'hub/server.py')],stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
base='http://127.0.0.1:8765'
def get(path):
    with urllib.request.urlopen(base+path,timeout=2) as r:return r.read()
try:
    for _ in range(40):
        if proc.poll() is not None: raise RuntimeError(proc.stdout.read().decode())
        try: get('/api/state');break
        except OSError: time.sleep(.1)
    else: raise RuntimeError('Server unavailable')
    time.sleep(.5)
    # Feed the exact firmware packet format; synthetic camera at loopback.
    img=np.full((480,640),255,np.uint8)
    img[100:300,200:400]=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),4,200)
    ok,encoded=cv2.imencode('.jpg',img);assert ok
    raw=encoded.tobytes();n=(len(raw)+1399)//1400
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
        s.sendto(b'HELLO',('127.0.0.1',5007))
        time.sleep(.1)
        for fid in range(1,6):
            for i in reversed(range(n)):
                s.sendto(struct.pack('<IIII',fid,len(raw),i,n)+raw[i*1400:(i+1)*1400],('127.0.0.1',5005))
            time.sleep(.12)
    state=json.loads(get('/api/state'));assert state['camera_ready'],state;assert 4 in state['camera_marker'],state
    assert state['camera_marker_all'][0]['station']=='D4'
    annotated=get('/api/camera.jpg');assert annotated!=raw
    image=cv2.imdecode(np.frombuffer(annotated,np.uint8),cv2.IMREAD_COLOR);assert image is not None
    assert np.any(image[:,:,0].astype(int)-image[:,:,2].astype(int)>30), 'Missing blue ArUco outline'
    with urllib.request.urlopen(base+'/api/camera.mjpg',timeout=2) as r:
        assert 'multipart/x-mixed-replace' in r.headers['Content-Type']
        assert r.readline()==b'--frame\r\n'
        assert r.readline()==b'Content-Type: image/jpeg\r\n'
        size=int(r.readline().split(b':')[1]);assert r.readline()==b'\r\n'
        assert r.read(size)==annotated
    assert state['camera_fps']>0
    print('PASS: annotated JPEG, visible ArUco outline, MJPEG boundary and payload, measured FPS')
    print('PASS: UDP JPEG -> OpenCV -> ArUco ID 4 -> HTTP preview')
    time.sleep(2.2)
    assert not json.loads(get('/api/state'))['camera_ready']
    print('PASS: stalled frame freshness expires')
finally:
    proc.terminate();proc.wait(timeout=5)
