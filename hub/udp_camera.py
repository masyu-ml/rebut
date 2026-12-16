"""Receiver for the original single CUBE-NAV perception node protocol."""
import socket, struct, time, select, threading
from queue import Queue, Empty, Full
from collections import deque

# Wire format: frame ID, JPEG length, chunk index, chunk count (little-endian uint32).
HEADER=struct.Struct('<IIII')
CHUNK=1400
MAX_FRAME=400000

class Assembler:
    def __init__(self):
        self.frames={}
        self.completed={}
    def push(self, packet, ip, now):
        # Expire incomplete frames and duplicate IDs so packet loss cannot grow memory without bound.
        self.frames={k:v for k,v in self.frames.items() if now-v[0]<0.8}
        self.completed={k:v for k,v in self.completed.items() if now-v<0.8}
        if len(packet)<HEADER.size: return
        fid,size,index,total=HEADER.unpack_from(packet)
        data=packet[HEADER.size:]
        if not 1000<=size<=MAX_FRAME or total!=(size+CHUNK-1)//CHUNK or index>=total: return
        if len(data)!=min(CHUNK,size-index*CHUNK): return
        # Frame IDs are scoped to the sending camera.
        key=(ip,fid)
        if key in self.completed: return
        if key not in self.frames:
            if len(self.frames)>=12: del self.frames[next(iter(self.frames))]
            self.frames[key]=(now,size,total,{})
        _,oldsize,oldtotal,parts=self.frames[key]
        if (oldsize,oldtotal)!=(size,total):
            del self.frames[key];return
        parts[index]=data
        if len(parts)==total:
            frame=b''.join(parts[i] for i in range(total));del self.frames[key]
            self.completed[key]=now
            if len(frame)==size and frame.startswith(b'\xff\xd8') and frame.endswith(b'\xff\xd9'): return frame

class UDPCamera:
    def __init__(self, hint=''):
        self.hint=hint;self.ip=None;self.last=0;self.error='Waiting for perception node';self.queue=Queue(maxsize=1);self.stop=threading.Event();self.lock=threading.Lock();self.latest=None;self.sequence=0;self.times=deque(maxlen=120)
    def status(self):
        with self.lock: return self.ip,self.error
    def preview(self):
        with self.lock:
            now=time.monotonic()
            times=[t for t in self.times if now-t<=2]
            fps=round((len(times)-1)/(times[-1]-times[0]),1) if len(times)>1 and times[-1]>times[0] and now-times[-1]<2 else 0
            return self.latest,self.sequence,fps
    def command(self, command):
        with self.lock: ip=self.ip;last=self.last
        if not ip or time.monotonic()-last>=2: raise ValueError('No live UDP camera')
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s: s.sendto(command.encode('ascii'),(ip,5006))
    def run(self):
        while not self.stop.is_set():
            try: self._listen()
            except OSError as e:
                with self.lock: self.error=f'UDP camera socket: {e}';self.last=0
                self.stop.wait(2)
    def _listen(self):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as stream, socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as discovery:
            stream.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,2*1024*1024)
            discovery.setsockopt(socket.SOL_SOCKET,socket.SO_BROADCAST,1)
            stream.bind(('',5005));discovery.bind(('',5007))
            asm=Assembler();probe=0
            with self.lock: self.error='Waiting for perception node (UDP 5005/5007)'
            while not self.stop.is_set():
                now=time.monotonic()
                with self.lock: ip=self.ip;last=self.last
                stale=not last or now-last>=2
                if stale and now-probe>=2:
                    probe=now
                    # The firmware accepts unsolicited HI, useful after a laptop IP change.
                    for dest in set(filter(None,[ip,self.hint,'255.255.255.255'])):
                        try: discovery.sendto(b'HI',(dest,5007))
                        except OSError: pass
                for s in select.select([stream,discovery],[],[],.15)[0]:
                    data,addr=s.recvfrom(2048);peer=addr[0];now=time.monotonic()
                    with self.lock: ip=self.ip;last=self.last
                    stale=not last or now-last>=2
                    if s is discovery:
                        if data.strip()==b'HELLO' and (not ip or ip==peer or stale):
                            with self.lock: self.ip=peer
                            discovery.sendto(b'HI',(peer,5007))
                        continue
                    if ip and peer!=ip and not stale: continue
                    if self.hint and not ip and peer!=self.hint: continue
                    frame=asm.push(data,peer,now)
                    if frame is not None:
                        with self.lock:
                            self.ip=peer;self.last=now;self.error='';self.latest=(now,frame);self.sequence+=1;self.times.append(now)
                        # Drop an old frame rather than building up inference latency.
                        try: self.queue.put_nowait((now,frame))
                        except Full:
                            try: self.queue.get_nowait()
                            except Empty: pass
                            self.queue.put_nowait((now,frame))
                with self.lock:
                    if self.last and time.monotonic()-self.last>=2: self.error='Camera stream stalled; rediscovering'
