"""Optional, explicitly operator-loaded local YOLO detector. ArUco stays independent."""
import threading,time
from queue import Queue,Empty,Full
from pathlib import Path
from vision_overlay import encode_preview
class LabelAI:
    def __init__(self):
        self.lock=threading.Lock();self.jobs=Queue(maxsize=1);self.frames=Queue(maxsize=1)
        self.conf=.45;self.ready=False;self.loading=False;self.error='No model selected';self.name=None;self.label=None;self.score=None;self.seen=0;self.boxes=[];self.preview=None;self.epoch=0;self.ambiguous=False;self.candidate=None
    # Only the worker loads weights; the HTTP thread queues the request.
    def submit(self,path,name):
        with self.lock:
            if self.loading:raise ValueError('Model loading already in progress')
            self.loading=True;self.ready=False;self.label=None;self.error='Loading model';self.name=name;self.epoch+=1;self.preview=None;self.boxes=[];self.ambiguous=False;self.candidate=None;self.seen=0
        self.jobs.put_nowait((path,name))
    def set_conf(self,v):
        if type(v) not in (float,int) or not .05<=v<=.95:raise ValueError('Confidence must be 0.05–0.95')
        with self.lock:self.conf=float(v);self.label=None;self.epoch+=1;self.preview=None;self.boxes=[];self.ambiguous=False;self.candidate=None;self.seen=0
    def offer(self,frame,stamp,markers=()):
        with self.lock:
            if not self.ready or self.loading:return
            epoch=self.epoch
        try:self.frames.put_nowait((frame.copy(),stamp,markers,epoch))
        except Full:
            # Retain the newest frame rather than accumulating camera latency.
            try:self.frames.get_nowait()
            except Empty:pass
            try:self.frames.put_nowait((frame.copy(),stamp,markers,epoch))
            except Full:pass
    def snapshot(self):
        with self.lock:
            valid=self.ready and time.monotonic()-self.seen<2
            return {'ready':self.ready,'loading':self.loading,'message':self.error,'name':self.name,'confidence':self.conf,'label':self.label if valid else None,'score':self.score if valid else None,'candidate':self.candidate if valid else None,'ambiguous':self.ambiguous if valid else False,'boxes':self.boxes if valid else [],'fresh':bool(valid)}
    def annotated_preview(self):
        with self.lock:
            return self.preview if self.ready and self.preview and time.monotonic()-self.seen<2 else None
    # Epoch changes invalidate results from inference already in flight.
    def invalidate(self,force=False):
        with self.lock:
            if force or self.seen or self.preview:
                self.epoch+=1;self.seen=0;self.label=None;self.preview=None;self.boxes=[];self.candidate=None;self.ambiguous=False
    @staticmethod
    # Normalize trained class names to the two labels used by the firmware.
    def class_label(name):
        name=''.join(c for c in str(name).lower() if c.isalnum())
        if 'fragile' in name:return 'FRAGILE'
        if 'priority' in name or 'urgent' in name:return 'URGENT'
        return None
    def run(self):
        model=None;last=None;count=0;last_stamp=0;last_epoch=-1
        while True:
            try:path,name=self.jobs.get_nowait()
            except Empty:pass
            else:
                model=None;last=None;count=0
                try:
                    from ultralytics import YOLO
                    candidate=YOLO(str(path))
                    names=candidate.names.values() if isinstance(candidate.names,dict) else candidate.names
                    if not {'FRAGILE','URGENT'}<=set(self.class_label(n) for n in names):raise ValueError('Model must have Fragile and Priority/Urgent class names')
                    model=candidate
                    with self.lock:self.ready=True;self.loading=False;self.error='Model loaded';self.name=name;self.label=None
                except Exception as e:
                    with self.lock:self.ready=False;self.loading=False;self.error='Model load failed: '+str(e);self.label=None
                finally:
                    try:Path(path).unlink()
                    except OSError:pass
                while True:
                    try:self.frames.get_nowait()
                    except Empty:break
            try:frame,stamp,markers,epoch=self.frames.get(timeout=.15)
            except Empty:continue
            if model is None or time.monotonic()-stamp>1:continue
            try:
                with self.lock:
                    if epoch!=self.epoch or not self.ready:continue
                    conf=self.conf
                result=model.predict(source=frame,conf=conf,imgsz=640,verbose=False)[0]
                found={};boxes=[]
                if result.boxes is not None:
                    for i,c,xy in zip(result.boxes.cls.tolist(),result.boxes.conf.tolist(),result.boxes.xyxy.tolist()):
                        kind=self.class_label(result.names[int(i)])
                        if kind:
                            found[kind]=max(c,found.get(kind,0));boxes.append({"label":kind,"score":float(c),"xyxy":[float(v) for v in xy]})
                # Never auto-select ambiguous simultaneous labels.
                label=next(iter(found)) if len(found)==1 else None
                if epoch!=last_epoch or stamp-last_stamp>2:count=0;last=None
                count=count+1 if label is not None and label==last else int(label is not None);last=label;last_epoch=epoch;last_stamp=stamp
                annotated=encode_preview(frame,markers,boxes)
                with self.lock:
                    if epoch!=self.epoch or time.monotonic()-stamp>=2:continue
                    self.seen=stamp;self.label=label if count>=3 else None;self.score=found.get(label) if count>=3 else None;self.boxes=boxes;self.candidate=label;self.ambiguous=len(found)>1;self.preview=(annotated,stamp) if annotated else None
                    self.error='Model loaded' if len(found)<2 else 'Both labels detected — show only one label'
            except Exception as e:
                with self.lock:self.ready=False;self.error='Inference failed: '+str(e);self.label=None
                model=None
            time.sleep(.08)
