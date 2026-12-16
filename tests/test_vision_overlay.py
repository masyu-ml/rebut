# Use synthetic frames and a fake detector to test overlays without a GPU.
import sys,unittest,threading,time,tempfile,types
from pathlib import Path
from unittest.mock import patch
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'hub'))
from label_ai import LabelAI
from vision_overlay import encode_preview
class Vision(unittest.TestCase):
    def test_frame_annotations(self):
        frame=np.zeros((240,320,3),np.uint8)
        markers=[dict(id=4,station='D4',corners=[[160,100],[210,100],[210,150],[160,150]],eligible_area=True)]
        boxes=[dict(label='URGENT',score=.94,xyxy=[20,40,100,100]),dict(label='FRAGILE',score=.87,xyxy=[20,150,100,210])]
        img=cv2.imdecode(np.frombuffer(encode_preview(frame,markers,boxes),np.uint8),1)
        self.assertGreater(int(img[40,50,2]),100)
        self.assertGreater(int(img[150,50,1]),80)
        self.assertGreater(int(img[100,185,0]),100)
        self.assertEqual(frame.sum(),0)
    def test_detection_worker(self):
        class Fake:
            names={0:'Fragile',1:'Priority Handling'}
            classes=[1]
            def __init__(self,path):pass
            def predict(self,**kw):
                c=self.classes; return [types.SimpleNamespace(names=self.names,boxes=types.SimpleNamespace(cls=np.array(c),conf=np.array([.93]*len(c)),xyxy=np.array([[10,25,100,100]]*len(c))))]
        a=LabelAI()
        def wait(fn):
            end=time.monotonic()+3
            while time.monotonic()<end:
                if fn():return
                time.sleep(.01)
            self.fail('Vision worker did not respond')
        with patch.dict(sys.modules,{'ultralytics':types.SimpleNamespace(YOLO=Fake)}):
            threading.Thread(target=a.run,daemon=True).start()
            with tempfile.NamedTemporaryFile(suffix='.pt',delete=False) as f:path=f.name
            a.submit(path,'fake.pt');wait(lambda:a.snapshot()['ready'])
            frame=np.zeros((120,160,3),np.uint8)
            for i in range(3):
                a.offer(frame,time.monotonic());time.sleep(.15)
            wait(lambda:a.snapshot()['label']=='URGENT');self.assertTrue(a.annotated_preview());self.assertEqual(a.snapshot()['boxes'][0]['label'],'URGENT')
            Fake.classes=[0,1];a.offer(frame,time.monotonic());wait(lambda:a.snapshot()['ambiguous']);self.assertIsNone(a.snapshot()['label'])
            Fake.classes=[0]
            for i in range(3):a.offer(frame,time.monotonic());time.sleep(.15)
            wait(lambda:a.snapshot()['label']=='FRAGILE');a.invalidate(force=True);self.assertIsNone(a.snapshot()['label']);self.assertIsNone(a.annotated_preview())
