# Synthetic JPEG chunks exercise reordering, duplicates and packet loss.
import sys, pathlib, unittest, struct
sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/'hub'))
from udp_camera import Assembler, CHUNK

def packets(frame,fid=1):
    total=(len(frame)+CHUNK-1)//CHUNK
    return [struct.pack('<IIII',fid,len(frame),i,total)+frame[i*CHUNK:(i+1)*CHUNK] for i in range(total)]
class CameraPackets(unittest.TestCase):
    def setUp(self): self.frame=b'\xff\xd8'+b'x'*4500+b'\xff\xd9';self.p=packets(self.frame);self.a=Assembler()
    def test_out_of_order_duplicate(self):
        for p in [self.p[2],self.p[2],self.p[0],self.p[3]]: self.assertIsNone(self.a.push(p,'a',1))
        self.assertEqual(self.a.push(self.p[1],'a',1),self.frame)
        for p in self.p: self.assertIsNone(self.a.push(p,'a',1.1))
    def test_missing_expired(self):
        self.a.push(self.p[0],'a',1)
        for p in self.p[1:]: self.assertIsNone(self.a.push(p,'a',2))
    def test_malformed(self):
        self.assertIsNone(self.a.push(self.p[0][:-1],'a',1))
        self.assertIsNone(self.a.push(struct.pack('<IIII',1,9999999,0,1)+b'x','a',1))
    def test_sources_not_mixed(self):
        self.a.push(self.p[0],'a',1)
        for p in self.p[1:]: self.assertIsNone(self.a.push(p,'b',1))
if __name__=='__main__': unittest.main()
