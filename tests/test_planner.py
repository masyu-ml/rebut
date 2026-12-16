# Exercise all station pairs and check relative turns against the fixed map.
import sys,json,unittest,itertools
from pathlib import Path
root=Path(__file__).resolve().parents[1];sys.path.insert(0,str(root/'hub'))
from planner import plan
cfg=json.loads((root/'hub/config.json').read_text())
class Routes(unittest.TestCase):
    def test_every_pair(self):
        for a,b in itertools.permutations(cfg['marker_ids'],2):
            r=plan(cfg,a,b)
            self.assertEqual(r['path'][0],a);self.assertEqual(r['path'][-1],b)
            self.assertEqual(len(r['steps']),len(r['path'])-2)
            self.assertTrue(all(c in 'LRS' for c in r['sequence']))
            self.assertEqual(r['marker'],cfg['marker_ids'][b])
            for x,y in zip(r['path'],r['path'][1:]):self.assertTrue([x,y] in cfg['edges'] or [y,x] in cfg['edges'])
    def test_d1_to_d3(self):self.assertEqual(plan(cfg,'D1','D3')['sequence'],'SS')
    def test_d1_to_d2(self):self.assertEqual(plan(cfg,'D1','D2')['sequence'],'LSL')
    def test_d2_to_d1(self):self.assertEqual(plan(cfg,'D2','D1')['sequence'],'RSR')
    def test_marker_four(self):self.assertEqual(plan(cfg,'D1','D4')['marker'],4)
    def test_same_station(self):
        with self.assertRaises(ValueError):plan(cfg,'D1','D1')
if __name__=='__main__':unittest.main()
