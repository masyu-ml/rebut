# Class aliases and confidence validation do not require model weights.
import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'hub'))
from label_ai import LabelAI
class Labels(unittest.TestCase):
    def test_names(self):
        self.assertEqual(LabelAI.class_label('Fragile'),'FRAGILE')
        self.assertEqual(LabelAI.class_label('Priority Handling'),'URGENT')
        self.assertEqual(LabelAI.class_label('URGENT'),'URGENT')
        self.assertIsNone(LabelAI.class_label('person'))
    def test_confidence(self):
        a=LabelAI();a.set_conf(.7);self.assertEqual(a.snapshot()['confidence'],.7)
        with self.assertRaises(ValueError):a.set_conf(1.1)
