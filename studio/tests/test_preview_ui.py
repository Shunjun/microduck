"""Regression tests for the in-memory UI fixture; no listening socket or hardware."""
import importlib.util
import math
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('preview_ui', Path(__file__).parents[1]/'scripts/preview-ui.py')
preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preview)

class PreviewTests(unittest.TestCase):
    def test_mirrored_limits_use_original_reference_before_centering(self):
        d = preview.Device()
        d.reset()
        d.debug({'op':'enter'})
        d.debug({'op':'reference_prepare'})
        d.debug({'op':'reference_capture'})
        reference = d.state['reference_ticks'][1]
        base_angle = preview.HOME[1]*180/math.pi
        lo = round(reference+(-22-base_angle)*4096/360)
        hi = round(reference+(22-base_angle)*4096/360)
        d.debug({'op':'joint_calibration','id':21,'direction':1,'min_ticks':lo,'max_ticks':hi,'mirror':True})
        right = d.state['settings'][11]
        self.assertAlmostEqual((right['min_ticks']-right['zero_ticks'])*360/4096, -22, delta=.1)
        self.assertAlmostEqual((right['max_ticks']-right['zero_ticks'])*360/4096, 22, delta=.1)

    def test_xl330_reference_remains_available_when_reopening_debug(self):
        d = preview.Device()
        d.reset('xl330')
        d.debug({'op':'enter'})
        reference = list(d.state['reference_ticks'])
        d.debug({'op':'exit'})
        d.debug({'op':'enter'})
        d.debug({'op':'reference_prepare'})
        self.assertEqual(d.state['reference_ticks'], reference)

if __name__ == '__main__':
    unittest.main()
