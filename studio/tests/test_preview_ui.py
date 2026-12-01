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

    def test_single_joint_modes_do_not_change_batch_context_or_other_joints(self):
        d = preview.Device()
        d.reset()
        d.debug({'op':'enter'})
        d.debug({'op':'mode','mode':'follow','p':12})
        d.debug({'op':'joint_mode','id':20,'mode':'hold','p':30})
        self.assertEqual(d.state['mode'], 'follow')
        self.assertEqual(len(d.state['joint_states']), 15)
        self.assertEqual(d.state['joint_states'][0]['mode'], 'hold')
        self.assertTrue(all(j['mode'] == 'follow' for j in d.state['joint_states'][1:]))
        self.assertEqual(d.state['readings'][0]['p'], 30)
        self.assertEqual(d.state['readings'][1]['p'], 12)
        d.debug({'op':'joint_mode','id':21,'mode':'off'})
        self.assertFalse(d.state['readings'][1]['torque'])
        self.assertTrue(d.state['readings'][0]['torque'])

    def test_two_limit_previews_change_only_their_own_targets_and_do_not_save(self):
        d = preview.Device()
        d.reset()
        d.debug({'op':'enter'})
        d.debug({'op':'mode','mode':'follow'})
        d.debug({'op':'move_to_limit','id':20,'ticks':1800,'min_ticks':1000,'max_ticks':3000})
        d.debug({'op':'move_to_limit','id':21,'ticks':2300,'min_ticks':1000,'max_ticks':3000})
        self.assertEqual(d.state['readings'][0]['ticks'], 1800)
        self.assertEqual(d.state['readings'][1]['ticks'], 2300)
        self.assertEqual(d.state['joint_states'][0]['mode'], 'hold')
        self.assertEqual(d.state['joint_states'][1]['mode'], 'hold')
        self.assertTrue(all(j['mode'] == 'follow' for j in d.state['joint_states'][2:]))
        self.assertFalse(any(d.state['joint_calibrated']))
        self.assertIsNone(d.state['settings'][0]['min_ticks'])

    def test_other_moving_joint_does_not_block_preview(self):
        d = preview.Device()
        d.reset()
        d.debug({'op':'enter'})
        d.debug({'op':'mode','mode':'follow'})
        d.state['joint_states'][1].update(mode='moving', target_ticks=2400)
        d.debug({'op':'move_to_limit','id':20,'ticks':1800,'min_ticks':1000,'max_ticks':3000})
        self.assertTrue(d.state['moving'])
        self.assertEqual(d.state['joint_states'][1]['target_ticks'], 2400)
        with self.assertRaises(ValueError):
            d.debug({'op':'move_to_limit','id':21,'ticks':2300,'min_ticks':1000,'max_ticks':3000})
        d.debug({'op':'joint_mode','id':21,'mode':'off'})
        self.assertFalse(d.state['moving'])
        self.assertIsNone(d.state['joint_states'][1]['target_ticks'])

    def test_individual_mode_preserves_gain_and_batch_gain_preserves_moving_targets(self):
        d = preview.Device()
        d.reset()
        d.debug({'op':'enter'})
        d.debug({'op':'joint_mode','id':20,'mode':'follow','p':37})
        d.debug({'op':'joint_mode','id':20,'mode':'hold'})
        self.assertEqual(d.state['readings'][0]['p'], 37)
        d.state['joint_states'][1].update(mode='moving', target_ticks=2400)
        d.debug({'op':'gain','id':None,'p':28})
        self.assertEqual(d.state['p'], 28)
        self.assertTrue(all(r['p'] == 28 for r in d.state['readings']))
        self.assertEqual(d.state['joint_states'][0]['mode'], 'hold')
        self.assertEqual(d.state['joint_states'][1]['mode'], 'moving')
        self.assertEqual(d.state['joint_states'][1]['target_ticks'], 2400)
        self.assertTrue(d.state['moving'])

if __name__ == '__main__':
    unittest.main()
