"""Target flicker scheduling and detector-to-lock behavioral regression tests."""

import ast
from pathlib import Path
import sys
import types
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from utils.target_flicker_crop_schedule import TargetFlickerCropSchedule
import test_state_direct_target_lock as state_lock


class TargetFlickerCropScheduleTest(unittest.TestCase):
    def observation(self, schedule, now, detected, key="yellow_cup"):
        schedule.due(key, now)
        schedule.observe(detected, now)

    def test_boost_starts_on_third_dropout_not_on_empty_frames(self):
        s = TargetFlickerCropSchedule()
        for i in range(3):
            self.observation(s, 2.1 * i, True)
            self.observation(s, 2.1 * i + 0.2, False)
            self.assertEqual(s.boosted, i == 2)
            self.assertEqual(s.flicker_count, i + 1)
            self.observation(s, 2.1 * i + 0.3, False)
            self.assertEqual(s.flicker_count, i + 1)
        self.assertEqual(s.interval, 0.1)

    def test_never_seen_target_keeps_normal_search(self):
        s = TargetFlickerCropSchedule()
        for t in range(30):
            self.observation(s, t, False)
        self.assertEqual(s.flicker_count, 0)
        self.assertEqual(s.interval, 2.0)

    def test_long_loss_and_task_change_clear_boost_and_allow_immediate_search(self):
        for reset_by_task in (False, True):
            s = TargetFlickerCropSchedule()
            for i in range(3):
                self.observation(s, i, True)
                self.observation(s, i + 0.1, False)
            s.searched(2.1)
            self.assertTrue(s.due("new_task" if reset_by_task else "yellow_cup",
                                  2.2 if reset_by_task else 8.1))
            self.assertFalse(s.boosted)
            self.assertEqual(s.flicker_count, 0)
            self.assertEqual(s.interval, 2.0)

    def test_stable_tracking_clears_partial_count_but_keeps_active_boost(self):
        for losses in (2, 3):
            s = TargetFlickerCropSchedule()
            for i in range(losses):
                self.observation(s, i, True)
                self.observation(s, i + 0.1, False)
            for i in range(3, 11):
                self.observation(s, i, True)
            self.assertEqual(s.boosted, losses == 3)
            self.assertEqual(s.flicker_count, losses if losses == 3 else 0)

    def test_fast_interval_never_exceeds_normal_interval(self):
        s = TargetFlickerCropSchedule(normal_interval=0.2, fast_interval=0.5)
        self.assertEqual(s.fast_interval, 0.2)


class Tensor(list):
    def reshape(self, *shape):
        return self


class Model:
    def __init__(self, clock):
        self.clock = clock
        self.full_target = False
        self.crop_times = []

    def detect(self, image, labels):
        return ([[0.48, 0.44, 0.50, 0.47]], [0.75], [labels[0]]) if self.full_target else ([], [], [])

    def detect_center_band(self, image, labels, **kwargs):
        self.crop_times.append(self.clock.now)
        return [[0.48, 0.44, 0.50, 0.47]], [0.75], [labels[0]], 4

    detect_tiles = detect_center_band

    def merge_normalized_detections(self, boxes, scores, labels):
        return boxes, scores, labels


class DetectorFlickerIntegrationTest(unittest.TestCase):
    def test_both_launchers_pass_the_node_ros_parameter_names(self):
        root = SCRIPTS.parents[2]
        tree = ast.parse((SCRIPTS / "lste_wedetect_det_node.py").read_text())
        parameters = [n.args[0].value[1:] for n in ast.walk(tree)
                      if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
                      and n.func.attr == "get_param" and n.args
                      and isinstance(n.args[0], ast.Constant)
                      and isinstance(n.args[0].value, str)
                      and n.args[0].value.startswith("~wedetect_small_object_flicker_")]
        self.assertEqual(len(parameters), 3)
        for path in ("scripts/lifecycle/nodes/config/detector.sh",
                     "scripts/lifecycle/run_pipeline_tmux.sh"):
            launcher = (root / path).read_text()
            for parameter in parameters:
                self.assertIn("_" + parameter + ":=", launcher)

    def make_node(self, layout="center_band", enabled=True):
        clock = types.SimpleNamespace(now=0.0)
        source = SCRIPTS / "lste_wedetect_det_node.py"
        cls = next(n for n in ast.parse(source.read_text()).body
                   if isinstance(n, ast.ClassDef) and n.name == "WeDetectDetNode")
        infer = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "infer")
        namespace = {
            "time": types.SimpleNamespace(monotonic=lambda: clock.now),
            "cv2": types.SimpleNamespace(cvtColor=lambda image, code: image, COLOR_BGR2RGB=1),
            "torch": types.SimpleNamespace(tensor=lambda values, **kwargs: Tensor(values), float32=float),
        }
        exec(compile(ast.Module(body=[infer], type_ignores=[]), str(source), "exec"), namespace)
        node = types.SimpleNamespace(
            current_task=types.SimpleNamespace(task_id="yellow_cup"),
            model=Model(clock), tile_search_schedule=TargetFlickerCropSchedule(),
            small_object_tile_search_enabled=enabled, small_object_tile_layout=layout,
            small_object_tile_grid=2, small_object_tile_overlap=0.2,
            small_object_center_band_height_ratio=0.72, small_object_center_band_crops=4,
        )
        node.infer = types.MethodType(namespace["infer"], node)
        return node, clock

    def test_sparse_real_detections_accelerate_and_reach_existing_lock_gate(self):
        for layout in ("center_band", "uniform_grid"):
            node, clock = self.make_node(layout)
            state = state_lock.DirectTargetLockTest().make_node()
            locked_at = None
            for frame in range(36):
                clock.now = frame / 5.0
                result = node.infer(object(), "yellow cup", ["monitor"])
                detected = bool(result[3])
                sample = state_lock.ScoreSample(clock.now, 0.75 if detected else 0.0,
                                     0.75 if detected else 0.0, 0.0, 0.0, detected)
                state.lock_samples.append(sample)
                if state.handle_locked(sample) and locked_at is None:
                    locked_at = clock.now
            self.assertIsNotNone(locked_at)
            self.assertGreaterEqual(locked_at, 4.2)
            self.assertLess(locked_at, 5.0)
            self.assertEqual(node.model.crop_times[:3], [0.0, 2.0, 4.0])
            self.assertTrue(node.tile_search_schedule.boosted)
            self.assertTrue(all(b - a < 0.21 for a, b in
                                zip(node.model.crop_times[3:], node.model.crop_times[4:])))
            self.assertTrue(node._last_inference_metadata[
                "small_object_tile_search_flicker_boost_active"])

    def test_primary_hits_and_disabled_search_do_not_add_crop_work(self):
        for enabled in (False, True):
            node, clock = self.make_node(enabled=enabled)
            for frame in range(50):
                clock.now = frame / 5.0
                node.model.full_target = enabled or frame % 2 == 0
                node.infer(object(), "yellow cup", ["monitor"])
            self.assertEqual(node.model.crop_times, [])
            self.assertFalse(node.tile_search_schedule.boosted)

    def test_empty_frames_are_not_filled_with_cached_target_boxes(self):
        node, clock = self.make_node()
        self.assertTrue(node.infer(object(), "yellow cup", ["monitor"])[3])
        clock.now = 0.2
        self.assertFalse(node.infer(object(), "yellow cup", ["monitor"])[3])
        self.assertFalse(node._last_inference_metadata["small_object_tile_search_ran"])


if __name__ == "__main__":
    unittest.main()
