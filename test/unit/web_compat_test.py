import contextlib
import importlib.util
import os
import pathlib
import struct
import tempfile
import unittest


WEB_MODULE_PATH = (
    pathlib.Path(__file__).parents[2]
    / "src"
    / "shuttle_fleet"
    / "web"
    / "py-app.py"
)


@contextlib.contextmanager
def load_web_module(work_dir):
    os.environ["SHUTTLE_WORK_DIR"] = str(work_dir)
    spec = importlib.util.spec_from_file_location("shuttle_ros2_web_app", WEB_MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    try:
        yield module
    finally:
        logger = getattr(module, "logger", None)
        if logger is not None:
            for handler in list(logger.handlers):
                try:
                    handler.flush()
                    handler.close()
                finally:
                    logger.removeHandler(handler)


class WebCompatTest(unittest.TestCase):
    def test_webctl_binary_keeps_traverse_and_zero_pads_reserved_tail(self):
        with tempfile.TemporaryDirectory() as tmp:
            with load_web_module(tmp) as app:
                app.WebCtl["mode"] = 0
                app.WebCtl["traverse_start"] = 1

                payload = app.pack_webctl_binary()
                self.assertEqual(len(payload), 35)
                fields = struct.unpack("35B", payload)
                self.assertEqual(fields[1], 0)
                self.assertEqual(fields[26], 1)
                self.assertEqual(fields[27:35], (0,) * 8)
                self.assertFalse(hasattr(app, "get_task_recovery_status"))
                self.assertFalse(hasattr(app, "handle_task_recovery_post"))
                self.assertNotIn("task_recovery_action", app.WebCtl)

    def test_heatmap_accepts_both_six_and_seven_column_position_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            pos_csv = pathlib.Path(tmp) / "position_data.csv"

            # 6 列格式
            pos_csv.write_text(
                "xyz,distance_x,distance_y,state,junction,RSSI\n"
                "1/1/1,0,0,0,0,-60\n"
                "1/2/1,0,1440,2,0,-55\n",
                encoding="utf-8",
            )
            with load_web_module(tmp) as app:
                res6 = app.load_position_heatmap(layer=1)
                self.assertEqual(res6["status"], "success")
                self.assertEqual(len(res6["points"]), 2)

                # 7 列格式（含 pallet_id）
                pos_csv.write_text(
                    "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id\n"
                    "1/1/1,0,0,0,0,-60,\n"
                    "1/2/1,0,1440,2,0,-55,P001\n",
                    encoding="utf-8",
                )
                res7 = app.load_position_heatmap(layer=1)
                self.assertEqual(res7["status"], "success")
                self.assertEqual(len(res7["points"]), 2)
                self.assertEqual(res7["points"][1]["pallet_id"], "P001")

                # 8 列格式（含 pallet_id 与 location，且支持 state=1 预约态）
                pos_csv.write_text(
                    "xyz,distance_x,distance_y,state,junction,RSSI,pallet_id,location\n"
                    "1/1/1,0,0,0,0,-60,,1\n"
                    "1/2/1,0,1440,1,0,-58,PES_01,1\n"
                    "3/1/1,2080,0,0,0,-55,,0\n",
                    encoding="utf-8",
                )
                res8 = app.load_position_heatmap(layer=1)
                self.assertEqual(res8["status"], "success")
                self.assertEqual(len(res8["points"]), 3)
                self.assertEqual(res8["points"][1]["state"], 1)
                self.assertEqual(res8["points"][1]["pallet_id"], "PES_01")
                self.assertEqual(res8["points"][1]["location"], 1)
                self.assertEqual(res8["points"][2]["location"], 0)


if __name__ == "__main__":
    unittest.main()
