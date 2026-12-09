"""전압 없이 PWM-추력 측정·실행 요약·조건 분리·1 us 보간을 확인합니다."""

import csv
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

from control.pixhawk import PixhawkController
from data.csv_logger import CSVLogger
from settings import load_config, simulation_config, validate
from support.analyze_mapping import build_summaries, export_mapping_csv, identifier, next_repeat_id
from support.simulation.fake_devices import FakeTransport
from support.test_system import configuration


class ControllerWithoutBatteryTests(unittest.TestCase):
    def test_output_and_stop_work_without_battery_messages_or_request_api(self):
        config = configuration()["pixhawk"]
        transport = FakeTransport(config)
        motor = PixhawkController(config, transport)
        self.addCleanup(motor.close)
        motor.connect()
        # An unrelated command ACK must not count as an actuator-test ACK.
        transport.queue.append(transport.message("COMMAND_ACK", command=511, result=4))
        motor.start(1500)
        motor.assert_healthy()
        stop = motor.stop()
        self.assertTrue(stop["output_attempted"] and stop["nan_ack"] and stop["release_ack"])
        self.assertNotIn("worker_error", stop)

    def test_unsolicited_battery_messages_are_ignored_even_if_invalid(self):
        config = configuration()["pixhawk"]
        transport = FakeTransport(config)
        transport.queue.append(transport.message("BATTERY_STATUS", id=0, voltages=[65535]*10))
        transport.queue.append(transport.message("SYS_STATUS", voltage_battery=0))
        motor = PixhawkController(config, transport)
        self.addCleanup(motor.close)
        motor.connect()
        motor.start(1500)
        for _ in range(3):
            transport.queue.append(transport.message("BATTERY_STATUS", id=255, voltages=[]))
            motor.assert_healthy()
            time.sleep(0.01)
        stop = motor.stop()
        self.assertTrue(stop["nan_ack"] and stop["release_ack"])
        self.assertNotIn("worker_error", stop)

    def test_old_battery_config_does_not_block_existing_jetson_config(self):
        config = simulation_config(load_config(Path(__file__).resolve().parents[1]/"config.yaml"))
        config["battery"] = {"id": 999, "max_age_s": 0}
        validate(config)


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.folder = Path(self.temporary.name)

    def run_file(self, pwm=1100, values=(1.,2.,3.),
                 motor="lift_1", condition="propA", repeat=1, status="completed", simulated=False):
        logger = CSVLogger(self.folder, {"pwm_us":pwm, "requested_samples":len(values),
            "motor_id":motor, "condition_id":condition, "repeat_id":repeat,
            "simulated":simulated})
        for index, force in enumerate(values, 1):
            logger.sample(index, index/10, pwm, force, 20000+index)
        logger.finish(status, None, {"output_attempted":True,"nan_ack":True,"release_ack":True})
        return logger

    def rows(self, filename):
        with (self.folder/filename).open(encoding="utf-8-sig", newline="") as handle:
            return list(csv.DictReader(handle))

    def test_raw_and_json_store_thrust_without_voltage_fields(self):
        logger = self.run_file()
        with logger.csv_path.open(encoding="utf-8-sig", newline="") as handle:
            reader = csv.DictReader(handle)
            self.assertEqual(reader.fieldnames, ["record_type", "sample_index", "elapsed_s", "pwm_us", "thrust_n", "raw_counts"])
            rows = list(reader)
        self.assertEqual(len(rows), 4)
        self.assertEqual(rows[-1]["record_type"], "mean")
        self.assertEqual(float(rows[-1]["thrust_n"]), 2.)
        summary = json.loads(logger.summary_path.read_text(encoding="utf-8"))
        self.assertEqual(summary["valid_samples"], 3)
        self.assertEqual(summary["mean_thrust_n"], 2.)
        self.assertFalse(any("voltage" in key or key == "battery_id" for key in summary))

    def test_run_summary_uses_samples_not_mean_row(self):
        logger = self.run_file()
        with logger.csv_path.open("a", encoding="utf-8", newline="") as handle:
            csv.writer(handle).writerow(["mean", "", "", 1100, 999, ""])
        report = build_summaries(self.folder)
        row, = self.rows("run_summary.csv")
        self.assertEqual(report["eligible_runs"], 1)
        self.assertEqual(row["n"], "3")
        self.assertEqual(float(row["mean_thrust_n"]), 2)
        self.assertEqual(float(row["std_thrust_n"]), 1)

    def test_three_run_means_and_between_run_sd(self):
        for repeat, mean in enumerate((2.,2.2,1.8), 1):
            self.run_file(values=(mean,)*3, repeat=repeat)
        build_summaries(self.folder)
        row, = self.rows("mapping_summary.csv")
        self.assertEqual(row["n_runs"], "3")
        self.assertEqual(row["n_samples_total"], "9")
        self.assertAlmostEqual(float(row["mean_thrust_n"]), 2)
        self.assertAlmostEqual(float(row["between_run_sd_n"]), .2)

    def test_linear_every_us_preserves_thrust_anchors(self):
        self.run_file(pwm=1100, values=(1.,)*3)
        self.run_file(pwm=1150, values=(3.,)*3)
        report = build_summaries(self.folder)
        rows = self.rows("parametr.csv")
        self.assertEqual(report["parameter_rows"], 51)
        self.assertEqual([int(row["pwm_us"]) for row in rows], list(range(1100,1151)))
        self.assertAlmostEqual(float(rows[25]["thrust_n"]), 2)
        self.assertEqual(rows[25]["point_type"], "interpolated")
        self.assertEqual(rows[0]["point_type"], "measured")
        self.assertEqual(rows[-1]["point_type"], "measured")
        self.assertEqual((rows[25]["pwm_left_us"],rows[25]["pwm_right_us"]), ("1100","1150"))

    def test_piecewise_segments_do_not_fit_a_global_line(self):
        for pwm, value in [(1100,1.),(1150,3.),(1200,9.)]:
            self.run_file(pwm=pwm,values=(value,)*3)
        build_summaries(self.folder)
        rows = self.rows("parametr.csv")
        self.assertEqual(len(rows),101)
        self.assertAlmostEqual(float(rows[25]["thrust_n"]),2)
        self.assertAlmostEqual(float(rows[75]["thrust_n"]),6)

    def test_full_50us_grid_exports_801_rows_not_801_measurements(self):
        for pwm in range(1100,1901,50):
            self.run_file(pwm=pwm)
        report = build_summaries(self.folder)
        rows = self.rows("parametr.csv")
        self.assertEqual(report["mapping_rows"],17)
        self.assertEqual(len(rows),801)
        self.assertEqual(sum(row["point_type"]=="measured" for row in rows),17)

    def test_one_anchor_produces_only_one_measured_row(self):
        self.run_file()
        build_summaries(self.folder)
        row, = self.rows("parametr.csv")
        self.assertEqual(row["pwm_us"],"1100")
        self.assertEqual(row["point_type"],"measured")

    def test_motor_condition_and_simulation_groups_stay_separate(self):
        self.run_file()
        self.run_file(motor="pusher_1")
        self.run_file(condition="propB")
        self.run_file(simulated=True)
        report = build_summaries(self.folder, include_simulated=True)
        self.assertEqual(report["mapping_rows"], 4)
        self.assertEqual(report["parameter_rows"], 4)

    def test_failed_and_simulated_runs_are_excluded_but_no_voltage_is_required(self):
        self.run_file(status="failed")
        self.run_file(repeat=2, simulated=True)
        self.run_file(repeat=3)
        report = build_summaries(self.folder)
        self.assertEqual(report["eligible_runs"], 1)
        self.assertEqual(report["parameter_rows"], 1)
        reasons = " ".join(row["exclusion_reason"] for row in self.rows("run_summary.csv"))
        self.assertIn("not_completed", reasons)
        self.assertIn("simulation_excluded", reasons)

    def test_simulation_can_be_selected_explicitly_and_is_marked(self):
        self.run_file(simulated=True)
        report = build_summaries(self.folder,include_simulated=True)
        self.assertEqual(report["eligible_runs"],1)
        self.assertEqual(self.rows("parametr.csv")[0]["simulated"],"1")

    def test_legacy_voltage_columns_are_ignored_and_repeats_merge_without_rewriting_originals(self):
        originals = {}
        for repeat, voltage in enumerate((24.2, 23.2), 1):
            logger = self.run_file(repeat=repeat, values=(2.*repeat,)*3)
            with logger.csv_path.open(encoding="utf-8-sig", newline="") as handle:
                reader = csv.DictReader(handle)
                columns, rows = reader.fieldnames, list(reader)
            with logger.csv_path.open("w", encoding="utf-8-sig", newline="") as handle:
                writer = csv.DictWriter(handle, fieldnames=columns+["voltage", "voltage_age_s"])
                writer.writeheader()
                writer.writerows(dict(row, voltage=voltage, voltage_age_s=999) for row in rows)
            meta = json.loads(logger.summary_path.read_text(encoding="utf-8"))
            meta.update(battery_id=repeat, voltage_max_age_s=2, mean_voltage_v=voltage)
            logger.summary_path.write_text(json.dumps(meta), encoding="utf-8")
            originals.update({p: p.read_bytes() for p in (logger.csv_path, logger.summary_path)})
        report = build_summaries(self.folder)
        self.assertEqual(report["eligible_runs"], 2)
        row, = self.rows("mapping_summary.csv")
        self.assertEqual(row["n_runs"], "2")
        self.assertEqual(float(row["mean_thrust_n"]), 3.)
        for filename in ("run_summary.csv", "mapping_summary.csv", "parametr.csv"):
            self.assertFalse(any("volt" in key or "battery" in key for key in self.rows(filename)[0]))
        self.assertTrue(all(path.read_bytes() == data for path, data in originals.items()))

    def test_session_folder_scope_is_not_recursive(self):
        self.run_file()
        parent = self.folder
        self.folder = parent/"another_session"
        self.folder.mkdir()
        self.run_file(pwm=1150)
        self.folder = parent
        self.assertEqual(build_summaries(parent)["eligible_runs"], 1)

    def test_partial_sample_count_and_nonfinite_raw_are_excluded(self):
        logger = self.run_file()
        meta = json.loads(logger.summary_path.read_text(encoding="utf-8"))
        meta["requested_samples"] = 4
        logger.summary_path.write_text(json.dumps(meta),encoding="utf-8")
        self.assertEqual(build_summaries(self.folder)["eligible_runs"],0)
        meta["requested_samples"] = 3
        logger.summary_path.write_text(json.dumps(meta),encoding="utf-8")
        contents = logger.csv_path.read_text(encoding="utf-8-sig").replace("1.000000000","nan",1)
        logger.csv_path.write_text(contents,encoding="utf-8-sig")
        self.assertEqual(build_summaries(self.folder)["eligible_runs"],0)

    def test_duplicate_repeat_ids_are_not_counted_as_repeated_trials(self):
        self.run_file()
        self.run_file()
        report = build_summaries(self.folder)
        self.assertEqual(report["eligible_runs"],0)
        self.assertTrue(all(row["exclusion_reason"]=="duplicate_repeat_id" for row in self.rows("run_summary.csv")))

    def test_rebuild_is_idempotent_and_next_repeat_is_automatic(self):
        self.run_file(repeat=1)
        self.run_file(repeat=2,status="failed")
        self.assertEqual(next_repeat_id(self.folder,"lift_1","propA",1100),3)
        build_summaries(self.folder)
        first = (self.folder/"parametr.csv").read_bytes()
        build_summaries(self.folder)
        self.assertEqual((self.folder/"parametr.csv").read_bytes(),first)
        self.assertEqual(len(self.rows("run_summary.csv")),2)

    def test_metadata_cannot_redirect_raw_file_outside_results(self):
        logger = self.run_file()
        meta = json.loads(logger.summary_path.read_text(encoding="utf-8"))
        meta["csv_file"] = "../outside.csv"
        logger.summary_path.write_text(json.dumps(meta),encoding="utf-8")
        self.assertEqual(build_summaries(self.folder)["eligible_runs"],0)

    def test_invalid_identifiers_do_not_export(self):
        for name in ("", "../lift", "x\ny", "lift/1"):
            with self.subTest(name=name),self.assertRaises(ValueError):
                identifier(name)

    def test_empty_rebuild_clears_previous_exports(self):
        logger = self.run_file()
        build_summaries(self.folder)
        logger.summary_path.unlink()
        build_summaries(self.folder)
        self.assertEqual(self.rows("parametr.csv"),[])

    def test_summary_csv_alone_reproduces_the_same_linear_parameters(self):
        self.run_file(pwm=1100)
        self.run_file(pwm=1150,values=(3.,4.,5.))
        build_summaries(self.folder)
        before = (self.folder/"parametr.csv").read_bytes()
        summary_before = (self.folder/"mapping_summary.csv").read_bytes()
        for path in self.folder.glob("*.summary.json"):
            path.unlink()
        export_mapping_csv(self.folder/"mapping_summary.csv",plot=False)
        self.assertEqual(before,(self.folder/"parametr.csv").read_bytes())
        self.assertEqual(summary_before,(self.folder/"mapping_summary.csv").read_bytes())

    def test_summary_csv_rejects_missing_columns_and_duplicate_anchors(self):
        path = self.folder/"mapping_summary.csv"
        path.write_text("pwm_us,thrust_n\n1100,2\n",encoding="utf-8")
        with self.assertRaises(ValueError):
            export_mapping_csv(path,plot=False)
        self.run_file()
        build_summaries(self.folder)
        rows = self.rows("mapping_summary.csv")
        with path.open("a",encoding="utf-8",newline="") as handle:
            csv.DictWriter(handle,fieldnames=list(rows[0])).writerow(rows[0])
        with self.assertRaisesRegex(ValueError,"중복"):
            export_mapping_csv(path,plot=False)

    def test_matplotlib_uses_exactly_the_parameter_grid_and_measured_error_bars(self):
        from support.analyze_mapping import plot_mapping
        from unittest.mock import MagicMock
        mapping = [{"motor_id":"lift_1","condition_id":"propA","simulated":0,"pwm_us":1100,
                    "mean_thrust_n":1.,"between_run_sd_n":.1}]
        parameters = [dict(mapping[0],thrust_n=1.)]
        matplotlib, pyplot = MagicMock(), MagicMock()
        matplotlib.pyplot = pyplot
        fig, ax = MagicMock(), MagicMock()
        axes = MagicMock()
        axes.__getitem__.return_value = [ax]
        pyplot.subplots.return_value = fig, axes
        with patch.dict("sys.modules",{"matplotlib":matplotlib,"matplotlib.pyplot":pyplot}):
            plot_mapping(mapping,parameters,self.folder/"plot.png")
        self.assertEqual(ax.plot.call_args.args[0],[1100])
        self.assertEqual(ax.plot.call_args.args[1],[1.])
        self.assertEqual(ax.errorbar.call_args.kwargs["yerr"],[.1])
        fig.savefig.assert_called_once()


if __name__ == "__main__":
    unittest.main()
