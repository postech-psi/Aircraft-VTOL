"""원본 측정에서 실행/PWM 요약, 1 us 선형 보간표와 Matplotlib 그림을 만듭니다.

모터·조건·실측/모의를 분리하고 PWM별 반복 측정을 집계합니다. 원본은 수정하지 않습니다.
python support/analyze_mapping.py --results-dir data/results 로 실행합니다.
parametr.csv의 보간값은 추가 실측값이 아니며 펌웨어에 자동 적용하지 않습니다.
"""

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import fmean, stdev
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
RUN_COLUMNS = ["run_id", "motor_id", "condition_id", "repeat_id", "pwm_us", "n",
    "mean_thrust_n", "std_thrust_n", "min_thrust_n", "max_thrust_n",
    "status", "simulated", "eligible_for_mapping", "exclusion_reason", "source_csv"]
GROUP_COLUMNS = ["motor_id", "condition_id", "simulated"]
MAP_COLUMNS = GROUP_COLUMNS + ["pwm_us", "n_runs", "n_samples_total", "mean_thrust_n",
    "between_run_sd_n"]
PARAM_COLUMNS = GROUP_COLUMNS + ["pwm_us", "thrust_n", "point_type",
    "pwm_left_us", "pwm_right_us"]


def identifier(value):
    """파일과 측정 조건을 구분할 짧은 영문/숫자 ID를 확인합니다."""
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}", value):
        raise ValueError("모터/조건 ID는 영문·숫자로 시작하는 1~64자이며 _, -, .을 쓸 수 있습니다.")
    return value


def next_repeat_id(directory, motor_id, condition_id, pwm):
    found = []
    for path in Path(directory).glob("*.summary.json"):
        try:
            item = json.loads(path.read_text(encoding="utf-8"))
            if (item.get("motor_id"), item.get("condition_id"), item.get("pwm_us")) == (motor_id, condition_id, pwm):
                number = item.get("repeat_id")
                if type(number) is int and number > 0:
                    found.append(number)
        except (OSError, ValueError, TypeError, AttributeError):
            continue
    return max(found, default=0) + 1


def _number(value):
    if isinstance(value, bool):
        raise ValueError("참/거짓은 측정 숫자가 아닙니다.")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("유한하지 않은 측정값")
    return number


def _sd(values):
    return stdev(values) if len(values) > 1 else None


def _read_run(path, include_simulated):
    row = dict.fromkeys(RUN_COLUMNS)
    row.update(run_id=path.name.removesuffix(".summary.json"), n=0, status="unreadable",
               eligible_for_mapping=0, exclusion_reason="", simulated=0)
    reasons, thrust = [], []
    try:
        meta = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(meta, dict):
            raise ValueError("JSON 최상위는 객체여야 합니다.")
        for key in ("motor_id", "condition_id", "repeat_id", "pwm_us", "status"):
            row[key] = meta.get(key)
        row["simulated"] = int(meta.get("simulated") is True)
        if type(meta.get("simulated")) is not bool:
            reasons.append("missing_simulation_flag")
        if row["simulated"] and not include_simulated:
            reasons.append("simulation_excluded")
        if row["status"] != "completed":
            reasons.append("not_completed")
        for key in ("motor_id", "condition_id"):
            try:
                identifier(row[key])
            except ValueError:
                reasons.append("missing_or_invalid_" + key)
        if type(row["repeat_id"]) is not int or row["repeat_id"] < 1:
            reasons.append("invalid_repeat_id")
        if type(row["pwm_us"]) is not int or not 800 <= row["pwm_us"] <= 2200:
            raise ValueError("PWM 정수 범위 오류")
        stop = meta.get("stop") or {}
        if not (stop.get("output_attempted") is True and stop.get("nan_ack") is True
                and stop.get("release_ack") is True):
            reasons.append("stop_ack_unconfirmed")
        expected_name = path.name.removesuffix(".summary.json") + ".csv"
        if meta.get("csv_file") != expected_name:
            raise ValueError("원본 CSV 파일 이름이 실행 ID와 다릅니다.")
        source = path.parent / expected_name
        if source.resolve().parent != path.parent.resolve():
            raise ValueError("원본 CSV가 결과 폴더 밖을 가리킵니다.")
        row["source_csv"] = expected_name
        with source.open(encoding="utf-8-sig", newline="") as stream:
            for sample in csv.DictReader(stream):
                if sample.get("record_type") != "sample":
                    continue
                if int(sample["sample_index"]) != len(thrust) + 1 or int(sample["pwm_us"]) != row["pwm_us"]:
                    raise ValueError("표본 번호/PWM 불일치")
                if _number(sample["elapsed_s"]) < 0:
                    raise ValueError("음수 표본 시간")
                thrust.append(_number(sample["thrust_n"]))
        row["n"] = len(thrust)
        if not thrust or len(thrust) != meta.get("requested_samples") or len(thrust) != meta.get("valid_samples"):
            reasons.append("sample_count_mismatch")
        if thrust:
            row.update(mean_thrust_n=fmean(thrust), std_thrust_n=_sd(thrust),
                       min_thrust_n=min(thrust), max_thrust_n=max(thrust))
    except (OSError, ValueError, TypeError, KeyError, AttributeError, csv.Error) as error:
        reasons.append("invalid_input: " + str(error))
    row["exclusion_reason"] = "; ".join(dict.fromkeys(reasons))
    row["eligible_for_mapping"] = int(not reasons)
    return row


def _atomic_csv(path, columns, rows):
    with tempfile.NamedTemporaryFile("w", encoding="utf-8-sig", newline="", dir=path.parent,
                                     prefix=".mapping-", suffix=".tmp", delete=False) as stream:
        temporary = Path(stream.name)
        try:
            writer = csv.DictWriter(stream, fieldnames=columns, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)
        except BaseException:
            stream.close()
            temporary.unlink(missing_ok=True)
            raise
    try:
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _key(row):
    return tuple(row[name] for name in GROUP_COLUMNS)


def linear_rows(mapping):
    """각 조건의 인접 실측 평균 사이만 선형 보간합니다. 양 끝점 포함, 외삽 없음."""
    groups = defaultdict(list)
    for row in mapping:
        groups[_key(row)].append(row)
    result = []
    for key, anchors in sorted(groups.items()):
        anchors.sort(key=lambda item: item["pwm_us"])
        if any(a["pwm_us"] >= b["pwm_us"] for a, b in zip(anchors, anchors[1:])):
            raise ValueError("동일 조건에 중복 PWM이 있습니다.")
        index = 0
        measured = {item["pwm_us"]: item for item in anchors}
        for pwm in range(anchors[0]["pwm_us"], anchors[-1]["pwm_us"] + 1):
            while index + 1 < len(anchors) and anchors[index + 1]["pwm_us"] <= pwm:
                index += 1
            left = anchors[index]
            right = left if pwm in measured else anchors[index + 1]
            weight = 0.0 if right is left else (pwm-left["pwm_us"])/(right["pwm_us"]-left["pwm_us"])
            result.append(dict(zip(GROUP_COLUMNS, key), pwm_us=pwm,
                thrust_n=left["mean_thrust_n"] + weight*(right["mean_thrust_n"]-left["mean_thrust_n"]),
                point_type="measured" if pwm in measured else "interpolated",
                pwm_left_us=left["pwm_us"], pwm_right_us=right["pwm_us"]))
    return result


def plot_mapping(mapping, parameters, path):
    """Matplotlib은 모터 정지 후 분석할 때만 불러옵니다. 서버에서도 PNG로 저장합니다."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    groups, interpolated = defaultdict(list), defaultdict(list)
    for row in mapping:
        groups[_key(row)].append(row)
    for row in parameters:
        interpolated[_key(row)].append(row)
    fig, axes = plt.subplots(max(1, len(groups)), 1, figsize=(9, max(4, 3.6*len(groups))), squeeze=False)
    if not groups:
        axes[0, 0].text(0.5, 0.5, "No eligible completed measurements", ha="center", va="center")
        axes[0, 0].set_axis_off()
    for ax, (key, rows) in zip(axes[:, 0], sorted(groups.items())):
        rows.sort(key=lambda item: item["pwm_us"])
        line = interpolated[key]
        ax.plot([item["pwm_us"] for item in line], [item["thrust_n"] for item in line],
                color="tab:blue", label="Piecewise linear interpolation (1 us grid)")
        ax.scatter([item["pwm_us"] for item in rows], [item["mean_thrust_n"] for item in rows],
                   color="tab:orange", zorder=3, label="Measured run means")
        repeated = [item for item in rows if item["between_run_sd_n"] is not None]
        if repeated:
            ax.errorbar([item["pwm_us"] for item in repeated], [item["mean_thrust_n"] for item in repeated],
                yerr=[item["between_run_sd_n"] for item in repeated], fmt="none", color="tab:orange",
                capsize=4, label="Between-run SD (not a confidence interval)")
        motor, condition, simulated = key
        suffix = " | SIMULATED" if simulated else ""
        ax.set(title=f"{motor} | {condition}{suffix}",
               xlabel="Commanded PWM (us)", ylabel="Thrust (N)")
        ax.grid(True, alpha=0.3)
        ax.legend(fontsize=8)
    fig.tight_layout()
    try:
        fig.savefig(path, dpi=180)
    finally:
        plt.close(fig)


def build_summaries(directory, include_simulated=False, plot=False):
    """완료 JSON을 기준으로 다시 계산하므로 재실행해도 행이 중복 추가되지 않습니다."""
    directory = Path(directory).resolve()
    if not directory.is_dir():
        raise ValueError("측정 결과 폴더가 없습니다: " + str(directory))
    runs = [_read_run(path, include_simulated) for path in sorted(directory.glob("*.summary.json"))]
    valid = [item for item in runs if item["eligible_for_mapping"]]
    repeats = Counter((*_key(item), item["pwm_us"], item["repeat_id"]) for item in valid)
    grouped = defaultdict(list)
    for row in valid:
        identity = (*_key(row), row["pwm_us"], row["repeat_id"])
        if repeats[identity] > 1:
            row.update(eligible_for_mapping=0, exclusion_reason="duplicate_repeat_id")
            continue
        key = (*_key(row), row["pwm_us"])
        grouped[key].append(row)
    mapping = []
    for key, rows in sorted(grouped.items()):
        means = [item["mean_thrust_n"] for item in rows]
        mapping.append(dict(zip(GROUP_COLUMNS, key[:-1]), pwm_us=key[-1], n_runs=len(rows),
            n_samples_total=sum(item["n"] for item in rows), mean_thrust_n=fmean(means),
            between_run_sd_n=_sd(means)))
    parameters = linear_rows(mapping)
    _atomic_csv(directory / "run_summary.csv", RUN_COLUMNS, runs)
    _atomic_csv(directory / "mapping_summary.csv", MAP_COLUMNS, mapping)
    _atomic_csv(directory / "parametr.csv", PARAM_COLUMNS, parameters)
    if plot:
        plot_mapping(mapping, parameters, directory / "mapping_graph.png")
    return {"runs": len(runs), "eligible_runs": sum(row["eligible_for_mapping"] for row in runs),
        "mapping_rows": len(mapping), "parameter_rows": len(parameters),
        "plot": str(directory / "mapping_graph.png") if plot else None}


def export_mapping_csv(path, plot=True):
    """mapping_summary.csv 한 파일만으로도 같은 보간표와 그림을 재현합니다."""
    path = Path(path).resolve()
    mapping = []
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        if not set(MAP_COLUMNS).issubset(reader.fieldnames or []):
            raise ValueError("mapping_summary.csv의 필수 열이 없습니다.")
        for original in reader:
            row = {name: original[name] for name in MAP_COLUMNS}
            for name in ("motor_id", "condition_id"):
                identifier(row[name])
            for name in MAP_COLUMNS:
                if name in ("motor_id", "condition_id"):
                    continue
                if row[name] == "" and name == "between_run_sd_n":
                    row[name] = None
                else:
                    row[name] = _number(row[name])
            for name in ("simulated", "pwm_us", "n_runs", "n_samples_total"):
                if row[name] != int(row[name]):
                    raise ValueError(name + "은 정수여야 합니다.")
                row[name] = int(row[name])
            if not (row["simulated"] in (0, 1)
                    and 800 <= row["pwm_us"] <= 2200 and row["n_runs"] >= 1
                    and row["n_samples_total"] >= row["n_runs"]):
                raise ValueError("매핑의 PWM/표본 수를 확인하세요.")
            for name in ("between_run_sd_n",):
                if row[name] is not None and row[name] < 0:
                    raise ValueError("표준편차는 음수가 될 수 없습니다.")
            mapping.append(row)
    parameters = linear_rows(mapping)
    _atomic_csv(path.parent / "parametr.csv", PARAM_COLUMNS, parameters)
    if plot:
        plot_mapping(mapping, parameters, path.parent / "mapping_graph.png")
    return {"mapping_rows": len(mapping), "parameter_rows": len(parameters),
            "plot": str(path.parent / "mapping_graph.png") if plot else None}


def main(argv=None):
    parser = argparse.ArgumentParser(description="PWM-추력 요약과 1 us 선형 보간표/PNG 생성")
    parser.add_argument("--results-dir", type=Path, default=ROOT / "data" / "results")
    parser.add_argument("--mapping-summary", type=Path, help="원본 대신 이 요약 CSV만 읽어 보간표/PNG 생성")
    parser.add_argument("--include-simulated", action="store_true")
    parser.add_argument("--no-plot", action="store_true", help="CSV만 갱신")
    args = parser.parse_args(argv)
    try:
        result = (export_mapping_csv(args.mapping_summary, not args.no_plot) if args.mapping_summary else
            build_summaries(args.results_dir, include_simulated=args.include_simulated, plot=not args.no_plot))
        print(json.dumps(result, ensure_ascii=False))
        if result.get("eligible_runs", 1) == 0:
            print("매핑에 사용할 완료 자료가 없습니다. run_summary.csv의 exclusion_reason을 확인하세요.", file=sys.stderr)
        return 0
    except (OSError, ValueError, ImportError, TypeError) as error:
        print(f"분석 실패: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
