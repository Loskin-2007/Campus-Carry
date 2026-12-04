"""从近、中、远三个定距 v1 JSONL 计算候选起停阈值。"""
import argparse
import json
import statistics
from pathlib import Path


def read_heights(path):
    values = []
    total = 0
    last_id = -1
    with path.open(encoding="utf-8-sig") as src:
        for line in src:
            if not line.strip():
                continue
            total += 1
            try:
                p = json.loads(line)
            except (ValueError, RecursionError):
                continue
            if not isinstance(p, dict) or type(p.get("version")) is not int or p["version"] != 1:
                continue
            i = p.get("frame_id")
            if type(i) is not int or i <= last_id:
                continue
            last_id = i
            t = p.get("target")
            if not isinstance(t, dict) or t.get("target_valid") is not True:
                continue
            if type(t.get("target_id")) is not int or t["target_id"] != 0:
                continue
            h = t.get("h_ratio")
            if type(h) in (int, float) and 0 < h <= 1:
                values.append(h)
    return values, total


def thresholds(near, mid, far):
    # 使用包含端点的线性插值 P10、P90 描述每段内的波动。
    if min(map(len, (near, mid, far))) < 2:
        raise ValueError("每组至少需要两个有效的不同帧才能估计波动，请补录定距片段。")
    resume, stop = statistics.median(far), statistics.median(near)
    f90 = statistics.quantiles(far, n=10, method="inclusive")[-1]
    n10 = statistics.quantiles(near, n=10, method="inclusive")[0]
    if f90 >= n10 or not resume < stop:
        raise ValueError("远、近组的次序或波动区间无法区分，请核对距离、镜头和标签后重录。")
    # 要求中段在静止进入及移动进入时均不越界，单独报告异常帧。
    outside = sum(h < resume or h >= stop for h in mid)
    if outside:
        raise ValueError(f"中段有 {outside}/{len(mid)} 帧越过候选起停边界，请检查波动后复测。")
    return resume, stop


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg, label in (("near", "2.0 米"), ("mid", "2.25 米"), ("far", "2.5 米")):
        parser.add_argument("--" + arg, required=True, type=Path, help=label + " 的单次录制")
    args = parser.parse_args()
    try:
        groups = []
        for label, path in (("2.0 m", args.near), ("2.25 m", args.mid), ("2.5 m", args.far)):
            values, total = read_heights(path)
            groups.append(values)
            desc = f"{label}  有效 {len(values)}/{total} 帧"
            if values:
                desc += f"  中位数 {statistics.median(values):.6f}"
            if len(values) >= 2:
                q = statistics.quantiles(values, n=10, method="inclusive")
                desc += f"  P10–P90 [{q[0]:.6f}, {q[-1]:.6f}]"
            print(desc)
        resume, stop = thresholds(*groups)
    except (ValueError, OSError) as exc:
        parser.exit(1, f"未给出可采用的阈值。{exc}\n")
    print("候选回放参数（装车后复核）")
    print(f"--resume-h {resume} --stop-h {stop}")


if __name__ == "__main__":
    main()
