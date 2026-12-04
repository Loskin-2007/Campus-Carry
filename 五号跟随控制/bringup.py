"""五号的首次接车工具。无参数运行显示中文菜单。"""
import csv
import time
from datetime import datetime
from pathlib import Path

from controller import PERIOD, telemetry_block_reason
from serial_v7 import V7Link, open_port

PULSES = {"3": ("左轮", "S 60 0"), "4": ("右轮", "S 0 60"), "5": ("双轮", "S 60 60")}
PULSE_TIME = .40
LOG_DIR = Path(__file__).resolve().parent / "联调记录"
REASONS = {
    "telemetry_missing": "没有新鲜的有效 D 回传",
    "firmware_stop": "底盘报告停车或触须、超声波故障",
    "front_unknown_or_blocked": "车头距离未知或小于 25 cm",
    "imu_unavailable": "姿态传感器未就绪",
    "slow": "底盘报告减速，请把探头正前方清空并检查姿态",
}


def describe(t):
    if t is None:
        return "尚无有效 D 帧"
    distance = "无回波" if t.front_cm is None else f"{t.front_cm:g} cm"
    return f"d3={distance}  state={t.state}  whisk={t.whisk}  flags={int(t.flags)}"


def watch(link, record, clock=time.monotonic, sleep=time.sleep):
    start = clock()
    count = 0
    while clock() - start < 8:
        for t in link.receive():
            count += 1
            record("", t, "收到 D")
            if count == 1 or count % 5 == 0:
                print(describe(t))
        sleep(PERIOD)
    print(f"收到 {count} 帧有效 D。")
    if not count:
        print("请三号核对 COM 口、USB 数据线、波特率和 v7 固件。")


def pulse(link, command, record, clock=time.monotonic, sleep=time.sleep):
    """先发停车心跳，等两批正常回报。点动中出现禁行条件立即结束。"""
    if command not in {item[1] for item in PULSES.values()}:
        raise ValueError("未知点动命令")
    start = clock()
    started = received = last = None
    clear_batches = 0
    reason = "telemetry_missing"
    try:
        link.send("X")
        record("X", None, "开始点动检查")
        while True:
            now = clock()
            frames = link.receive()
            batch_block = None
            for t in frames:
                last, received = t, now
                batch_block = batch_block or telemetry_block_reason(t, 0) or ("slow" if t.state else None)
            age = now - received if received is not None else None
            reason = batch_block or telemetry_block_reason(last, age) or ("slow" if last.state else None)
            if reason:
                clear_batches = 0
                if started is not None:
                    return "已中止点动。" + REASONS[reason]
            elif frames:
                clear_batches += 1
            if started is None and now - start >= 8:
                return "未启动。" + REASONS.get(reason, "未收到连续两批正常 D 帧")
            if started is None and clear_batches >= 2:
                started = now
            if started is not None and now - started >= PULSE_TIME:
                return "点动已结束，请记录实际转动的是哪侧轮、方向是否向前。"
            cmd = command if started is not None else "X"
            link.send(cmd)
            record(cmd, last, REASONS.get(reason, "点动" if started is not None else "等待正常回报"))
            sleep(PERIOD)
    finally:
        link.send("X")
        record("X", last, "结束停车")


def choose_port():
    from serial.tools.list_ports import comports
    ports = sorted(comports())
    if not ports:
        print("当前没有发现串口。接上 ESP32 的 USB 数据线后重新选择。")
        return None
    for i, port in enumerate(ports, 1):
        print(f"{i}. {port.device}    {port.description}")
    answer = input("输入 ESP32 对应的序号，直接回车取消 > ").strip()
    if answer.isascii() and answer.isdigit() and len(answer) <= 4 and 1 <= int(answer) <= len(ports):
        return ports[int(answer)-1].device
    return None


def operate(name, option):
    if option in PULSES:
        side, cmd = PULSES[option]
        print(f"将点动{side}约 0.4 秒，命令 {cmd}。请架空并稳固全部驱动轮，前方放置可测到的远处平板。")
        if input("确认旁边有人可切断电机电源后，输入 RUN 并回车 > ").strip().upper() != "RUN":
            print("已取消。")
            return
    LOG_DIR.mkdir(exist_ok=True)
    path = LOG_DIR / f"{datetime.now():%Y%m%d_%H%M%S_%f}_{name}_台架.csv"
    with open_port(name) as port, path.open("x", encoding="utf-8-sig", newline="") as file:
        link = V7Link(port)
        writer = csv.writer(file)
        writer.writerow(("t_s", "command", "d3_cm", "state", "whisk", "flags", "note"))
        start = time.monotonic()
        def record(cmd, t, note):
            fields = (t.front_cm, t.state, t.whisk, int(t.flags)) if t else (None,) * 4
            writer.writerow((round(time.monotonic()-start, 4), cmd, *fields, note))
        print("记录文件", path)
        if option == "2":
            print("只读观察 8 秒。")
            watch(link, record)
        elif option == "6":
            link.send("X")
            record("X", None, "手动停车请求")
            print("已写出 X。请观察车轮是否停下。")
        else:
            print(pulse(link, PULSES[option][1], record))


def main():
    try:
        import serial
    except ImportError:
        print("请先按 README 创建项目环境并安装 requirements.txt，再双击“首次上车联调.cmd”。")
        return
    name = None
    while True:
        print(f"\n五号首次上车联调    当前串口 {name or '未选择'}")
        print("1 选择串口    2 只看回传    3 点动左轮    4 点动右轮    5 点动双轮    6 发停车 X    0 退出")
        try:
            option = input("输入序号 > ").strip()
            if option == "0":
                return
            if option == "1":
                name = choose_port()
            elif option in {"2", "3", "4", "5", "6"}:
                if name:
                    operate(name, option)
                else:
                    print("先选 1 指定 ESP32 对应的 COM 口。")
            else:
                print("请输入菜单中的序号。")
        except (OSError, serial.SerialException) as exc:
            print("串口或记录文件读写失败。若正在试轮，请先切断电机电源。关闭占用串口的监视器后重试。", exc)
        except KeyboardInterrupt:
            print("\n已中断。正在点动时程序会尝试发送 X，请观察车轮。")
        except EOFError:
            return


if __name__ == "__main__":
    main()
