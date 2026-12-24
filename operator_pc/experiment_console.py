#!/usr/bin/env python3
"""RHPS1 experiment console (Operator PC): conditions and trial records.

Runs next to the VIVE talker (run_vive_talker_rhps1) and switches the condition of the running
*_experiment controller without restarting anything. Reset and the participant start permission
are in RViz (Avatar / Experiment).

  1-6              send a condition (between trials only; the controller resets the robot)
  pid <id>         participant ID            task <name> / layout <name>   current task / layout
  b [target]       begin a trial (instructed target, e.g. "b cup")
  e <outcome> [note]  end the trial: s = success, fo = failure (operation), fs = failure (system),
                   a = aborted
  n <text>         note on the current (or last) trial
  s                status          h  help          q  quit

The controller acknowledges conditions on /ana/experiment_condition_ack and publishes its state
(resets, start permission, rejected conditions) on /ana/experiment_state. Trial events go out on
/ana/experiment_trial_event so the recogniser log records them too. Everything is appended to
CSV files: one row per event and one row per trial.
"""
import argparse
import csv
import json
import os
import threading
import time
from datetime import datetime

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

# Must match experiment_conditions in controller/etc/ANAAvatarController.in.yaml.
CONDITIONS = {
    1: "无延迟 / 无辅助",
    2: "无延迟 / HMM 抓取前（右手）",
    3: "无延迟 / CHMM 抓取前+后（双手）",
    4: "往返 1.5 s / 无辅助",
    5: "往返 1.5 s / HMM 抓取前（右手）",
    6: "往返 1.5 s / CHMM 抓取前+后（双手）",
}
OUTCOMES = {
    "s": "success",
    "fo": "failure_operation",
    "fs": "failure_system",
    "a": "aborted",
}
ACK_TIMEOUT = 3.0
EVENT_COLUMNS = ["wall_time", "ros_time", "event", "participant", "trial", "condition", "session", "detail"]
TRIAL_COLUMNS = ["participant", "trial", "condition", "condition_name", "session", "reset_count", "task", "layout",
                 "target", "begin_wall", "begin_ros", "end_wall", "end_ros", "duration_s", "outcome", "note"]


def open_csv(path, columns):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    new_file = not os.path.exists(path) or os.path.getsize(path) == 0
    handle = open(path, "a", newline="", encoding="utf-8")
    writer = csv.DictWriter(handle, fieldnames=columns)
    if new_file:
        writer.writeheader()
        handle.flush()
    return handle, writer


def previous_trial_count(path, participant):
    """Trials already recorded for this participant (the numbering continues after a restart)."""
    if not participant or not os.path.exists(path):
        return 0
    with open(path, newline="", encoding="utf-8") as handle:
        numbers = [int(row["trial"]) for row in csv.DictReader(handle)
                   if row.get("participant") == participant and str(row.get("trial", "")).isdigit()]
    return max(numbers, default=0)


class ExperimentConsole(Node):
    def __init__(self, args) -> None:
        super().__init__("ana_experiment_console")
        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, args.topic, latched)
        self.trial_pub = self.create_publisher(String, args.trial_topic, 20)
        self.create_subscription(String, args.ack_topic, self.on_ack, latched)
        self.create_subscription(String, args.state_topic, self.on_state, latched)
        self.lock = threading.Lock()
        self.io_lock = threading.Lock()  # CSV rows come from the ROS thread and the input thread
        self.message = None          # last command, re-published so a restarted controller gets it
        self.accepted_message = None  # last command the controller acknowledged
        self.sent_at = None
        self.pending = None          # (condition, session) waiting for an acknowledgement
        self.acked = None            # (condition, session, delay, assistance)
        self.state = {}              # last /ana/experiment_state
        self.participant = args.participant or ""
        self.task = args.task or ""
        self.layout = args.layout or ""
        self.trial = None            # open trial (dict)
        self.last_trial = None
        self.trials_path = args.trials
        self.trial_count = previous_trial_count(self.trials_path, self.participant)
        self.event_file, self.events = open_csv(args.log, EVENT_COLUMNS)
        self.trial_file, self.trials = open_csv(args.trials, TRIAL_COLUMNS)
        self.log_path = args.log
        self.create_timer(0.5, self.tick)

    # ---------------------------------------------------------------- records
    def ros_time(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def record(self, event, detail=None, condition="", session="") -> None:
        trial = self.trial["trial"] if self.trial else ""
        with self.io_lock:
            self._write_event(event, detail, condition, session, trial)

    def _write_event(self, event, detail, condition, session, trial) -> None:
        self.events.writerow({
            "wall_time": datetime.now().isoformat(timespec="milliseconds"),
            "ros_time": f"{self.ros_time():.3f}",
            "event": event,
            "participant": self.participant,
            "trial": trial,
            "condition": condition,
            "session": session,
            "detail": json.dumps(detail, ensure_ascii=False) if detail else "",
        })
        self.event_file.flush()

    def publish_trial_event(self, event, trial, **extra):
        payload = {
            "event": event,
            "participant": self.participant,
            "trial": trial.get("trial", ""),
            "condition": trial.get("condition", ""),
            "session": trial.get("session", ""),
            "task": trial.get("task", ""),
            "layout": trial.get("layout", ""),
            "target": trial.get("target", ""),
            "wall_time": datetime.now().isoformat(timespec="milliseconds"),
            "ros_time": round(self.ros_time(), 3),
        }
        payload.update(extra)
        self.trial_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self.record(f"trial_{event}", payload, payload["condition"], payload["session"])

    # ---------------------------------------------------------------- conditions
    def send(self, condition: int) -> None:
        if self.trial is not None:
            print(f"! trial {self.trial['trial']} 还没结束（e s|fo|fs|a），先结束再换条件。", flush=True)
            return
        session = f"{datetime.now().strftime('%Y%m%dT%H%M%S')}-c{condition}"
        with self.lock:
            self.message = String(data=f"{condition}:{session}")
            self.pending = (condition, session)
            self.sent_at = time.monotonic()
        self.pub.publish(self.message)
        self.record("condition_sent", condition=condition, session=session)
        print(f"→ 已发送条件 {condition}（{CONDITIONS[condition]}），session {session}。等待 controller 确认…",
              flush=True)

    def on_ack(self, msg: String) -> None:
        try:
            condition, session, delay, assistance = msg.data.split(";")
            ack = (int(condition), session, float(delay), assistance == "1")
        except ValueError:
            print(f"! 无法解析确认消息: {msg.data}", flush=True)
            return
        with self.lock:
            matched = self.pending is not None and self.pending[1] == ack[1]
            if matched:
                self.pending = None
                self.accepted_message = self.message
            new = ack != self.acked
            self.acked = ack
        if new:
            self.record("condition_acknowledged", {"command_delay": ack[2], "assistance": int(ack[3])},
                        ack[0], ack[1])
            print(f"✓ controller 已切换：条件 {ack[0]}（{CONDITIONS.get(ack[0], '?')}），命令延迟 {ack[2]:.2f} s，"
                  f"辅助 {'开' if ack[3] else '关'}。机器人复位中；复位完成后在 RViz 勾 “Participant may start”。",
                  flush=True)
            if not matched and self.message is None:
                print("  （这是 controller 之前已在运行的条件）", flush=True)

    def on_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(state, dict):
            return
        self.state = state
        event = str(state.get("event", ""))
        self.record(f"controller_{event.split(':')[0]}", state, state.get("condition", ""), state.get("session", ""))
        if event.startswith("condition_rejected"):
            # Stop re-sending it: it would otherwise be applied as soon as the participant pauses.
            with self.lock:
                rejected = self.pending
                self.pending = None
                self.message = self.accepted_message
            if self.message is not None:
                self.pub.publish(self.message)
            print(f"✗ controller 拒绝了条件 {rejected[0] if rejected else '?'}：跟随运行中。先暂停（双手长按 menu）"
                  "或在 RViz 复位，再重新输入条件。", flush=True)
        elif event == "reset_started":
            print(f"… 复位 #{state.get('reset_count')} 开始（{state.get('state')}）", flush=True)
        elif event == "reset_complete":
            print(f"✓ 复位 #{state.get('reset_count')} 完成。RViz 勾 “Participant may start” 后被试按 menu 开始。",
                  flush=True)
        elif event == "reset_aborted":
            print("! 复位被中止，机器人停在当前位置。", flush=True)
        elif event == "start_permitted":
            print("✓ 已允许被试开始（RViz）。", flush=True)

    def tick(self) -> None:
        with self.lock:
            message = self.message
            pending = self.pending
            sent_at = self.sent_at
        if message is not None:
            self.pub.publish(message)
        if pending is not None and sent_at is not None and time.monotonic() - sent_at > ACK_TIMEOUT:
            print(f"! {ACK_TIMEOUT:.0f} s 内未收到 controller 确认（条件 {pending[0]}）。检查：controller 是否已启动、"
                  "是否为 *_experiment 变体、ROS domain/Zenoh 是否连通。消息会继续重发。", flush=True)
            self.record("ack_timeout", condition=pending[0], session=pending[1])
            with self.lock:
                self.sent_at = time.monotonic()

    # ---------------------------------------------------------------- trials
    def begin_trial(self, target: str) -> None:
        if self.trial is not None:
            print(f"! trial {self.trial['trial']} 还没结束。", flush=True)
            return
        if not self.participant:
            print("! 先设置被试编号：pid <id>", flush=True)
            return
        with self.lock:
            acked = self.acked
            pending = self.pending
        if acked is None or pending is not None:
            print("! controller 还没确认当前条件，不能开始 trial。", flush=True)
            return
        if str(self.state.get("state", "")) == "RESETTING":
            print("! 机器人还在复位，等复位完成。", flush=True)
            return
        self.trial_count += 1
        self.trial = {
            "trial": self.trial_count,
            "condition": acked[0],
            "condition_name": CONDITIONS.get(acked[0], ""),
            "session": acked[1],
            "reset_count": self.state.get("reset_count", ""),
            "task": self.task,
            "layout": self.layout,
            "target": target,
            "begin_wall": datetime.now().isoformat(timespec="milliseconds"),
            "begin_ros": round(self.ros_time(), 3),
            "begin_monotonic": time.monotonic(),
            "note": "",
        }
        self.publish_trial_event("begin", self.trial)
        permitted = self.state.get("start_permitted")
        print(f"▶ trial {self.trial_count} 开始：被试 {self.participant}，条件 {acked[0]}，任务 {self.task or '-'}，"
              f"布局 {self.layout or '-'}，目标 {target or '-'}"
              + ("" if permitted else "。⚠ RViz 还没勾 “Participant may start”"), flush=True)

    def end_trial(self, code: str, note: str) -> None:
        if self.trial is None:
            print("! 没有进行中的 trial。", flush=True)
            return
        outcome = OUTCOMES.get(code)
        if outcome is None:
            print(f"! 结果代码：{', '.join(f'{k}={v}' for k, v in OUTCOMES.items())}", flush=True)
            return
        trial = self.trial
        if note:
            trial["note"] = (trial["note"] + " | " if trial["note"] else "") + note
        trial.update(outcome=outcome, end_wall=datetime.now().isoformat(timespec="milliseconds"),
                     end_ros=round(self.ros_time(), 3),
                     duration_s=round(time.monotonic() - trial["begin_monotonic"], 3))
        with self.io_lock:
            self.trials.writerow({key: trial.get(key, "") for key in TRIAL_COLUMNS} | {"participant": self.participant})
            self.trial_file.flush()
        self.publish_trial_event("end", trial, outcome=outcome, note=trial["note"], duration_s=trial["duration_s"])
        print(f"■ trial {trial['trial']} 结束：{outcome}，{trial['duration_s']:.1f} s。"
              "下一步：RViz 复位，或输入新条件（会自动复位）。", flush=True)
        self.last_trial = trial
        self.trial = None

    def add_note(self, text: str) -> None:
        if not text:
            return
        if self.trial is not None:
            self.trial["note"] = (self.trial["note"] + " | " if self.trial["note"] else "") + text
            self.publish_trial_event("note", self.trial, note=text)
            print(f"  已记入 trial {self.trial['trial']}", flush=True)
        else:
            target = self.last_trial or {}
            self.publish_trial_event("note", target, note=text)
            print(f"  已记录（trial {target.get('trial', '-')} 之后的备注）", flush=True)

    def status(self) -> None:
        with self.lock:
            acked, pending = self.acked, self.pending
        if acked:
            print(f"  条件（controller 确认）：{acked[0]}（{CONDITIONS.get(acked[0], '?')}），session {acked[1]}",
                  flush=True)
        else:
            print("  controller 尚未确认任何条件", flush=True)
        if pending:
            print(f"  等待确认：条件 {pending[0]}，session {pending[1]}", flush=True)
        if self.state:
            print(f"  controller：{self.state.get('state')}，复位次数 {self.state.get('reset_count')}，"
                  f"被试可开始 {'是' if self.state.get('start_permitted') else '否'}", flush=True)
        print(f"  被试 {self.participant or '-'}，任务 {self.task or '-'}，布局 {self.layout or '-'}，"
              f"已记录 trial {self.trial_count}" + (f"，进行中 trial {self.trial['trial']}" if self.trial else ""),
              flush=True)
        print(f"  记录：{self.log_path}，{self.trials_path}", flush=True)

    def set_participant(self, participant: str) -> None:
        if self.trial is not None:
            print("! trial 进行中，不能换被试。", flush=True)
            return
        self.participant = participant
        self.trial_count = previous_trial_count(self.trials_path, participant)
        self.record("participant", {"participant": participant, "previous_trials": self.trial_count})
        print(f"  被试 = {participant}（已有 {self.trial_count} 个 trial）", flush=True)

    def close(self) -> None:
        if self.trial is not None:
            print(f"! trial {self.trial['trial']} 未结束，按 aborted 记录。", flush=True)
            self.end_trial("a", "console closed")
        self.record("console_exit")
        self.event_file.close()
        self.trial_file.close()


def print_help():
    print(__doc__.split("\n\n", 2)[1] if __doc__ else "", flush=True)
    for key, name in CONDITIONS.items():
        print(f"  {key} = {name}")


def main() -> None:
    data_dir = os.path.expanduser("~/.local/share/rhps1_cornel_vive_controller")
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--topic", default="/ana/experiment_condition")
    parser.add_argument("--ack-topic", default="/ana/experiment_condition_ack")
    parser.add_argument("--state-topic", default="/ana/experiment_state")
    parser.add_argument("--trial-topic", default="/ana/experiment_trial_event")
    parser.add_argument("--log", default=os.path.join(data_dir, "experiment_events.csv"))
    parser.add_argument("--trials", default=os.path.join(data_dir, "experiment_trials.csv"))
    parser.add_argument("--participant", help="participant ID")
    parser.add_argument("--task", help="task name")
    parser.add_argument("--layout", help="object layout name")
    parser.add_argument("--initial", type=int, choices=sorted(CONDITIONS),
                        help="send this condition immediately at start")
    args = parser.parse_args()

    rclpy.init()
    node = ExperimentConsole(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    print("RHPS1 实验控制台")
    print_help()
    print("复位和 “Participant may start” 在 RViz：Avatar / Experiment。", flush=True)
    if args.initial:
        node.send(args.initial)
    try:
        while True:
            try:
                line = input("> ").strip()
            except EOFError:
                break
            command, _, rest = line.partition(" ")
            command, rest = command.lower(), rest.strip()
            if command in ("q", "quit", "exit"):
                break
            if command == "s":
                node.status()
            elif command in ("h", "help", "?"):
                print_help()
            elif command.isdigit() and int(command) in CONDITIONS and not rest:
                node.send(int(command))
            elif command == "pid" and rest:
                node.set_participant(rest)
            elif command == "task":
                node.task = rest
                node.record("task", {"task": rest})
                print(f"  任务 = {rest or '-'}", flush=True)
            elif command == "layout":
                node.layout = rest
                node.record("layout", {"layout": rest})
                print(f"  布局 = {rest or '-'}", flush=True)
            elif command == "b":
                node.begin_trial(rest)
            elif command == "e":
                code, _, note = rest.partition(" ")
                node.end_trial(code.lower(), note.strip())
            elif command == "n":
                node.add_note(rest)
            elif line:
                print("  未知命令；h = 帮助", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        # Stop the spinning thread before tearing down the node and the context.
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
