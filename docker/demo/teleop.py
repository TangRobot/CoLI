"""Checks C and D: CoLI's own teleoperation programs on emulated servo buses."""
import math
import os
import pathlib
import pty
import signal
import socket
import subprocess
import sys
import termios
import threading
import time

import numpy as np

from dxl_bus import Bus

LEADER_BAUD, FOLLOWER_BAUD = 2000000, 115200
SERVOS = 9
TENDON_RADIUS_MM = 21.0
SPOOL_RADIUS_MM = 20.0  # assumed effective radius of the 45 mm spool


def hand_motion(duration):
    """Return offsets (ticks) of the leader's tendons for a moving operator."""
    def offsets(t):
        t = min(max(t, 0.0), duration)
        ramp = math.sin(math.pi * t / duration)
        result = [0.0] * SERVOS
        for servo in range(SERVOS):
            angle = 2 * math.pi * servo / SERVOS
            length = 0.0
            for group in range(servo % 3 + 1):
                bend = 0.6 * ramp * (1 + 0.3 * math.sin(1.3 * t + group))
                heading = 0.8 * t + 0.7 * group
                length -= TENDON_RADIUS_MM * bend * math.cos(angle - heading)
            result[servo] = length / SPOOL_RADIUS_MM / (2 * math.pi) * 4096
        return result
    return offsets


def make_buses(duration, negative):
    """Create leader and follower buses with different calibration positions."""
    rng = np.random.default_rng(7)
    low, high = (100, 300) if negative else (1500, 3500)
    slack = -600 if negative else -200
    leader = Bus("leader", LEADER_BAUD, rng.integers(low, high, SERVOS).tolist(),
                 [slack] * SERVOS, 104, hand_motion(duration))
    follower = Bus("follower", FOLLOWER_BAUD, rng.integers(low, high, SERVOS).tolist(),
                   [slack] * SERVOS, 70)
    leader.start()
    follower.start()
    return leader, follower


class Program:
    """Run a program with a terminal as stdin and wait for lines it prints."""

    def __init__(self, command, cwd, log, env=None):
        self.master, slave = pty.openpty()
        self.process = subprocess.Popen(command, cwd=cwd, env=env, stdin=slave,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        os.close(slave)
        self.log = pathlib.Path(log)
        self.text = ""
        self.reader = threading.Thread(target=self.collect, daemon=True)
        self.reader.start()

    def collect(self):
        """Copy the program's output to the log file."""
        with self.log.open("w") as log:
            for raw in self.process.stdout:
                line = raw.decode(errors="replace")
                self.text += line
                log.write(line)
                log.flush()

    def wait_for(self, text, timeout):
        """Wait until the program has printed `text`."""
        end = time.time() + timeout
        while text not in self.text:
            if time.time() > end or (self.process.poll() is not None
                                     and not self.reader.is_alive()):
                raise RuntimeError(f"no '{text}' in output:\n{self.text[-3000:]}")
            time.sleep(0.02)

    def press_key(self):
        """Press a key once the tendons have had time to tighten."""
        time.sleep(2.0)
        os.write(self.master, b"\n")

    def finish(self, timeout):
        """Wait for the program to end and return its exit code."""
        try:
            code = self.process.wait(timeout)
        except subprocess.TimeoutExpired:
            self.process.kill()
            code = self.process.wait()
        self.reader.join()
        os.close(self.master)
        return code


def mapping_report(label, leader, follower):
    """Compare every follower goal with Eq. (1) applied to the leader reading."""
    leader_zero = np.array([v for _, v in leader.single_reads[:SERVOS]])
    follower_zero = np.array([v for _, v in follower.single_reads[:SERVOS]])
    read_times = np.array([t for t, _ in leader.sync_reads])
    readings = np.array([p for _, p in leader.sync_reads])
    write_times = np.array([t for t, _ in follower.sync_writes])
    goals = np.array([g for _, g in follower.sync_writes])
    source = np.searchsorted(read_times, write_times) - 1
    expected = readings[source] - leader_zero + follower_zero
    exact = int(np.all(goals == expected, axis=1).sum())
    unused = len(readings) - len(set(source.tolist()))
    rate = (len(read_times) - 1) / (read_times[-1] - read_times[0])
    delay = 1000 * (write_times - read_times[source])
    travel = np.ptp(readings, axis=0)
    print(f"[{label}] calibration positions: leader {leader_zero.min()}..{leader_zero.max()}, "
          f"follower {follower_zero.min()}..{follower_zero.max()}; "
          f"leader travel {travel.min()}-{travel.max()} ticks")
    print(f"[{label}] {len(readings)} leader readings, {len(goals)} follower goals, "
          f"{exact} equal to Eq. (1), {unused} readings without a goal")
    print(f"[{label}] rate {rate:.2f} Hz; reading-to-goal delay median {np.median(delay):.1f} ms, "
          f"max {delay.max():.1f} ms; malformed packets {leader.bad_packets + follower.bad_packets}")
    baud_ok = (leader.speed_code == termios.B2000000 and follower.speed_code == termios.B115200)
    print(f"[{label}] goal PWM written: leader {sorted(set(leader.pwm_writes))}, "
          f"follower {sorted(set(follower.pwm_writes))} (unit 0.113 %); baud rates "
          f"{'as configured' if baud_ok else 'WRONG'}; torque left on: "
          f"{sum(leader.torque()) + sum(follower.torque())} of 18")
    return {"exact": len(goals) > 0 and exact == len(goals), "unused": unused, "rate": rate,
            "delay": float(np.median(delay)), "leader_zero": leader_zero,
            "follower_zero": follower_zero, "baud": baud_ok,
            "torque_off": not any(leader.torque() + follower.torque())}


def wait_for_port(port=5005, timeout=90):
    """Wait until the leader program's port can be bound again.

    leader_M288.py does not set SO_REUSEADDR, so Linux refuses the port for
    about one minute after the previous session.
    """
    start = time.time()
    while True:
        with socket.socket() as probe:
            try:
                probe.bind(("127.0.0.1", port))
                break
            except OSError:
                if time.time() - start > timeout:
                    raise
        time.sleep(1)
    if time.time() - start > 1:
        print(f"[demo] waited {time.time() - start:.0f} s for port {port} to be released")


def run_direct(repo, out, negative, duration=20.0):
    """Run leader_M288.py and Follower_T240.py unmodified."""
    label = "direct-neg" if negative else "direct"
    wait_for_port()
    work = pathlib.Path(out) / label
    work.mkdir(parents=True)
    leader, follower = make_buses(duration, negative)
    # The programs open the ports 'COM8' and 'COM9'; on Linux these are paths.
    (work / "COM8").symlink_to(leader.path)
    (work / "COM9").symlink_to(follower.path)
    folder = pathlib.Path(repo) / "Software" / "Direct_mapping"
    first = Program([sys.executable, "-u", str(folder / "leader_M288.py")], work, work / "leader.log")
    first.wait_for("Press any key to set initial pose!", 30)
    first.press_key()
    first.wait_for("Waiting for replay connection", 30)
    second = Program([sys.executable, "-u", str(folder / "Follower_T240.py")], work,
                     work / "follower.log")
    second.wait_for("Press any key to set initial pose!", 30)
    second.press_key()
    second.wait_for("Connected to server", 30)
    leader.hand_start = time.perf_counter()
    time.sleep(duration + 1.0)
    settled = np.array(follower.present()) - np.array([v for _, v in follower.single_reads[:SERVOS]])
    wanted = np.array(leader.present()) - np.array([v for _, v in leader.single_reads[:SERVOS]])
    first.process.send_signal(signal.SIGINT)
    codes = first.finish(15), second.finish(15)
    report = mapping_report(label, leader, follower)
    print(f"[{label}] exit codes {codes}; overrun messages {first.text.count('overrun')}; "
          f"rest error {np.abs(settled - wanted).max()} ticks")
    leader.stop()
    follower.stop()
    return (report["exact"] and report["unused"] == 0 and abs(report["rate"] / 30 - 1) <= 0.01
            and report["delay"] < 1000 / 30 and report["torque_off"] and report["baud"]
            and codes == (0, 0))


def matches(rows, log, zero):
    """Count dataset rows equal to consecutive servo readings (best alignment)."""
    values = np.array([p for _, p in log]) - zero
    best = 0
    for shift in range(max(1, len(values) - len(rows) + 1)):
        part = values[shift:shift + len(rows)]
        best = max(best, int(np.all(rows[:len(part)] == part, axis=1).sum()))
    return best


def run_lerobot(out, negative, duration=10):
    """Record one episode with stock lerobot-record and the unmodified plugins."""
    import pandas

    label = "lerobot-neg" if negative else "lerobot"
    work = pathlib.Path(out) / label
    work.mkdir(parents=True)
    leader, follower = make_buses(float(duration), negative)
    env = dict(os.environ)
    shims = pathlib.Path(__file__).resolve().parent / "shims"
    env["PYTHONPATH"] = str(shims)
    env.update(HF_HUB_OFFLINE="1", HF_HOME=str(work / "hf"), PYTHONUNBUFFERED="1")
    program = Program(
        ["lerobot-record", "--robot.type=robot_soft_continum_9", f"--robot.port={follower.path}",
         "--robot.cameras={}", "--teleop.type=teleop_soft_continum_9",
         f"--teleop.port={leader.path}", "--dataset.repo_id=local/coli",
         f"--dataset.root={work / 'dataset'}", "--dataset.single_task=emulated teleoperation",
         "--dataset.num_episodes=1", "--dataset.fps=30", f"--dataset.episode_time_s={duration}",
         "--dataset.reset_time_s=0", "--dataset.video=false", "--dataset.push_to_hub=false",
         "--play_sounds=false"], work, work / "record.log", env)
    program.wait_for("Press any key to set initial pose for robot!", 180)
    program.press_key()
    program.wait_for("Press any key to set initial pose for teleoprator!", 30)
    program.press_key()
    leader.hand_start = time.perf_counter()
    code = program.finish(duration + 90)
    if code != 0 or not follower.sync_writes:
        print(f"[{label}] lerobot-record exit code {code}\n{program.text[-3000:]}")
        return False
    report = mapping_report(label, leader, follower)
    frames = pandas.concat(pandas.read_parquet(p) for p in
                           sorted((work / "dataset" / "data").rglob("*.parquet")))
    action = np.stack(frames["action"].to_numpy()).astype(np.float64)
    state = np.stack(frames["observation.state"].to_numpy()).astype(np.float64)
    good_action = matches(action, leader.sync_reads, report["leader_zero"])
    good_state = matches(state, follower.sync_reads, report["follower_zero"])
    print(f"[{label}] dataset: {len(frames)} frames; action rows equal to the leader readings "
          f"{good_action}, state rows equal to the follower readings {good_state}; "
          f"action range {action.min():.0f}..{action.max():.0f}")
    leader.stop()
    follower.stop()
    return report["exact"] and good_action == good_state == len(frames) and len(frames) > 0
