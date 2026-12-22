---
venue: IROS
year: 2026
repo: TangRobot__CoLI
url: https://github.com/TangRobot/CoLI
commit: 9ba86fd
paper: "CoLI: A Reproducible Platform for Continuum Robot Learning via Monolithic 3D Printing and Isomorphic Teleoperation"
languages: Python (plus CAD files)
ros: none
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/demo/run_demo.py, docker/demo/dxl_bus.py, docker/demo/teleop.py, docker/demo/geometry.py, docker/demo/shims/msvcrt.py, docker/demo/plugins/robot/pyproject.toml, docker/demo/plugins/teleoperator/pyproject.toml
base_image: python:3.10-slim-bookworm
gpu_required: "no"
data: synthetic (emulated servo buses); bundled CAD files
demo: CAD dimensions, constant-curvature workspace, unmodified leader and follower programs on two emulated 9-servo Dynamixel buses, and one LeRobot episode recorded through the unmodified plugins
run_command: docker build -t osrr/tangrobot__coli:demo . && docker run --rm osrr/tangrobot__coli:demo
result: partial
result_detail: "Emulated servos, no robot: 631/631 follower goals equal Eq. (1) at 30.00 Hz (software + bus delay 11.4 ms median), LeRobot episode 300/300 frames exact; workspace diameter 431.5 mm with our PCC model vs about 430 mm; CAD gives 16 disks and 243 mm as in the paper. LeRobot data are corrupted when a servo's calibration position is negative. Hardware results (8.2 mm tracking error, 158 ms latency, 1 kg payload, Table I) not reproduced"
fixes: "no upstream file changed; emulated Dynamixel Protocol 2.0 buses replace the servos; msvcrt.getch stand-in for Linux; packaging metadata so that LeRobot finds the plugins; cameras passed as an empty dictionary; lerobot 0.4.3 and dynamixel-sdk 3.7.31 pinned (repo pins nothing); wait for TCP port 5005 between sessions"
image_size: 2.9 GB
build_minutes: 3
work_minutes: 40
date: "2026-12-22"
---

## Summary

CoLI is a 3D-printed, tendon-driven continuum robot with nine Dynamixel servos.
A leader robot of the same shape is moved by hand and the follower copies its
servo offsets (Eq. 1). The repository has the CAD files, the two direct-mapping
programs and two LeRobot plugins. It has no demonstrations, trained policies,
motion-capture data or workspace code.

Without a robot, we ran the published control code unmodified on emulated
servos. The mapping is exact and runs at 30 Hz, and LeRobot records a correct
episode. We also checked the two paper results that need no hardware: the CAD
dimensions and the workspace diameter. The demo passes, but the result is
`partial`: the servos are a stand-in, the workspace model is ours, and none of
the paper's hardware experiments was repeated.

## Repository

- `Software/Direct_mapping/`: leader server and follower client over TCP on
  localhost; serial ports `COM8`/`COM9` are constants.
- `Software/Lerobot/`: robot and teleoperator plugins.
- `CAD/`: STL and `.3mf` files.
- No issues, open or closed, and no other branch with data (checked
  2026-12-22). The project website links only to the paper, the videos and this
  repository.

## Steps

Pass criterion (written before the first run, 2026-12-22):

- A. CAD: the shipped STL files give 16 disks, height 243 +-1 mm, disk diameter 50 +-0.5 mm, thickness 3 +-0.1 mm, joint gap 13 +-0.1 mm (paper Sec. III-A).
- B. Workspace: PCC model built from the CAD, one curvature in [0,40] 1/m and one direction per actuated group of five joints; horizontal diameter within 5 % of the paper's 430 mm (Sec. IV-A.2).
- C. Direct mapping: unmodified leader_M288.py and Follower_T240.py on two emulated 9-servo buses; every follower goal satisfies Eq. (1) exactly against the leader reading it came from, no leader frame lost, loop rate 30 Hz +-1 %, median leader-reading-to-follower-goal delay below one 33.3 ms period, torque off on all 18 servos at exit.
- D. LeRobot: unmodified plugins driven by the stock lerobot-record at 30 fps for one episode; every follower goal satisfies Eq. (1) exactly, and the dataset's action and observation.state rows equal the emulated servo readings exactly.
- PASS only if A, B, C and D all hold.
- Reported, not judged: the same runs with negative calibration positions.

1. Read the paper (text and page images of Fig. 5 and Table I) and all the code.
   No training was attempted: the paper's ACT policies need the authors' demonstrations, which
   are not published.
2. Wrote the emulated bus (`docker/demo/dxl_bus.py`) from the protocol
   description, with its own CRC, wire time at the configured baud rate and a
   0.5 ms return delay. The hand motion and the servo dynamics are our
   assumptions.
3. Build 1 failed: `flit_core` is not on the PyTorch CPU index. Fixed with
   `--extra-index-url` and `+cpu` versions.
4. Run 1: A, B and C passed. D did not start:
   `argument --robot.type: invalid choice: 'robot_soft_continum_9'`. LeRobot
   0.4.3 finds plugins by installed distribution name and the repository has no
   `pyproject.toml`. Added the metadata in `docker/demo/plugins/`.
5. Run 2: A to D passed. The extra run then stopped with
   `OSError: [Errno 98] Address already in use`: `leader_M288.py:132` binds port
   5005 without `SO_REUSEADDR`, so on Linux it cannot be restarted for about a
   minute. The demo now waits for the port.
6. Runs 3 and 4: complete, same results for A to D (the extra negative-position
   LeRobot run recorded 300 and 299 frames). The criterion was not changed.

All containers were limited to 3 CPUs and used no GPU; the build uses no
parallel jobs.

## Result

| Quantity | Paper | Ours | Kind of check |
| --- | --- | --- | --- |
| Spacer disks / height | 16 / 243 mm (Sec. III-A) | 16 / 243.00 mm | authors' STL files |
| Disk diameter / thickness / joint gap | 50 / 3 / 13 mm | 49.99 / 3.00 / 13.00 mm | authors' STL files |
| Workspace diameter | about 430 mm (Sec. IV-A.2) | 431.5 mm | our PCC model from the paper's description |
| Control rate | 30 Hz | 30.00 Hz (direct), 29.91 Hz (LeRobot) | authors' code, emulated servos |
| Mapping, Eq. (1) | exact by definition | 631/631 and 300/300 goals exact | authors' code, emulated servos |
| Settling latency | 158 ms (real robots) | not measured; software and bus take 11.4 ms | not comparable |
| Tracking error | 8.2 mm (std 3.3) | not reproduced | needs robots and motion capture |
| Payload, stiffness | 1 kg, 3.2 N/mm | not reproduced | needs hardware |
| Table I success | 12/12, 10/12, 10/12 | not reproduced | no data or policies |

Runs 2, 3 and 4 gave the same counts for A to D. Run 3:

```
[cad] disks 16 (paper 16), height 243.00 mm (243), diameter 49.99-49.99 mm (50), thickness 3.00-3.00 mm (3), joint gap 13.00-13.00 mm (13)
[workspace] 3 groups of 5 joints: 200000 samples, horizontal diameter 431.5 mm (paper about 430), height range -140 to 243 mm
[workspace] 15 independent joints: 200000 samples, horizontal diameter 437.2 mm (paper about 430), height range -98 to 241 mm
[direct] 631 leader readings, 631 follower goals, 631 equal to Eq. (1), 0 readings without a goal
[direct] rate 30.00 Hz; reading-to-goal delay median 11.4 ms, max 14.8 ms; malformed packets 0
[direct] exit codes (0, 0); overrun messages 0; rest error 0 ticks
[lerobot] 300 leader readings, 300 follower goals, 300 equal to Eq. (1), 0 readings without a goal
[lerobot] dataset: 300 frames; action rows equal to the leader readings 300, state rows equal to the follower readings 300; action range -1120..1230
[demo] A cad: PASS
[demo] B workspace: PASS
[demo] C direct mapping: PASS
[demo] D lerobot: PASS
[direct-neg] 631 leader readings, 631 follower goals, 631 equal to Eq. (1), 0 readings without a goal
[lerobot-neg] 300 leader readings, 300 follower goals, 300 equal to Eq. (1), 0 readings without a goal
[lerobot-neg] dataset: 300 frames; action rows equal to the leader readings 0, state rows equal to the follower readings 0; action range -4294968320..-4294966016
[demo] RESULT: PASS
```

**Defect found: negative calibration positions corrupt LeRobot data.** The
plugins store the calibration position as an unsigned 32-bit value
(`teleop_soft_continum_9.py:147`, `soft_continum_9.py:175`) but convert later
readings to signed. If a servo is below zero when the key is pressed, every
recorded action and state of that servo is shifted by -2^32. In the emulation
the follower still moves correctly, because the goal wraps modulo 2^32, so the
operator would see nothing wrong. The dataset stores float32, which at that size resolves only 256 ticks or
more: one joint kept 7 distinct action values instead of 262. Direct mapping has
the same unsigned zero but is not affected in its motion.
Whether the authors' servos ever reached negative positions is not known. The
ROBOTIS e-manual pages of the XL330-M288-T and XC430-T240BB-T describe Present
Position as a signed 32-bit value (range stated for torque off, in any operating
mode) that starts within one turn at power-on; they do not state the range for
PWM mode with torque on.

Fix tested separately (not part of this image): with
`self.dxl_zero[i] = uint32_to_int32(pos)` in both plugins, one episode with
negative calibration positions gave 299/299 exact action and state rows (range
-1119..1230), and one with positive positions 299/299. The unpatched plugins,
run just before with negative positions, gave 0/300.

Other findings in the code:

- `reset()` in `soft_continum_9.py:199` raises `TypeError`: `prev_pose` is a
  dictionary until the first `send_action()` and a list afterwards, and
  `prev_pose[:] = 0` fails for both. LeRobot 0.4.3 does not call it for this
  robot when recording. Also, the default `cameras = None` raises `AttributeError` when the
  robot is created without cameras; giving cameras, or `{}`, avoids it.
- The plugins import `msvcrt`, which exists only on Windows.
- The leader's goal PWM is 100 in `leader_M288.py` and 200 in the plugin (about
  11 % and 23 % with the servo's 0.113 % unit); the paper says 25 %
  and notes that the values are empirical.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TangRobot__CoLI.git
cd TangRobot__CoLI
docker build -t osrr/tangrobot__coli:demo .
docker run --rm osrr/tangrobot__coli:demo
# keep program logs and the recorded datasets (<outdir> writable by uid 1000):
docker run --rm -e DEMO_OUT=/out -v <outdir>:/out osrr/tangrobot__coli:demo
```

A run takes about three minutes, part of it waiting for port 5005.

## Limitations / notes

- The emulator shows that the programs speak the protocol and apply Eq. (1). It
  says nothing about tendon friction, slack, load or the real tracking error.
  The zero rest error follows from our ideal servo model.
- The workspace code is not in the repository. Ours uses one curvature
  in [0, 40] 1/m and one direction per group of five joints, 13 mm arcs and 3 mm
  rigid disks. The paper's wording can also be read as 15 independent joints,
  which gives 437.2 mm. The manipulability index of Fig. 5(B) was not computed.
- Cameras were not used, so the episode holds only servo positions.
- The LeRobot version is our choice; the repository does not name one.
- Timings are indicative: three other replications shared the host.

## Reviewer note (2026-12-22)

- Checked against the output of runs 3 and 4 and a separate precision check of the recorded datasets: checks A to D pass with the same counts, and the runs with negative positions give the shifted values quoted above. Both plugins store the unsigned value of `read4ByteTxRx` as the zero position without converting it.
- `partial` is kept, as for the earlier replications with emulated hardware: the authors' control and recording programs run unmodified and apply Eq. (1), but the servos are emulated, the workspace model is ours, and none of the hardware or learning results of the paper was tested. The demo's `PASS` covers only these software checks.
