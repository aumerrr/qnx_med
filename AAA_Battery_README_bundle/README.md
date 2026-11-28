# SurgiSync: a hard real-time haptic control loop on QNX 8.0

**Team AAA Battery · QNXHACK-HYD-013 · Hyderabad**
Platform: Raspberry Pi 4B (4 × Cortex-A72) · QNX Neutrino 8.0 (AArch64) · Momentics IDE 8.0

A surgeon's hand movement (a potentiometer) is mirrored by a robotic actuator (a servo) through a 5 ms real-time control loop. The loop has bounded, measured latency and jitter. When a deadline is missed, the actuator is put in a safe state. After a fixed number of consecutive compliant cycles, normal operation resumes. A live CLI dashboard shows all of this.

![Block diagram](docs/images/block_diagram.png)

*Fig. 1. System block diagram (vector version: `docs/Fig1_Block_Diagram.pdf`).*

---

## Contents

1. [The problem and how we answer it](#1-the-problem-and-how-we-answer-it)
2. [Hardware](#2-hardware)
3. [Software architecture](#3-software-architecture)
4. [Timing design](#4-timing-design)
5. [Safety, overrun detection and recovery](#5-safety-overrun-detection-and-recovery)
6. [QNX topics covered](#6-qnx-topics-covered)
7. [Experiments and results](#7-experiments-and-results)
8. [What we learned](#8-what-we-learned)
9. [Build, run and demo](#9-build-run-and-demo)
10. [Limitations and future work](#10-limitations-and-future-work)
11. [Repository layout](#11-repository-layout)
12. [References](#12-references)
13. [Team](#13-team)

---

## 1. The problem and how we answer it

The problem statement asks for a hard real-time control loop where a surgeon's input drives an actuator through a haptic feedback loop, using high-resolution POSIX timers and QNX pulse/message communication. Under CPU or communication load, latency and jitter must stay bounded. After an overrun, the system must reach a safe state and then show compliant timing for a declared number of consecutive cycles. A mandatory CLI shows latency, jitter, deadline misses, safe-state activation and recovery.

| Requirement | Our answer | Where to see it |
|---|---|---|
| Surgeon input | Potentiometer read by an ADS1115 ADC over I2C | `adc_reader`, Section 3 |
| Robotic actuator | Hobby servo driven by a software PWM thread (GPIO22) | `actuator_rm` + `servo.c` |
| High-resolution POSIX timers, pulses | `timer_create` with `SIGEV_PULSE` wakes `ctl_loop` every 5 ms, absolute schedule | Section 4 |
| Message-based communication | `ctl_loop` sends each command to the `/dev/actuator` resource manager (a QNX message) | Section 3 |
| Bounded latency and jitter | Fixed priorities, phase-aligned timer, lock-free input, measured per cycle | Sections 4 and 7 |
| Behaviour under CPU and message load | `cpu_hog` and `msg_flood` load programs, guardian supervisor, cluster | Section 7 |
| Detect an overrun | Late wake (> 500 µs), skipped slot, cycle > 5 ms, stale or failed pot sample | Section 5 |
| Safe state | Servo held at centre (1500 µs), further writes ignored | Section 5 |
| Recover for a declared number of cycles | RECOVERY state, 50 consecutive compliant cycles (250 ms), then NORMAL | Section 5 |
| Mandatory CLI | `monitor` dashboard (Section 9) | screenshots in Section 7 |

Beyond the minimum, we added multicore clustering, a separate supervisor (`guardian`) and CSV logging. We also profiled the system with the QNX System Profiler and compared the same loads without and with clustering.

---

## 2. Hardware

| Part | Use |
|---|---|
| Raspberry Pi 4B | Runs QNX 8.0. Four cores. |
| Potentiometer (about 300° travel) | The surgeon's hand controller |
| ADS1115 16-bit ADC (I2C, address 0x48) | Reads the pot: the Pi has no analog input |
| MS18-type hobby servo (about 180° travel) | The robotic actuator |
| External 5 V supply for the servo | Servo power. Its ground is tied to a Pi ground pin |
| Ethernet, 5 V/3 A Pi supply, breadboard, jumpers | Development setup |

Wiring:

- **Pot:** one end 3.3 V, other end GND, wiper to ADS1115 input A0.
- **ADS1115:** VDD 3.3 V, GND, SDA to GPIO2 (pin 3), SCL to GPIO3 (pin 5).
- **Servo:** signal to GPIO22 (pin 15). Power from the external 5 V supply.

Mapping from pot to servo: a pot reading is first converted to permille (0 to 1000) using a calibrated raw range (default 100 to 26300 counts, command-line arguments of `adc_reader`). The control loop then computes the pulse width:

```
pulse_us = P_MIN_US + permille * (P_MAX_US - P_MIN_US) / 1000      (P_MIN_US = 600, P_MAX_US = 2400)
```

The full pot travel (about 300°) therefore maps onto the full servo travel (about 180°), a ratio of 0.6. The servo driver clamps pulses to 500–2500 µs. We moved to this proportional mapping after an early version only covered half the pot range.

---

## 3. Software architecture

```
 pot --> ADS1115 --I2C--> i2c-bcm2711 (resmgr) <--devctl-- adc_reader --shm /pot--> ctl_loop
                                                                                      |
                              timer pulse (5 ms) ---------------------------------->  |
                                                                                      | write "pulse_us"
                                                                                      v
 servo <--PWM GPIO22-- servo PWM thread  <------------------------------------ actuator_rm (/dev/actuator)

 ctl_loop --shm /ctl_stats--> monitor (CLI)          guardian --reads /ctl_stats, devctl SAFE--> actuator_rm
 loadgen: cpu_hog, msg_flood (started from the monitor)
```

Each program is a small separate process in one project. They talk through a few frozen contracts (`common/ipc_defs.h`, `actuator_ipc.h`, `guard_ipc.h`).

| Process | Role | Scheduling (SCHED_FIFO unless noted) |
|---|---|---|
| `adc_reader` | Polls the ADS1115 every 2 ms with `devctl(DCMD_I2C_SENDRECV)`, converts to permille, publishes to shared memory `/pot`. One thread. | priority 55 |
| `ctl_loop` | The hard real-time loop. Wakes on a 5 ms timer pulse, reads `/pot`, writes the pulse width to `/dev/actuator`, measures its own timing, runs the state machine, publishes `/ctl_stats`. A second low-priority thread does logging. | priority 60 |
| `actuator_rm` | Resource manager at `/dev/actuator`. Validates writes, owns the servo, handles SAFE/RUN and statistics. Contains the servo PWM thread. | handlers inherit client priority; PWM thread priority 70 |
| `guardian` | Supervisor. Watches the loop's cycle counter, forces SAFE if the loop stalls, lowers misbehaving load threads. | priority 100 |
| `monitor` | CLI dashboard and control keys. | normal priority |
| `cpu_hog`, `msg_flood` | Load generators. Each stops by itself after a timer (default 20 s). | priority 65 (inside the critical cores) or 90 (contained on core 3) |

### Data paths

- **Pot to loop: shared memory with a seqlock.** `adc_reader` increments a sequence counter to odd, writes the sample (timestamp, permille, raw, status), then increments to even. `ctl_loop` copies the sample and retries if the counter was odd or changed. The control loop never blocks on I2C, and a slow reader never delays the writer.
- **Loop to actuator: a QNX message.** The pulse width is written as ASCII text to `/dev/actuator` and handled by `io_write` in `actuator_rm`.
- **Actuator to servo: PWM.** `actuator_rm` stores the width. The PWM thread picks it up once per 20 ms frame.
- **Loop to dashboard: shared memory.** `ctl_loop` writes `/ctl_stats` and `guardian` writes `/guard_stats` with the same seqlock. The monitor polls both and the actuator statistics.

### The servo PWM thread

GPIO22 has no hardware PWM function on the Pi 4, so `servo.c` generates the PWM in software. A priority-70 thread sleeps to an absolute time, sets GPIO22 high through memory-mapped registers (`mmap_device_io`), waits the pulse width (spinning for the whole pulse because the system tick is too coarse to sleep inside 0.6–2.4 ms), then sets the pin low. A new frame starts every 20 ms (50 Hz). The thread records its worst rising and falling edge errors.

This thread has the highest priority of our application threads on purpose. If everything else is starved, the servo still receives a clean pulse train and holds its position.

---

## 4. Timing design

| Setting | Value |
|---|---|
| Control period | 5 ms (200 cycles/s) |
| Deadline | 5 ms (one period) |
| Late-wake limit | 500 µs |
| ADC poll period | 2 ms |
| Pot sample stale after | 20 ms |
| Recovery count (N) | 50 consecutive compliant cycles (250 ms) |
| Safe pulse | 1500 µs (servo centre) |
| Priorities | guardian 100 > servo PWM 70 > ctl_loop 60 > adc_reader 55 |

How the loop keeps its timing:

- **Timer pulses.** `timer_create(CLOCK_MONOTONIC, SIGEV_PULSE)` delivers a pulse to a channel. `ctl_loop` blocks in `MsgReceivePulse`. The pulse is delivered at the loop's own priority, so a wake-up does not wait behind lower-priority work.
- **Absolute schedule.** Timer slots are absolute times (`TIMER_ABSTIME`), so lateness is measured against a fixed grid and errors do not accumulate. If a slot is missed, the loop skips ahead and counts it.
- **Phase alignment.** On QNX 8.0 normal timers expire aligned to the 1 ms system tick. At start-up we shift the schedule so each slot sits just before a tick. Since 5 ms is a whole number of ticks, the offset stays constant. This reduced average wake lateness from roughly 600 µs to about 51 µs, with jitter around 1 µs.
- **About `ClockPeriod`.** The code calls `ClockPeriod()` to ask for a finer tick. The QNX 8.0 documentation says it can no longer set the tick (QNX 8 is tickless with per-core timers, the tick is set by the `procnto -C` option, default 1 ms). The improvement above therefore comes from phase alignment and delivering the pulse at loop priority, not from a finer tick.
- **Memory and priority.** `mlockall` avoids page faults in the loop. Each process sets its own `SCHED_FIFO` priority.
- **No printing in the loop.** Statistics are accumulated with O(1) integer updates (Welford's method for the standard deviation) and published through shared memory.

What is measured on every cycle:

| Metric | Definition |
|---|---|
| Wake lateness | actual wake time minus the scheduled slot |
| Jitter | standard deviation of wake lateness |
| Work time | time spent in the cycle body |
| Pot-to-command latency | time from the ADC sample's timestamp to the end of the write to `/dev/actuator` |
| Deadline miss | late wake > 500 µs, or a skipped slot, or work > 5 ms |

Pot-to-command latency is dominated by the ADS1115, which produces a new conversion about every 1.2 ms at its fastest rate, plus the 2 ms poll. It averages about 1 ms in the idle runs below.

---

## 5. Safety, overrun detection and recovery

State machine in `ctl_loop`:

```
NORMAL --(late wake / slow cycle / skipped slot / stale or failed pot)--> SAFE
SAFE   --(first compliant cycle)--------------------------------------> RECOVERY
RECOVERY --(50 consecutive compliant cycles)--------------------------> NORMAL
RECOVERY --(any bad cycle: count restarts)--> RECOVERY
```

- **SAFE:** `ctl_loop` sends `DCMD_ACT_SAFE`. The actuator drives the safe pulse (1500 µs, centre). While SAFE, valid writes are accepted but ignored (and counted), so the loop does not have to special-case it.
- **RECOVERY:** the servo stays at the safe position while the loop proves its timing again.
- **NORMAL:** `ctl_loop` sends `DCMD_ACT_RUN`, and the servo follows the pot again.

### Why a separate guardian

If the control loop is starved, it cannot detect its own starvation or command SAFE. `guardian` runs at priority 100 on core 0 and:

1. reads the loop's cycle counter every 5 ms. If no cycle completes for 20 ms, it sends `DCMD_ACT_SAFE` itself (a *forced-safe*), and sends `DCMD_ACT_RUN` after 200 ms if the loop recovered without going SAFE (false alarm);
2. starts a grace timer (default 1 s) when the system is disturbed. If the disturbance lasts longer, it lowers every non-critical thread that has priority ≥ 55 and may run on the critical cores to priority 5 with `SchedSet`. Message floods are handled the same way: `actuator_rm` serves each client at that client's priority, so lowering the flooding clients lowers the server work too;
3. scans `/proc` every 250 ms for per-thread priority, allowed cores and CPU use, and publishes it for the dashboard.

Lowering does not stop a load. A demoted hog still consumes whatever CPU is left. It just can no longer displace critical threads.

---

## 6. QNX topics covered

| Topic (course reference) | How we use it |
|---|---|
| **Resource managers** (`resmgr` overview) | `actuator_rm` is a resource manager (`dispatch` / `resmgr` / `iofunc` layers, thread pool). `write` sets the pulse, `read` returns state, `devctl` gives SAFE / RUN / STATS. We are also a *client* of another resource manager: the `i2c-bcm2711` driver, which we call with `devctl`. |
| **Interrupt handling** | Bring-up test `int_test`: GPIO17 rising edge through the GPIO bank interrupt (IRQ 145) using `InterruptAttachEvent`, 10 of 10 edges seen. The final control path is timer-driven, not interrupt-driven. See limitations for the ADS1115 ready-pin idea. |
| **Multicore impact, processor affinity, design** | The critical chain runs in cluster2 (cores 1–2). Single-CPU pinning (`ThreadCtl` runmask) was used on the stock image and is disabled in cluster mode (`RT_NO_PIN`). Server threads follow the client's mask (`_NTO_CHF_INHERIT_RUNMASK`). The design assumes threads really run concurrently, with seqlocks and atomics instead of locks in the loop. |
| **Clusters** (syspage cluster) | Cluster definitions live in the boot image's syspage. A runmask must equal a defined cluster, otherwise `EINVAL`. |
| **Startup options** | Clusters are created by the startup program's `-c name:mask` option, so a custom boot image is required. |
| **CTI custom image builds** (GitLab repo) | We rebuilt the Pi 4 image with a custom cluster definition (`cluster2`, mask 0x6) using the repository's build, flashed it, and checked it with `pidin syspage=cluster`. |
| **`on`** | Launch placement: `on -c cluster2 <program>` for the critical chain, `on -C0` for supervision (`-c` cannot be combined with `-C` or `-R`). |
| **`pidin`** | Verification: `pidin syspage=cluster`, `pidin rmask`, `pidin sched`, `pidin irqs`. |
| **Tracelogger and System Profiler** | Instrumented kernel (`procnto-smp-instr`). Used to capture the CPU activity and timeline figures in Section 7. |
| **POSIX timers, pulses, messages, priority inheritance** | Section 4. Server threads take the priority of the client they serve, visible in the dashboard thread table (handler threads at 60 or 5). |

---

## 7. Experiments and results

Every run used the same programs and the same dashboard. The only difference between Experiment A and B is how processes are placed on cores. Cumulative counters (misses, safe-state activations) reset only when `[r]` is pressed.

### 7.0 Bring-up on the stock image (before the final system)

| Test | Result |
|---|---|
| Resource manager `rm_test` | `/dev/test` created, `echo 1800 > /dev/test` then `cat` returned 1800. Gotchas: stale copy left running by the IDE (use `slay -f`), reply buffers must be static. |
| Interrupt test `int_test` | GPIO bank 0 is IRQ 145, already attached by `rpi_gpio`. Sharing the attach worked. 10/10 rising edges seen. |
| Servo test | 20 ms frame, 600–2400 µs pulse, software PWM stable on GPIO22. |
| Early control loop | 5 ms pulse-driven loop measured about 600 µs wake lateness. |
| After phase alignment and pulse-priority fix | About 51 µs average lateness, about 1 µs jitter, 0 misses over 97,402 cycles. |

### 7.1 Experiment A: no clustering (flat)

Setup: stock-style placement. Nothing reserved for the critical chain. The CPU hog is started about 3 s into a 10 s capture.

![Flat: CPU activity and process timeline](docs/images/profiler_flat_cpu_timeline.png)

*Fig. 2. System Profiler, flat run. Left: CPU activity. Right: timeline showing `cpu_hog`.*

![Flat: critical process timeline](docs/images/profiler_flat_timeline_processes.png)

*Fig. 3. Same run, process timeline (2.5 s to 4.15 s window).*

What the figures show:

- Before about 3 s each core is lightly and irregularly used (about 5–30 %).
- When the hog starts, **all four cores jump to 100 %** and stay there to the end of the capture. Nothing is reserved, so the hog competes on every core, including the core that supervision would want.
- In the timeline, `adc_reader`, `ctl_loop`, `actuator_rm` and `guardian` show a gap of roughly a tenth of a second when the hog arrives, then resume. We read this from the screenshot, so treat it as a rough value. Tracelogger's own row also thins out in that window, so part of the gap may be a tracing artefact. Our reported timing figures come from `ctl_loop`'s own statistics (Section 7.3), not from this view.

Conclusion for A: without placement, load spreads over every core and the critical chain and its supervisor have to fight for CPU through priorities alone.

Note: the flat and clustered captures were not made under identical settings (10 s vs 40 s capture, hog started at different times), so we do not compare the length of their gaps.

### 7.2 Experiment B: with clustering

Setup: a custom boot image defines `cluster2` (cores 1–2, mask 0x6). The launch script starts `adc_reader`, `actuator_rm` and `ctl_loop` with `on -c cluster2`. `guardian` and `monitor` run on core 0. Core 3 is left for a *contained* test load (key `b`). The dashboard shows each thread's allowed cores and cluster name, so placement is visible while running.

#### Baseline, no load

![Dashboard, no load](docs/images/monitor_baseline.png)

*Fig. 4. Dashboard at idle (uptime 14 s).*

All critical threads show `0x6[1,2]`. Guardian and monitor show `0x1[0]`. Core 0 and core 3 show no custom cluster (`-`).

#### Message flood (key `m`, 2 flood threads at priority 65 sending to `/dev/actuator`, 20 s)

![Profiler: message flood, 40 s capture](docs/images/profiler_cluster_msgflood_cpu.png)

*Fig. 5. CPU activity during the message flood (40 s capture, load for 20 s). Cores 1 and 2 go to about 100 %. Cores 0 and 3 stay at roughly 30–40 %.*

![Dashboard during the flood](docs/images/monitor_during_msgflood.png)

*Fig. 6. Dashboard during the flood: `msg_flood` threads are marked DEMOTED (5 ← 65), and `actuator_rm` handler threads now run at priority 5 because they serve those clients.*

![Dashboard after the flood](docs/images/monitor_after_msgflood.png)

*Fig. 7. Dashboard after the load timer ended. The event log shows the guardian action and recovery.*

Event log from Fig. 6 and Fig. 7 (times in seconds since the monitor started):

```
38.2 deadline miss x10
38.4 deadline miss x10
38.6 GUARD lowered 2 thread(s), e.g. msg_flood 65 -> 5
38.6 deadline miss x1
38.8 RECOVERY -> NORMAL
55.0 LOAD OFF (timer 20 s)
```

After the demotion at 38.6 s, no further misses were recorded (the count stays at 52 from Fig. 6 at 45.8 s to Fig. 7 at 57.0 s) while the flood kept running until it timed out at 55.0 s.

#### CPU hog on the critical cores (key `l`, 2 threads at priority 65 on cores 1–2, 20 s)

This is the hardest case we built: the hog runs *inside* the critical cluster and above the loop's priority.

![Profiler: CPU hog timeline](docs/images/profiler_cluster_cpuhog_timeline.png)

*Fig. 8. Process timeline over a 40 s capture. `cpu_hog` runs from about 7.4 s to 27.5 s (started by `on`, ended by `slay`). `adc_reader` and `ctl_loop` show a gap of about 1 s right after the hog starts, which matches the 1.1 s maximum wake lateness in 7.3. `guardian` and `monitor` keep running.*

![Profiler: CPU hog CPU activity](docs/images/profiler_cluster_cpuhog_cpu.png)

*Fig. 9. CPU activity for the same run. Cores 1 and 2 reach 100 % for the 20 s load. Core 0 stays at roughly 10 % and core 3 at roughly 25 %.*

![Dashboard during the CPU hog](docs/images/monitor_during_cpuhog.png)

*Fig. 10. Dashboard during the hog. ACTUATOR is SAFE at 1500 µs. The guard is DISTURBED. The hog threads are demoted (5 ← 65) but still use 93–98 % of the two critical cores.*

### 7.3 Measured results

All numbers are read from the dashboard screenshots. Counters are cumulative since the last reset, so the hog row also contains the earlier flood episode.

| Run (screenshot) | Wake lateness avg | Wake lateness max | Jitter (std) | Deadline misses | SAFE activations | Pot to command max |
|---|---|---|---|---|---|---|
| Idle (Fig. 4) | 51.2 µs | 77.3 µs | 1.3 µs | 0 | 0 | 1541 µs |
| After message flood (Fig. 7) | 54.5 µs | 1454 µs | 35.7 µs | 52 | 1 | 2766 µs |
| During CPU hog (Fig. 10, still recovering) | 118.6 µs | 1,111,037 µs (about 1.1 s) | 8357 µs | 130 | 2 | 2766 µs |

Other readings from the dashboard:

- Cycle rate stayed at 200 per second (5 ms) throughout.
- Idle work time per cycle is about 14 µs (max 81 µs).
- Pot-to-command latency averages about 1.0 ms (idle 987.6 µs).
- During the hog, `guardian` forced SAFE once (`forced-safe 1`), the actuator reported SAFE at 1500 µs, and the servo was held at centre.

### 7.4 Comparing A and B

| Question | A: flat | B: cluster2 |
|---|---|---|
| Where does a hog placed on the critical cores spread? | All four cores reach 100 % (Fig. 2) | Cores 1–2 only. Core 0 about 10 %, core 3 about 25 % (Fig. 9) |
| Does supervision keep running during the hog? | Competes with the hog on every core | Guardian and monitor sit on core 0 outside the hog's reach (Fig. 8, Fig. 10) |
| Is the critical chain protected from a hog placed *inside* its cluster? | No placement protection, priorities only | Still priority-only inside cluster2. This is why the guardian exists |
| Can a contained load be kept away from the chain? | No | Yes, a load on core 3 (key `b`) is outside cluster2 |
| Can we see placement while running? | `pidin rmask` by hand | Dashboard shows allowed cores and cluster name per thread |

We did not record a repeated, controlled A/B measurement of wake lateness for the same hog in both modes. The comparison above is from the profiler captures and the dashboard, so it is qualitative.

---

## 8. What we learned

1. **Phase alignment mattered more than tick size.** Roughly 600 µs of lateness fell to about 51 µs, a constant offset, with jitter near 1 µs. The remaining 51 µs is the alignment to the 1 ms tick. QNX 8.0 high-resolution timers (`TIMER_TOLERANCE`) are the documented way to remove it.
2. **Clustering gives placement, not a guarantee.** QNX only guarantees that the highest-priority ready thread of a cluster is on a CPU of that cluster. A load that shares the cluster can still starve a lower-priority thread. Clusters protected the supervisor and the unused cores. Priorities and the guardian protected the loop.
3. **A starved loop cannot save itself.** In the CPU-hog case the loop was starved for about 1.1 s (the maximum wake lateness in 7.3). That matches the guardian's 1 s grace timer before it demotes the hog. What stays bounded is the *safe response*: the guardian forces SAFE within about 20 ms of a stall, and the priority-70 PWM thread keeps the servo pulse train alive at centre, so the actuator never sees a gap. The 1.1 s is the cost of tolerating a hostile higher-priority load before demotion. A shorter grace timer would shorten it.
4. **A message flood is a milder disturbance.** Worst wake lateness was about 1.45 ms, and recovery took about 0.2 s after the guardian acted.
5. **Priority inheritance is visible.** Handler threads in `actuator_rm` run at the priority of the client they serve. When the guardian lowered the flooding clients, the handlers dropped to priority 5 too (Fig. 6).
6. **Stale means failed.** The loop treats an old pot sample the same as a read error. A frozen or crashed `adc_reader` is caught without any heartbeat message.
7. **Process isolation helps.** Even if `monitor` crashes, the critical chain keeps running, because it is started by the script and does not depend on the CLI.

---

## 9. Build, run and demo

### Build

Open the project in Momentics IDE 8.0 (or build with the project `Makefile`, which produces one binary per `main()`). Include headers only from `common/`.

### Boot image with clusters

Clusters are defined at boot by the startup program's `-c` option, so the Pi needs the custom image built from the CTI repository (build for the `rpi4` target, flash the resulting image). Check with:

```
pidin syspage=cluster
```

It should list `cluster2` with mask 0x6 (cores 1 and 2) next to the predefined `_all` and `_cpu-N` clusters.

### Run

On the Pi, as root, from the folder with the binaries:

```
sh scripts/run_all.sh
```

The script starts `adc_reader`, `actuator_rm`, `ctl_loop` and `guardian`, then the `monitor`. In cluster mode the critical processes are started with `on -c cluster2`. The guardian's grace timer can be set when starting, for example `GRACE_MS=1000 sh scripts/run_all.sh`. The load duration is `LOAD_SECS` (default 20 s).

Verify placement while running:

```
pidin rmask        # run masks of all threads
pidin sched        # priorities and policy
```

### Dashboard keys

| Key | Action |
|---|---|
| `l` | CPU hog: 2 threads, priority 65, on cores 1–2 (forces an overrun) |
| `m` | Message flood: 2 threads, priority 65, writing to `/dev/actuator` |
| `b` | Contained load: hog at priority 90 pinned to core 3 (should change nothing) |
| `k` | Stop loads |
| `r` | Reset counters and return to NORMAL |
| `c` | CSV logging on/off (writes `/tmp/run_<date>_<time>.csv`) |
| `q` | Quit |

Every load stops by itself after `LOAD_SECS` (default 20 s).

### Demo script (about 3 minutes)

1. Turn the pot: the servo mirrors it. Point to latency, jitter and 0 misses.
2. Press `b`: a load on core 3 changes nothing (contained by placement).
3. Press `m`: message flood. Show the guardian lowering the flood and the loop recovering.
4. Press `l`: CPU hog on the critical cores. Show SAFE at centre, the guardian action, RECOVERY counting to 50, then NORMAL.
5. Kill the `monitor`: the servo still follows the pot.

---

## 10. Limitations and future work

**Known limitations**

- **Starvation window.** With a hostile load above the loop's priority, the loop can be starved for up to the guardian's grace period (about 1.1 s observed). Safety is held by the guardian and the PWM thread, not by the loop.
- **PWM priority.** A load above priority 70 could disturb the software PWM. Hardware PWM or a dedicated driver would remove that dependency.
- **Residual 51 µs offset.** The wake lateness has a constant offset from tick alignment. QNX 8.0 high-resolution timers could remove it, at the cost of more timer interrupts.
- **Writers to `/dev/actuator` are not authenticated.** In Fig. 6 the actuator's last accepted value reads 2400 µs while the control loop's own command is 1512 µs, so flood messages are accepted as valid writes. A production design would accept commands only from the control process (check the sender through the resource manager's client information, or restrict by permissions or abilities).
- **Per-core busy percentage.** The monitor's per-core `BUSY` column shows `--%` on our build. Use the System Profiler for core usage (Section 7).
- **Prototype only.** This is not a medical device. A real one needs redundant sensing, a hazard analysis and a certified software process.

**Future work**

- **Interrupt-driven sampling.** Use the ADS1115's conversion-ready (ALERT/RDY) pin on a GPIO interrupt with `InterruptAttachThread()` (preferred over `InterruptAttachEvent()` on QNX 8.0), instead of polling.
- **High-resolution timers** (`TIMER_TOLERANCE`) to remove the tick offset.
- **QNX High Availability Manager (HAM).** HAM restarts failed processes and detects missed heartbeats. It would complement the guardian, which handles a live but starved loop within milliseconds.
- **Sporadic scheduling** (`SCHED_SPORADIC`) to give non-critical threads a CPU budget instead of the guardian's demotion. Adaptive partitioning is discontinued in QNX 8.0.
- **Deterministic fieldbus.** Replace the PWM link with EtherCAT-class communication, as used by medical robot arms built on QNX 8.0.
- **Repeat A and B in a controlled way** (same load, same duration, multiple runs) to report wake lateness side by side.

---

## 11. Repository layout

```
qnx_med_multicore_processing/
  common/    config.h, ipc_defs.h, actuator_ipc.h, guard_ipc.h, rt_util.h, servo.c/.h
  src/
    adc_reader/   ADS1115 reader, publishes /pot
    ctl_loop/     hard real-time loop, state machine, /ctl_stats
    actuator_rm/  /dev/actuator resource manager (+ servo PWM thread)
    guardian/     supervisor, forced SAFE, demotion, /guard_stats
    loadgen/      cpu_hog, msg_flood
    monitor/      CLI dashboard (main.c, ui.c, monitor.h)
  tools/     test utilities (pot_servo, fake pot and stats generators, act_ctl)
  scripts/   run_all.sh, stop_all.sh, demo and log helpers
  results/   CSV logs from runs
  docs/      README images, block diagram
  Makefile
```

---

## 12. References

QNX Neutrino 8.0 documentation:

- Resource managers: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.resmgr/topic/about.html
- Writing interrupt handlers: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/inthandler.html
- Multicore impact: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_impact.html
- Processor affinity and clusters: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_processor_affinity.html
- Designing for multicore: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.prog/topic/multicore_design.html
- Syspage cluster: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.building/topic/syspage/cluster.html
- Startup options: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/s/startup_options.html
- `on`: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/o/on.html
- `pidin`: https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.utilities/topic/p/pidin.html
- Custom target image builds (CTI): https://gitlab.com/qnx/custom-target-image-builds/repo

Also used: concept of time and high-resolution timers, thread displacement, priority inheritance for messages, and `ClockPeriod()` in the QNX 8.0 programmer's guide, system architecture and C library reference; QNX medical-devices material for the safety-certification context.

---

## 13. Team

**AAA Battery** (QNXHACK-HYD-013, Hyderabad)

| Member | Focus |
|---|---|
| Person A | Control loop, servo PWM, multicore clusters, guardian |
| Person B | ADS1115 reader, `/dev/actuator` resource manager, load generators |
| Person C | CLI dashboard, repository structure, integration and demo |
