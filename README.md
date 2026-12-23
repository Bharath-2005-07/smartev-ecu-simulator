# SmartEV ECU Simulator (`smartev-ecu-simulator`)

A Linux C11 **Electric Vehicle Electronic Control Unit (ECU)** & **CAN/V2V Intrusion Detection System (IDS)** simulator built for the **SmartEV Challenge**, complete with an interactive **Web Cockpit & Traceback Demo UI** (`dashboard.html`).

---

## Key Features
- **Two-Process SIL Architecture (`main.c`)**: `fork()` sensor/attacker child communicates with the parent ECU over a `pipe()` (CAN frames) and UDP `127.0.0.1:5555` (V2V), synchronized every tick via an explicit `0x7FF` (`CAN_ID_TICK_END`) barrier + `poll()`.
- **Cooperative Scheduler & Signal Safety**: 1 s control loop, 5 s navigation/dashboard tasks, and `SIGINT`/`SIGTERM` cleanup.
- **Safety-Priority State Machine & PID (`control.c`)**: `CRUISE`, `SLOW`, `BRAKE`, `STOPPED` with strict priority (`Battery Fault > Obstacle TTC < 2.0 s > V2V > Low SoC < 20% > Driver Request`), PID anti-windup, Coulomb counting (`50 Ah`, `100 A`), regenerative braking (`+0.02%/km/h`), and inverse-variance LiDAR/Camera fusion with a 3-sigma disagreement gate.
- **CAN & V2V Cybersecurity (`can_bus.c`)**: Function-pointer dispatch table (`CAN_DISPATCH[]`), XOR checksum, unknown ID (`0x666`), bad length, CAN flood quarantine (`>5/tick`), rolling-counter replay defense, plausibility range checks, ISO 14229 diagnostic spoof guard, and V2V UDP flood rate limiting (`>3/tick`).
- **A\* Navigation (`nav.c`)**: 8×8 grid A\* pathfinding with Manhattan heuristic, dynamic road-closure replanning (`0x160`), and 5 s GPS logging to `gps.csv`.
- **Thermal & OBD-II Diagnostics (`diag.c`)**: Coolant fan hysteresis (`90 °C / 80 °C`), linked-list DTC memory (`P0A7E` at `>60 °C`), and OBD-II PIDs (`0x0D`, `0x05`, `0x5B`, `0x01`).
- **Black-Box & Interactive Demo UI (`ui_and_bb.c`, `dashboard.html`)**: 15-tick circular ring buffer (`blackbox.csv`), `--live` ANSI cockpit, and zero-server `dashboard.html` playback viewer powered by `telemetry_data.js`.

---

## How to Build & Run (Linux / Ubuntu WSL)

1. **Clone & enter the repository**:
   ```bash
   git clone https://github.com/Bharath-2005-07/smartev-ecu-simulator.git
   cd smartev-ecu-simulator
   chmod +x run.sh test_suite.sh
   ```

2. **Compile cleanly** (`-std=c11 -Wall -Wextra -Werror -pedantic -O2`):
   ```bash
   make
   ```

3. **Run the simulation**:
   ```bash
   ./run.sh              # Default 80% SoC, plain log mode
   ./run.sh 80 --live    # Live color ANSI cockpit in terminal
   ./run.sh 21           # Low-battery (<20%) speed-cap proof
   ```

4. **Run the automated verification suite**:
   ```bash
   ./test_suite.sh
   ```

5. **Open the Interactive Web Cockpit UI**:
   Open `dashboard.html` directly in any browser (Chrome/Edge/Firefox)—no web server needed. After any `./run.sh` execution, refresh the browser to replay the updated `telemetry_data.js`.

---

## Project Structure

| File | Description |
| :--- | :--- |
| `ev.h` | Shared constants, CAN IDs, `WARN_*` bit flags, structs, and prototypes |
| `main.c` | `fork()`, `pipe()`, UDP V2V receiver, `0x7FF` tick barrier, scheduler |
| `can_bus.c` | XOR checksum, `CAN_DISPATCH[]` table, flood/replay/range/diag IDS |
| `control.c` | Priority FSM, PID + anti-windup, sensor fusion, 3-sigma gate, SoC/regen |
| `nav.c` | 8×8 A\* pathfinder, dynamic replanning (`0x160`), `gps.csv` logger |
| `diag.c` | Fan hysteresis, `DtcNode` linked list, OBD-II PIDs (`0x0D/0x05/0x5B/0x01`) |
| `ui_and_bb.c` | `scenario.csv` parser, ANSI dashboard, `blackbox.csv`, `telemetry_data.js` |
| `scenario.csv` | Data-driven timeline of driving, fault, and attack events |
| `dashboard.html` | Interactive 0–100 s playback cockpit & clickable traceback viewer |
| `Makefile` | Strict C11 build rules (`all`, `run`, `test`, `clean`) |
| `run.sh` / `test_suite.sh` | Log-archiving runner & 11-check automated test suite |
| `REPORT.md` | Requirement → Function → Test Result traceability report |
