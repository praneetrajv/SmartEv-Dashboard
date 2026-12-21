# SmartEV controller

C on Linux. A child process plays the sensors and sends CAN-style frames
through a pipe; the parent is the vehicle controller. V2V warnings arrive
over UDP on 127.0.0.1.

## Build and run

```bash
./run.sh                              # the brief's 70 s drive (scenario.txt), start at 80 %
./run.sh 21                           # start at 21 % charge (Mission 2 proof)
./run.sh -f scenarios/watchdog.txt    # another scenario file
./run.sh -l                           # live dashboard in the terminal
./run.sh -l -t 1000                   # live, one tick per real second
./run.sh -u -t 1000                   # send telemetry to a visual dashboard (Node-RED)
```

`run.sh` compiles with `-Wall -Wextra -pedantic`, renames the previous
`smartev.log` / `gps.csv` to `*.prev.*`, and saves the new log.

Options of `./smartev`: `-f file` scenario (default `scenario.txt`),
`-l` live dashboard, `-u` UDP telemetry, `-t ms` real time per tick
(default 100, 500 with `-l` or `-u`), then an optional start charge 0-100.

## Outputs

* `smartev.log`: everything the controller did, one line per event, plus a
  dashboard line every 5 s and a summary at the end.
* `gps.csv`: time, row, column, latitude, longitude every 5 s.

## Bonus features

| Feature | Where | How to see it |
|---|---|---|
| Scenario read from a file | `scenario.c`, `scenario.txt` | Edit a line of `scenario.txt` and run again. A bad line stops the program with `file:line: reason`. |
| Live text dashboard | `livedash.c` | `./run.sh -l` |
| Sensor watchdog | `watchdog.c` | `./run.sh -f scenarios/watchdog.txt` |
| Sensor plausibility check | `fusion.c` | `./run.sh -f scenarios/plausibility.txt` |
| Telemetry for a visual dashboard | `telemetry.c` | `./run.sh -u -t 1000` with Node-RED listening on UDP 5006 |

### Telemetry (-u)

One JSON line per tick to UDP `127.0.0.1:5006`, built from the same snapshot
as the live dashboard:

```json
{"t":20,"speed":67.6,"target":0.0,"duty":0.0,"soc":69.29,"state":"BRAKE",
 "reason":"obstacle","accel":0,"brake":1,"music":"muted","fan":0,
 "coolant":70,"battery":35,"ttc":1.82,"row":0,"col":4,"warnings":"OBSTACLE",
 "map":["****C...","*####...","**..#...",".*#.#.#.",".*#...##",".*####..",".*****#.","...#.**G"]}
```

`map` is the 8x8 route map, one string per row: `C` car, `G` goal,
`#` blocked, `*` route still ahead, `.` free.

`ttc` is -1 when there is no obstacle. If nothing is listening the packets
are simply dropped; the drive is never affected.

### Scenario file format

One event per line, `#` starts a comment:

```
<time s>  <EVENT>  [values]
```

| Event | Values | Effect |
|---|---|---|
| `SPEED_REQ` | km/h | driver request |
| `MEDIA` | 0 or 1 | music off / on |
| `OBSTACLE` | lidar m, camera m, closing m/s | reported every second until cleared |
| `OBSTACLE_CLEAR` | | "no object" |
| `COOLANT`, `BATT_TEMP` | degC | reading holds until changed |
| `ROAD_CLOSED` | row col | closes a map cell, route is replanned |
| `V2V` | word | UDP message (only `BRAKE` is accepted) |
| `OBD_READ` | | reads speed, coolant, charge and fault codes |
| `FAULT_CLEAR` | | asks to clear fault codes |
| `ATTACK` | `BAD_ID`, `BAD_LEN`, `BAD_CHK` or `FLOOD n` | injected frames |
| `SENSOR_SILENT` | seconds | no sensor frames (tests the watchdog) |

## Priority of the rules

battery fault > sensors lost* > obstacle > V2V > sensors stale* >
sensors disagree* > low battery > driver request (* = bonus safety rules).
