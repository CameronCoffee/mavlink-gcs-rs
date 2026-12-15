# mavlink-gcs-rs

A Rust ground control station that talks [MAVLink](https://mavlink.io) to a drone autopilot. It is
a work in progress, porting part of the C++20 [mavlink-gcs](https://github.com/CameronCoffee/mavlink-gcs),
and is built with Claude Code.

## What works

- connects over TCP, reconnects if the connection drops or no vehicle is heard for 10 s
- sends a ground station heartbeat once a second
- locks onto the first ArduPilot copter heard, and ignores other systems and components
- requests telemetry streams, and requests them again after link loss or reconnection
- shows mode, armed state, position, attitude, speed, battery and GPS: on a change of mode, arming,
  GPS fix or mission item, and every 10 s
- reports `LINK LOST` after 3 s without a vehicle heartbeat
- takes typed commands and reports how each one ended
- marks a battery at 25% or less
- shows the autopilot's warnings, such as why it refused to arm

The command protocol sends one command at a time and waits for its acknowledgement. It resends if
none arrives, and gives up after three attempts. Steps submitted as a sequence stop at the first one
that is not accepted. `land`, `rtl`, `brake`, `disarm` and `stop` don't wait their turn: they drop
whatever is waiting and are sent at once.

Nothing typed or pressed while there is no connection is kept: it is answered with `NOT sent`.

## Commands

| Type | Does |
|------|------|
| `guided` | switch to GUIDED mode |
| `arm` | arm the motors |
| `takeoff 10` | take off to 10 m |
| `land` / `rtl` | land here, or return to launch |
| `loiter`, `brake`, `stabilize`, `althold`, `poshold`, `circle`, `auto` | switch mode |
| `mode <name>` | switch to any named mode |
| `speed 3` / `yaw 90` | set ground speed (m/s) or heading (degrees) |
| `pause` / `resume` | pause or continue in GUIDED or AUTO |
| `sethome` | home becomes the current position |
| `goto <lat> <lon> [height]` | fly to a point within 500 m (GUIDED, airborne) |
| `move east 3 5` | fly a direction at 3 m/s for 5 s (default 5, at most 30) |
| `stop` | stop: in GUIDED end the movement, otherwise BRAKE, and drop any commands still waiting |
| `help` | list the commands |
| `quit` | leave; the vehicle is not told to do anything |
| `disarm` | disarm the motors |
| `mission square [side] [alt]` | upload a square mission around the vehicle (default 40 m, 15 m), then read it back and compare |
| `mission show` | download and list the vehicle's mission |
| `mission fly` | GUIDED and arm if needed, then AUTO and start the mission; refused if the last upload wasn't verified |

It controls ArduPilot copters only. Anything else on the link is named once and ignored.

## Security

There is none, so use it only with the simulator or on a network you trust. MAVLink packets are not
signed or encrypted here: anyone who can reach the link can read the telemetry and command the
vehicle, and anyone who can answer at its address can pose as it.

## Run it

Needs Docker only. The simulator is ArduPilot SITL (software in the loop).

```
docker compose up -d --build sitl                               # first build takes a few minutes
docker compose run --rm dev cargo test
docker compose run --rm dev cargo run -- sitl 5760              # quit or Ctrl-C to stop
docker compose down
```

The simulator waits for a client on port 5760 before it starts running. It uses the same ports as
the C++ project's simulator, so stop that one first.

Wait for `LINK OK` and a 3D GPS fix, then type `guided`, `arm` and `takeoff 10`.

### Flying test

One test flies the real autopilot in the simulator: takeoff, movement, a mission, stop and land. It
is ignored by default because it takes a few minutes and wants a freshly started simulator:

```
docker compose up -d --build --force-recreate sitl
docker compose run --rm -e SITL_ADDR=sitl:5760 dev cargo test --test sitl -- --ignored
```

## Versions

`rust-toolchain.toml` sets the Rust used here, in Docker and in CI. The console program builds with
Rust 1.88 or later; the window, and `cargo test`, need 1.95. The simulator is built from the
ArduPilot release `Copter-4.5.7`.

## Windows (optional)

An [egui](https://github.com/emilk/egui) program shows the same telemetry, with an attitude indicator,
buttons for the commands, and a log. It is behind the `gui` feature, so the default build does not
compile it. The buttons and the console parser both produce the same `Request` values.

Stop, Brake, Land and RTL can always be pressed. The other buttons need a live link. Flying a
mission takes a second press, and closing the program while a vehicle is armed asks first.

```
cargo run --features gui --bin mavlink-gcs-gui                  # needs a desktop: Rust on the host
```

It defaults to one vehicle at `127.0.0.1:5760`, the simulator's published port. For more, name each
one and give its address. Up to four are allowed, each in a window of its own with its own connection,
buttons and log:

```
cargo run --features gui --bin mavlink-gcs-gui -- alpha=127.0.0.1:5760 bravo=127.0.0.1:5770
cargo run --features gui --bin mavlink-gcs-gui -- --log flight.log  # also record every message
```

Names and addresses must be unique. Closing the first window ends the program; closing another only
hides it, and the first window then offers to show it again. A second simulator, beside the one
already running:

```
docker compose run -d --name sitl2 -p 127.0.0.1:5770:5760 sitl
docker rm -f sitl2                                              # when finished
```

To get a Windows `.exe` from Docker
without installing Rust on the host:

```
docker compose run --rm dev sh -c 'apt-get update && apt-get install -y gcc-mingw-w64-x86-64 &&
  rustup target add x86_64-pc-windows-gnu &&
  cargo build --release --features gui --target x86_64-pc-windows-gnu --bin mavlink-gcs-gui &&
  mkdir -p dist && cp /target/x86_64-pc-windows-gnu/release/mavlink-gcs-gui.exe dist/'
```

The build happens in a Docker volume; the last line copies the program to `dist/` in this folder.

## Known limitations

- no submarine or plane support
- no MAVLink signing (see Security)

## Layout

The station, console and window deal only with the `Vehicle` trait and its plain types, so another
protocol could be added beside MAVLink without changing them.

| File | Role |
|------|------|
| `src/vehicle.rs` | the `Vehicle` trait, and the commands, movements, state and events that cross it |
| `src/station.rs` | passes requests to a vehicle and prints what comes of them (stream, clock, input and output passed in) |
| `src/console.rs` | arguments, typed commands, and when to print the status line |
| `src/connect.rs` | TCP connection, clock and the retry loop |
| `src/station_thread.rs` | runs one vehicle's station on its own thread, and the handle the window holds it by |
| `src/flight_log.rs` | the `--log` record and its time stamps |
| `src/main.rs` | the console program: keyboard in, text out |
| `src/fleet.rs` | the named vehicles given on the window program's command line |
| `src/gui.rs`, `src/bin/gui.rs` | the optional egui windows, one per vehicle (`gui` feature) |
| `src/ardupilot/mod.rs` | the MAVLink module: `make_vehicle`, its only public item |
| `src/ardupilot/vehicle.rs` | the MAVLink implementation of `Vehicle`, joining the parts below |
| `src/ardupilot/command.rs` | the command protocol: queue, acknowledgements, resends, timeouts (no I/O, time passed in) |
| `src/ardupilot/mission.rs` | the mission protocol and the square mission (no I/O, time passed in) |
| `src/ardupilot/movement.rs` | go-to and velocity control, with distance, height and time limits |
| `src/ardupilot/telemetry.rs` | applies messages to the vehicle state, tracks link health (no I/O, time passed in) |
| `src/ardupilot/session.rs` | what to send and when: heartbeat and stream requests (no I/O, time passed in) |
| `tests/sitl.rs` | the flying test against the simulator |
| `src/ardupilot/link.rs` | MAVLink framing over any byte stream, using the [`mavlink`](https://crates.io/crates/mavlink) crate |

## License

[MIT](LICENSE).
