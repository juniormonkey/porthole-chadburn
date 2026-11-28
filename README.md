# Porthole & Chadburn

A two-device motorized ship's-telegraph. Move the lever on the **Chadburn** (input) and the
pointer on the **Porthole** (output) rings a bell and swings to the matching order
("Bring Rum", "Stand By", "Take Trash", ...). The two Raspberry Pis talk over MQTT.

```
 Chadburn (chadburn.local)                         Porthole (porthole.local)
 Grove optical rotary encoder  --lever zone-->  MQTT broker  --zone name-->  stepper pointer + bell solenoid
 chadburn/app.py (Flask :80)     chadburn/porthole/set      porthole/app.py (Flask :8080)
```

## Hardware

| Device | Pi | Parts |
|---|---|---|
| **Porthole** | Pi Zero 2 W | Adafruit DC & Stepper Motor Bonnet (#4280, I2C 0x60, 5V external supply); Adafruit #2424 (X27.168) gauge stepper on M1/M2 with its internal ~315° stop; SparkFun ROB-11015 5V solenoid on both M4 terminals |
| **Chadburn** | Pi Zero 2 W | Grove optical rotary encoder (TCUT1600X01) on BCM 12 / 13 (Grove Base Hat D12 slot) |

You also need an MQTT broker reachable by both Pis (e.g. Mosquitto on a Home Assistant box).

## Repo layout

- `porthole/` — hardware controller (single I2C owner thread), MQTT listener, debugger web UI, tests, `porthole.service`
- `chadburn/` — encoder decoder, calibration + two-end-sweep gesture logic, MQTT publisher, web UI, tests, `chadburn.service`
- each folder has `config.example.json`; the real `config.json` is git-ignored because it holds MQTT credentials

## Setup (both devices)

Raspberry Pi OS (Python 3, `venv` at `~/env`), SSH enabled, I2C enabled on the Porthole
(`sudo raspi-config` -> Interface Options). Replace hostnames to taste.

```bash
# on your computer
git clone <this repo> && cd porthole-chadburn
```

### Porthole

```bash
rsync -av --exclude config.json --exclude __pycache__ porthole/ pi@porthole.local:/home/pi/porthole/
ssh pi@porthole.local
  cd ~/porthole
  ~/env/bin/pip install -r requirements.txt
  cp config.example.json config.json
  nano config.json                 # set mqtt_host / mqtt_username / mqtt_password
  sudo cp porthole.service /etc/systemd/system/
  sudo systemctl daemon-reload && sudo systemctl enable --now porthole.service
```

Open `http://porthole.local:8080`. Use the UI to tune it: jog and find your stop-to-stop step count,
set `dial_min` / `dial_max`, invert direction if needed, pick a stepping mode and ramp, tune bell pulse
(hard-capped at 500 ms with a cooldown to protect the solenoid), and edit zone step positions.
Settings persist to `config.json`. On start the service homes against the mechanical stop, so
the pointer is calibrated immediately after power-up.

### Chadburn

```bash
rsync -av --exclude config.json --exclude __pycache__ chadburn/ pi@chadburn.local:/home/pi/chadburn/
ssh pi@chadburn.local
  cd ~/chadburn
  ~/env/bin/pip install -r requirements.txt
  cp config.example.json config.json
  nano config.json                 # same MQTT settings
  sudo cp chadburn.service /etc/systemd/system/
  sudo systemctl daemon-reload && sudo systemctl enable --now chadburn.service
```

The unit binds port 80 (via `CAP_NET_BIND_SERVICE`) and uses `/dev/gpiochip0` through the `gpio` group.
If you previously ran another service on port 80 (e.g. an older `encoder_web.service`), disable it first.
Open `http://chadburn.local/`.

## Using it

**Calibrating the Chadburn lever (after every power-up):** the optical encoder is relative, so it
does not know where the lever is at boot. Sweep the lever to both ends, then rest it in the middle
("Stand By") for about half a second. The unit locks calibration and tells the Porthole to go to Stand By.

**Sending an order:** every command is a two-end sweep: move the lever to both ends, then rest on the
destination. For the far zones (Bring Rum / Take Trash) just sweep end to end, no final movement. After
~0.7 s of stillness the zone name is published. Each qualifying sweep re-measures the lever's end stops,
which corrects for encoder slip. These behaviors are toggles in the Chadburn UI.

## MQTT topics

Porthole subscribes (prefix `chadburn/porthole`):

| Topic | Payload |
|---|---|
| `…/set` | zone name or id (`Bring Rum`), or JSON `{"zone":"Bring Rum","ring_bell":true,"home_first":false}`; also `HOME`, `BELL`, `ESTOP`, `RELEASE`, or a step number |
| `…/bell` | empty, pulse ms, or JSON |
| `…/home`, `…/step`, `…/jog`, `…/estop`, `…/release` | see `porthole/mqtt_service.py` |

Porthole publishes retained `…/state`, `…/active_zone`, `…/availability`.
Chadburn publishes the settled zone to `chadburn/porthole/set`, retained telemetry to
`chadburn/lever/state`, availability to `chadburn/lever/availability`, and listens on
`chadburn/lever/recalibrate`.

Keep the `zones` lists in the two `config.json` files using the same names.

## Safety

- Porthole starts de-energized; SIGINT, SIGTERM and exit release the stepper and idle the solenoid.
- Solenoid pulses are clamped to 500 ms with a mandatory cooldown, and idle state is restored in a `finally`.
- Emergency Stop in the UI (or `…/estop`) halts motion and cuts the solenoid.

## Tests

```bash
cd porthole && PYTHONPATH=. pytest -v tests     # mock MotorKit; no hardware needed
cd chadburn && PYTHONPATH=. pytest -v tests     # mock encoder
python porthole/app.py --mock --no-mqtt         # run the Porthole UI off-Pi
python chadburn/app.py --mock --no-mqtt --port 8081
```

`porthole/benchmark_pi.py` times I2C step overhead per stepping mode on the real hardware.

## Operations

```bash
sudo systemctl status porthole.service     # or chadburn.service
journalctl -u porthole.service -f
sudo systemctl restart porthole.service
```
