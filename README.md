# cv_control

A small MQTT controller for the heating and cooling zones of a heat pump system. It switches a
primary zone, a secondary (radiator) zone, floor heating room valves and radiator fans, based on
room temperatures, room demand and the state of the heat pump.

Comfort decisions stay where they are easiest to edit: schedules, TRV setpoints and "does this
room need heat now" rules live in Home Assistant (or anything else that publishes to MQTT). The
controller reads them as entities and takes care of the timing-sensitive zone control that is
awkward to do with automations: hysteresis, minimum on/off times and load-based switching.

## Features

- **Primary zone thermostat**: on/off control of a zone (or a heat pump thermostat input) on a
  room temperature, with tolerances and a minimum cycle time, for heating and cooling. Can be
  limited to a heat pump control mode where the zone input matters (`only_when`).
- **Secondary zone**: enabled when rooms need heat (must-heat input + radiator or valve actually
  heating) and the expected load is high enough, with minimum on/off times, and an optional force
  output.
- **Floor heating room valves** with their own thermostat (heating and cooling, day/night targets).
- **Radiator fans** that run while the radiator in the room is actually heating, with a time
  window and an optional enable input.
- **Hot water during defrost** (hybrid systems): while an enable input is on, turn the heat pump
  off when it defrosts during hot water demand with the boiler at high power, and back on after.
- **Hysteresis switches**: switch an output on below / off above a sensor value.
- Internal values (heating/cooling active, zone load, demand, ...) are published with MQTT
  discovery, so they show up in Home Assistant as a read-only "CV Control" device, e.g.
  `binary_sensor.cv_control_heating_active` for use in your own automations.

Everything house specific lives in a YAML file. Sections you don't need are left out.

## How it works

Every few seconds the controller computes the desired state of every output and only sends a
command when the actual state differs (with a resend limit per output). There are no triggers:
if a command gets lost or a device restarts, the next loop corrects it.

Inputs can come from:

| Source | Config | Notes |
|---|---|---|
| Any MQTT topic | `topic:` (+ `json:`, `map:`) | Raw payload, or one field of a JSON payload |
| zigbee2mqtt | `z2m:` (+ `key:` or `type: trv`) | Commands go to `<name>/set`; `get: true` requests the state at startup |
| Home Assistant | `ha:` | Through HA's `mqtt_statestream` |

An entity can have more than one source. That is useful for devices that only publish changes
and don't retain them: add an `ha:` source next to the direct `topic:`, and the retained
statestream copy gives the controller a valid state right after a restart.

## Requirements

- Python 3.9 or newer
- `paho-mqtt` 2.x and `PyYAML`
- An MQTT broker
- Optional: Home Assistant with the MQTT integration

## Installation

```sh
sudo useradd --system --home /opt/cv_control cv_control
sudo mkdir -p /opt/cv_control /etc/cv_control
sudo cp cv_control.py /opt/cv_control/
sudo cp config.minimal.yaml /etc/cv_control/config.yaml     # or config.yaml as a full example
sudo python3 -m venv /opt/cv_control/venv
sudo /opt/cv_control/venv/bin/pip install paho-mqtt pyyaml
```

## Configuration

Examples:

- `config.minimal.yaml`: a heat pump with one thermostat zone and radiator fans. Start here.
- `config.yaml`: a complete setup (Daikin hybrid through P1P2MQTT, a zone controller, rooms with
  TRVs, fans and floor heating valves). Every option is documented in its comments.
- `cv_control_ha_package.yaml`: the Home Assistant side of that setup (must-heat inputs, fan
  rules, heating/cooling changeover, Daikin room setpoint).

The config has three parts:

1. `mqtt`: broker and base topics.
2. `entities`: every input and output, with its MQTT source(s), payload mapping and commands.
   Binary entities must be mapped to `'on'`/`'off'`, the heat pump mode to `'heat'`/`'cool'`.
3. The logic sections (`heatpump`, `primary_zone`, `secondary_zone`, `rooms`, ...), which refer to
   entities by name.

Rooms group everything that belongs to one room: its must-heat input, any number of TRVs, floor
heating valves and radiator fans. Room devices can be defined inline instead of under `entities`:

```yaml
rooms:
  - name: office
    must_heat: {ha: binary_sensor.office_must_heat}
    trvs:
      - {z2m: Office Radiator Left, load: 400}
      - {z2m: Office Radiator Right, load: 300}
    secondary: [trv]
    fans:
      switches:
        - {z2m: Office Radiator Fans Left, child_lock: true}
        - {z2m: Office Radiator Fans Right, child_lock: true}
      window: '07:00-19:00'
```

Things to know:

- **Quote** `'on'`, `'off'`, `'ON'`, `'yes'` and numeric payloads like `'1'`. Unquoted, YAML turns
  them into booleans and numbers.
- Durations are seconds or strings like `'45s'`, `'30m'`, `'1h30m'`. Time windows are
  `'HH:MM-HH:MM'` and may wrap around midnight.
- Setpoints can be a number or the name of an entity (e.g. an HA `input_number`).
- `min_temperature: {temperature: 16.5, release: 17.0}` on a room makes it must-heat while its coldest
  TRV is below `temperature`, until the must-heat input is off and the room is above `release`.
- zigbee2mqtt devices follow `<z2m_base>/<name>/availability` (enable availability in z2m): an offline
  TRV no longer counts as heating (demand, load, fans) and its temperature as unknown (no force).
- `trv_stale_after: 2h` (per TRV: `stale_after`): a TRV that sent no message for this long counts as
  unavailable too, because z2m only marks battery devices offline after its passive timeout (hours).
  Choose it above the longest gap between your TRV reports.
- An HA entity id can only be used by one entity: define a shared input (e.g. one `input_boolean`
  for two rooms) once under `entities` and refer to it by name.
- At startup the config is checked for references to undefined entities or rooms.

### Home Assistant inputs

For `ha:` entities, enable `mqtt_statestream` in HA. The controller prints the exact config:

```sh
/opt/cv_control/venv/bin/python /opt/cv_control/cv_control.py /etc/cv_control/config.yaml --statestream
```

Paste the output into HA's `configuration.yaml` and restart HA.

## Testing

Run with `--dryrun` or `DRY_RUN=1` (or `dry_run: true` in the config). Commands are logged instead of sent;
reading devices, zigbee2mqtt state requests and the CV Control entities in HA still work. This
lets you run the controller next to your existing automations and compare its decisions.

```sh
DRY_RUN=1 /opt/cv_control/venv/bin/python /opt/cv_control/cv_control.py /etc/cv_control/config.yaml
```

The controller waits until the heat pump mode, heating state, presence and zone temperature are
known before it does anything, and logs which ones are still missing.

## Running as a service

```sh
sudo cp cv_control.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now cv_control
journalctl -u cv_control -f
```

When switching over from Home Assistant, disable the automations, template helpers and
thermostats that drove the same outputs **at the same time**, otherwise two controllers fight
over the same devices.

## Failure behavior

- `<publish_base>/status` is `online` while running and `offline` (MQTT Last Will) when the
  process or its connection dies. Use it in HA for a notification.
- When the controller stops, all outputs keep their last state. Check that this is acceptable for
  your setup. TRVs keep working on their own setpoints, which are set outside the controller.
- Inputs from Home Assistant are retained; when HA is down the controller keeps using the last
  known values.
- Internal timers and hysteresis states are not persisted. After a restart they start
  conservatively: last-changed times of unknown inputs count as "just changed", so minimum cycle
  times and hold times start over.

## Limitations

- One heat pump, one primary and one secondary zone.
- The controller does not set TRV setpoints or schedules; it only reads the TRVs.
- Room temperatures come from TRVs or separate sensors; there is no weather compensation in the
  controller itself (leave that to the heat pump).
- TRV support assumes the zigbee2mqtt climate properties (`system_mode`, a setpoint,
  `local_temperature`, optionally `running_state`); the property names are configurable.
