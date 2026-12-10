#!/usr/bin/env python3
"""Replay an MQTT capture (mosquitto_sub -v output) through cv_control in dry-run mode."""
import os
import sys

os.environ['DRY_RUN'] = '1'
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import cv_control as c

config = sys.argv[1] if len(sys.argv) > 1 else 'config.yaml'
dump = sys.argv[2] if len(sys.argv) > 2 else 'ha/mqtt_dump.txt'
c.load_config(config)


class FakeClient:
    def publish(self, *args, **kwargs):
        pass


c.mqtt_client = FakeClient()
for line in open(dump, encoding='utf-8', errors='replace'):
    line = line.rstrip('\n')
    i = line.find(' {')     # zigbee2mqtt friendly names contain spaces
    if i < 0:
        i = line.find(' ')
    if i > 0:
        c.handle_message(line[:i], line[i + 1:])

# values that are normally retained by HA mqtt_statestream
for e, v in {'binary_sensor/presence_not_away': 'on', 'input_number/woonkamer_heating_setpoint': '20.0',
             'select/hc_mode_heating_cooling_auto': 'Heating', 'binary_sensor/hc_mode_climate_heating': 'on',
             'binary_sensor/hc_mode_circulation_pump': 'on', 'sensor/leaving_water_average': '36.0'}.items():
    c.handle_message(f'{c.config["mqtt"].get("statestream_base", "hass")}/{e}/state', v)

print('missing:', [e for e in c.get_required_entities() if c.get_state(e) in c.UNAVAILABLE_STATES])
c.control()
c.control()
for k, v in sorted(c.internal_values.items()):
    print(f'{k:35} {v}')
