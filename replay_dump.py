#!/usr/bin/env python3

""" cv_control - Replay an MQTT capture (mosquitto_sub -v output) through cv_control in dry-run mode """
# (C) Copyright 2026 Arno van Amersfoort
#
# Written by        : ing. Arno van Amersfoort
# Dependencies      : cv_control
# Python Version    : 3
# Initial date      : November 24, 2026
# Last Modified     : November 30, 2026

import os
import sys

os.environ["DRY_RUN"] = "1"
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import cv_control

# Values that are normally retained by HA mqtt_statestream
STATESTREAM_VALUES = {"binary_sensor/presence_not_away": "on",
                      "input_number/woonkamer_heating_setpoint": "20.0",
                      "select/hc_mode_heating_cooling_auto": "Heating",
                      "binary_sensor/hc_mode_climate_heating": "on",
                      "binary_sensor/hc_mode_circulation_pump": "on",
                      "sensor/leaving_water_average": "36.0"}

class FakeClient(object):
  """ MQTT client that publishes nothing """
  def publish(self, *args, **kwargs):
    """ Publish (ignored) """


def main(argv):
  """ Main program """
  if argv:
    config_file_name = argv[0]
  else:
    config_file_name = "config.yaml"

  if len(argv) > 1:
    dump_file_name = argv[1]
  else:
    dump_file_name = "ha/mqtt_dump.txt"

  cv_control.load_config(config_file_name)
  cv_control.mqtt_client = FakeClient()

  with open(dump_file_name, encoding="utf-8", errors="replace") as dump_file:
    for line in dump_file:
      line = line.rstrip("\n")

      # zigbee2mqtt friendly names contain spaces
      split_pos = line.find(" {")
      if split_pos < 0:
        split_pos = line.find(" ")

      if split_pos > 0:
        cv_control.handle_message(line[:split_pos], line[split_pos + 1:])

  statestream_base = cv_control.config["mqtt"].get("statestream_base", "hass")
  for entity, value in STATESTREAM_VALUES.items():
    cv_control.handle_message(f"{statestream_base}/{entity}/state", value)

  missing = [entity for entity in cv_control.get_required_entities()
             if cv_control.get_state(entity) in cv_control.UNAVAILABLE_STATES]
  print("missing:", missing)

  cv_control.control()
  cv_control.control()
  for name, value in sorted(cv_control.internal_values.items()):
    print(f"{name:35} {value}")


#######################
# Program entry point #
#######################
if __name__ == "__main__":
  main(sys.argv[1:])
