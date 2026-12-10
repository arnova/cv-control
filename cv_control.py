#!/usr/bin/env python3

""" cv_control - MQTT Heating/Cooling Zone Controller """
# (C) Copyright 2026 Arno van Amersfoort
#
# Written by        : ing. Arno van Amersfoort
# Dependencies      : paho-mqtt (2.x), PyYAML
# Python Version    : 3
# Initial date      : November 24, 2026
# Last Modified     : December 10, 2026
# Description       : MQTT controller for the heating/cooling zones of a heat pump system: a primary
#                     zone thermostat, a secondary (radiator) zone that is enabled by room demand and
#                     load, floor heating room valves with their own thermostat, and radiator fans.
#
#                     Comfort decisions (schedules, TRV setpoints, presence rules) stay in Home Assistant
#                     or wherever you like; the controller reads them as entities. Everything house
#                     specific (MQTT topics, devices, rooms) lives in a YAML config file, see
#                     config.minimal.yaml and config.yaml.

import os
import re
import sys
import json
import time
import getopt
import datetime
import threading

import yaml
import paho.mqtt.client as mqtt

MY_VERSION = "0.11"

# Config file used when none is specified on the command line
DEFAULT_CONFIG_FILE = "config.yaml"

# Default MQTT base topics
DEFAULT_Z2M_BASE = "zigbee2mqtt"
DEFAULT_PUBLISH_BASE = "cv_control"

# Entity states that mean we don't know the actual state
UNAVAILABLE_STATES = ("unavailable", "unknown")

# Minimum time in seconds before an unchanged switch command is sent again
SWITCH_RESEND = 15

# Time in seconds to wait for retained messages (and for answers to z2m state requests) at startup
STARTUP_WAIT = 5

# Interval in seconds for the "waiting for" log line while required entities are missing
MISSING_LOG_INTERVAL = 60

# Binding for the child lock entity that is created for a z2m device with "child_lock: true"
CHILD_LOCK_BINDING = {"key": "child_lock", "map": {"LOCK": "on", "UNLOCK": "off"},
                      "payload_on": "LOCK", "payload_off": "UNLOCK"}

config = {}                 # Config file
entities = {}               # Entity name -> binding (from config["entities"] and rooms)
topic_entities = {}         # State topic -> [entity]
availability_entities = {}  # Availability topic -> [entity]
ha_entities = {}            # HA entity id -> entity (statestream)
z2m_entities = {}           # zigbee2mqtt friendly name -> [entity]
states = {}                 # Entity -> {"state", "attributes", "last_changed", "available"}
memory = {}                 # Internal state (latches, hysteresis, ...)
changes = {}                # Name -> (value, timestamp of last change) for internal values
last_commands = {}          # Entity -> (payload, timestamp)
internal_values = {}        # Internal values published to HA
published_values = {}       # Internal value name -> last published payload
warned_keys = set()
stale_entities = set()      # TRVs that sent no message for stale_after
state_lock = threading.Lock()
mqtt_client = None
dry_run = False


def show_version():
  """ Show program version """
  print(f"cv_control v{MY_VERSION} - (C) 2026 Arno van Amersfoort")
  print("")


def show_help():
  """ Show help """
  print("Usage: cv_control.py [ options ] [ config_file ]")
  print("")
  print("[ config_file ]     - YAML config file to use (default: config.yaml)")
  print("Options:")
  print("--help|-h           - Show (this) help screen")
  print("--version           - Show program version")
  print("--statestream       - Print the mqtt_statestream config Home Assistant needs and exit")
  print("--dryrun            - Log device commands instead of sending them (same as DRY_RUN=1)")
  print("")


###########
# Helpers #
###########
def now():
  """ Current time in seconds """
  return time.time()


def log(line):
  """ Print line with timestamp to stdout """
  print(f"{datetime.datetime.now():%Y-%m-%d %H:%M:%S} {line}", flush=True)


def warn_once(key, line):
  """ Log warning, only the first time for key """
  if key not in warned_keys:
    warned_keys.add(key)
    log("WARNING: " + line)


def clamp(value, min_value, max_value):
  """ Clamp value to min/max """
  return min(max(value, min_value), max_value)


def is_available(entity):
  """ Return whether entity is known and available. A TRV also counts as unavailable when it sent no
      message for stale_after (or the global trv_stale_after) """
  entity_state = states.get(entity)
  if not entity_state or not entity_state["available"]:
    return False

  binding = entities.get(entity, {})
  stale_after = parse_duration(binding.get("stale_after", config.get("trv_stale_after")))
  if binding.get("type") != "trv" or not stale_after or "last_message" not in entity_state:
    return True

  silent = now() - entity_state["last_message"]
  if silent > stale_after and entity not in stale_entities:
    stale_entities.add(entity)
    log(f"{entity} stale (no message for {silent / 60:.0f} min)")
  elif silent <= stale_after and entity in stale_entities:
    stale_entities.discard(entity)
    log(f"{entity} reporting again")
  return entity not in stale_entities


def get_state(entity):
  """ Get entity state ("unavailable" when unknown or not available) """
  if is_available(entity):
    return states[entity]["state"]
  return "unavailable"


def is_on(entity):
  """ Return whether entity is on """
  return get_state(entity) == "on"


def get_float(entity, default=0.0):
  """ Get entity state as float. Returns default when conversion fails """
  try:
    return float(get_state(entity))
  except ValueError:
    return default


def get_attribute(entity, name, default=None):
  """ Get entity attribute (default when unknown or not available) """
  if is_available(entity):
    return states[entity]["attributes"].get(name, default)
  return default


def get_attribute_float(entity, name, default=0.0):
  """ Get entity attribute as float. Returns default when conversion fails """
  try:
    return float(get_attribute(entity, name))
  except (TypeError, ValueError):
    return default


def get_temperature(entity, default):
  """ Get temperature of a sensor, or the current temperature of a TRV """
  if entities.get(entity, {}).get("type") == "trv":
    return get_attribute_float(entity, "current_temperature", default)
  return get_float(entity, default)


def get_number(value, default):
  """ Get config value that is either a number or an entity name """
  if value is None:
    return default

  if isinstance(value, (int, float)):
    return float(value)

  if value in entities:
    return get_float(value, default)

  return float(value)


def get_age(entity):
  """ Get seconds since last state change of entity (0 if unknown = "just changed") """
  if entity in states:
    return now() - states[entity]["last_changed"]
  return 0.0


def parse_duration(duration):
  """ Parse duration: number of seconds or a string like "45s", "30m", "1h30m" """
  if not duration:
    return 0.0

  if isinstance(duration, (int, float)):
    return float(duration)

  seconds = 0
  for count, unit in re.findall(r"(\d+)\s*([hms])", duration):
    seconds += int(count) * {"h": 3600, "m": 60, "s": 1}[unit]
  return float(seconds)


def in_time_window(window):
  """ Return whether current time is in window "HH:MM-HH:MM" (inclusive, may wrap midnight).
      No window = always """
  if not window:
    return True

  start_time, end_time = window.split("-")
  time_str = datetime.datetime.now().strftime("%H:%M")
  if start_time <= end_time:
    return start_time <= time_str <= end_time

  # Window wraps midnight
  return time_str >= start_time or time_str <= end_time


def track_change(name, value):
  """ Store value and the time it last changed """
  if name not in changes or changes[name][0] != value:
    changes[name] = (value, now())
  return value


def is_off_for(name, seconds):
  """ Return whether tracked value has been False for at least seconds """
  value, timestamp = changes.get(name, (None, now()))
  return value is False and now() - timestamp >= seconds


def hysteresis(name, set_condition, reset_condition):
  """ True if set_condition, False if reset_condition, else keep the previous state """
  if set_condition:
    memory[name] = True
  elif reset_condition:
    memory[name] = False
  return memory.get(name, False)


def delay_off(name, raw_value, seconds):
  """ On immediately, off after raw_value has been off for seconds """
  track_change(name + "_raw", raw_value)
  if raw_value:
    memory[name] = True
  elif is_off_for(name + "_raw", seconds):
    memory[name] = False
  return track_change(name, memory.get(name, False))


##############
# MQTT input #
##############
def update_state(entity, state=None, **attributes):
  """ Update entity state and/or attributes """
  entity_state = states.setdefault(entity, {"state": "unavailable", "attributes": {}, "last_changed": now(),
                                            "available": True})
  if state is not None and state != entity_state["state"]:
    entity_state["state"] = state
    entity_state["last_changed"] = now()
  entity_state["attributes"].update(attributes)


def map_value(entity, value):
  """ Map received value with the entity's map (if any) """
  return entities[entity].get("map", {}).get(str(value), str(value))


def handle_message(topic, payload):
  """ Handle received MQTT message """
  mqtt_config = config["mqtt"]

  # Home Assistant mqtt_statestream: <base>/<domain>/<object_id>/<state or attribute>
  statestream_base = mqtt_config.get("statestream_base")
  if statestream_base and topic.startswith(statestream_base + "/"):
    parts = topic[len(statestream_base) + 1:].split("/")
    if len(parts) != 3:
      return

    entity = ha_entities.get(f"{parts[0]}.{parts[1]}")
    field = parts[2]
    if not entity:
      return

    if field == "state":
      update_state(entity, map_value(entity, payload))
    elif field == "last_changed" and entity in states:
      states[entity]["last_changed"] = datetime.datetime.fromisoformat(payload.strip('"')).timestamp()
    elif field != "last_updated":
      try:
        value = json.loads(payload)
      except ValueError:
        value = payload
      update_state(entity, **{field: value})
    return

  # zigbee2mqtt sends availability as {"state": "online"}
  if topic in availability_entities and payload.startswith("{"):
    payload = json.loads(payload).get("state", "")

  for entity in availability_entities.get(topic, []):
    states.setdefault(entity, {"state": "unavailable", "attributes": {}, "last_changed": now(), "available": True})
    states[entity]["available"] = payload == entities[entity].get("payload_available", "online")

  for entity in topic_entities.get(topic, []):
    if "json" in entities[entity]:
      value = json.loads(payload).get(entities[entity]["json"])
    else:
      value = payload
    update_state(entity, map_value(entity, value))

  # zigbee2mqtt: <base>/<friendly name> with a JSON payload
  z2m_base = mqtt_config.get("z2m_base", DEFAULT_Z2M_BASE) + "/"
  if not topic.startswith(z2m_base) or not payload.startswith("{") or topic[len(z2m_base):] not in z2m_entities:
    return

  data = json.loads(payload)
  for entity in z2m_entities[topic[len(z2m_base):]]:
    binding = entities[entity]
    if binding.get("type") == "trv":
      mode_key = binding.get("mode_key", "system_mode")
      temperature_key = binding.get("temperature_key", "local_temperature")
      setpoint_key = binding.get("setpoint_key", "occupied_heating_setpoint")
      running_key = binding.get("running_key", "running_state")
      if mode_key in data:
        update_state(entity, data[mode_key])
      if temperature_key in data:
        update_state(entity, current_temperature=data[temperature_key])
      if setpoint_key in data:
        update_state(entity, temperature=data[setpoint_key])
      if running_key in data:
        if data[running_key] == "heat":
          update_state(entity, hvac_action="heating")
        else:
          update_state(entity, hvac_action="idle")

      # Time of the last message, for the stale check (see is_available)
      update_state(entity)
      states[entity]["last_message"] = now()
    elif binding.get("key", "state") in data:
      update_state(entity, map_value(entity, data[binding.get("key", "state")]))


def on_message(client, userdata, msg):
  """ MQTT message callback """
  with state_lock:
    try:
      handle_message(msg.topic, msg.payload.decode(errors="replace"))
    except Exception as exc:
      log(f"bad message on {msg.topic}: {exc!r}")


def on_connect(client, userdata, flags, reason_code, properties):
  """ MQTT connect callback: subscribe to all topics we need """
  log(f"MQTT connected ({reason_code})")
  mqtt_config = config["mqtt"]
  z2m_base = mqtt_config.get("z2m_base", DEFAULT_Z2M_BASE)

  topics = set(topic_entities) | set(availability_entities)
  for friendly_name in z2m_entities:
    topics.add(f"{z2m_base}/{friendly_name}")
  if mqtt_config.get("statestream_base"):
    topics.add(mqtt_config["statestream_base"] + "/#")

  client.subscribe([(topic, 0) for topic in sorted(topics)])
  client.publish(f"{mqtt_config.get('publish_base', DEFAULT_PUBLISH_BASE)}/status", "online", retain=True)

  # Republish all internal values (and their discovery config)
  published_values.clear()


###############
# MQTT output #
###############
def publish_command(key, topic, payload, resend, retain=False):
  """ Publish command, unless the same payload was sent less than resend seconds ago """
  previous = last_commands.get(key)
  if previous and previous[0] == payload and now() - previous[1] < resend:
    return

  last_commands[key] = (payload, now())
  log(f"{'[dry] ' if dry_run else ''}{topic} {payload}")
  if not dry_run:
    mqtt_client.publish(topic, payload, qos=1, retain=retain)


def send_command(entity, value, resend):
  """ Send command (value) to entity """
  binding = entities[entity]
  if "z2m" in binding:
    topic = f"{config['mqtt'].get('z2m_base', DEFAULT_Z2M_BASE)}/{binding['z2m']}/set"
    if isinstance(value, dict):
      payload = json.dumps(value)
    else:
      payload = json.dumps({binding.get("key", "state"): value})
  elif "command_topic" in binding:
    topic = binding["command_topic"]
    payload = str(value)
  else:
    warn_once(entity, f"{entity} has no command_topic")
    return

  publish_command(entity, topic, payload, binding.get("resend", resend), binding.get("retain", False))


def set_switch(entity, want_on):
  """ Switch entity on/off when its state differs (and is known) """
  if not entity or get_state(entity) in UNAVAILABLE_STATES or is_on(entity) == want_on:
    return

  if want_on:
    send_command(entity, entities[entity].get("payload_on", "ON"), SWITCH_RESEND)
  else:
    send_command(entity, entities[entity].get("payload_off", "OFF"), SWITCH_RESEND)


def publish_internal_values():
  """ Publish internal values (with HA discovery config) when changed """
  mqtt_config = config["mqtt"]
  publish_base = mqtt_config.get("publish_base", DEFAULT_PUBLISH_BASE)
  for name, value in internal_values.items():
    is_sensor = not isinstance(value, bool)
    if name not in published_values:
      if is_sensor:
        component = "sensor"
      else:
        component = "binary_sensor"

      discovery = {"name": name.replace("_", " ").capitalize(),
                   "unique_id": f"{publish_base}_{name}",
                   "default_entity_id": f"{component}.{publish_base}_{name}",
                   "state_topic": f"{publish_base}/{name}",
                   "availability_topic": f"{publish_base}/status",
                   "device": {"identifiers": [publish_base], "name": mqtt_config.get("device_name", "CV Control")}}
      if not is_sensor:
        discovery.update(payload_on="on", payload_off="off")

      discovery_prefix = mqtt_config.get("discovery_prefix", "homeassistant")
      mqtt_client.publish(f"{discovery_prefix}/{component}/{publish_base}/{name}/config", json.dumps(discovery),
                          retain=True)

    if is_sensor:
      payload = str(value)
    elif value:
      payload = "on"
    else:
      payload = "off"

    if published_values.get(name) != payload:
      published_values[name] = payload
      mqtt_client.publish(f"{publish_base}/{name}", payload, retain=True)


#################
# Control logic #
#################
def vvw_thermostat(room_name, vvw_config, must_heat, trv, mode):
  """ Floor heating (VVW) room thermostat. Returns whether the room valve(s) should be open """
  day = in_time_window(vvw_config.get("day")) or must_heat
  local_temperature = get_temperature(vvw_config.get("temperature", trv), 21)
  mode_config = vvw_config.get(mode)

  diff = 0.0
  if mode_config:
    if day:
      target = get_number(mode_config.get("day"), 20)
    else:
      target = get_number(mode_config.get("night"), 16)

    # While heating during the day, stay at least trv_offset above the TRV setpoint
    if mode == "heat" and day and trv and "trv_offset" in mode_config:
      target = max(target, get_attribute_float(trv, "temperature", 0) + mode_config["trv_offset"])

    if mode == "heat":
      diff = local_temperature - target
    else:
      diff = target - local_temperature

  return hysteresis(room_name + "_vvw", diff <= -vvw_config.get("hysteresis", 0.5), diff >= 0.0)


def control():
  """ Compute the desired output states and switch outputs that differ """
  heatpump = config["heatpump"]
  if config.get("presence"):
    away = not is_on(config["presence"])
  else:
    away = False

  mode = get_state(heatpump["mode"])
  if mode not in ("heat", "cool"):
    mode = "off"

  defrost = is_on(heatpump.get("defrost"))
  power_heatpump = get_float(heatpump.get("power_heatpump"), 0)
  power_boiler = get_float(heatpump.get("power_boiler"), 0)
  pump_off = get_state(heatpump.get("pump")) == "off"
  active_power = heatpump.get("active_power", 100)
  active_delay_off = parse_duration(heatpump.get("active_delay_off", "10m"))

  # Heating/cooling active (heat pump actually delivering). Stays active while the pump runs
  raw_active = is_on(heatpump["heating"]) and (power_heatpump > active_power or power_boiler > active_power)
  heating_active = delay_off("heating_active",
                             raw_active or (not pump_off and memory.get("heating_active", False)),
                             active_delay_off)
  raw_active = is_on(heatpump.get("cooling")) and power_heatpump < -active_power
  cooling_active = delay_off("cooling_active",
                             raw_active or (not pump_off and memory.get("cooling_active", False)),
                             active_delay_off)
  internal_values.update(heating_active=heating_active, cooling_active=cooling_active)

  # Primary zone thermostat (like HA's generic_thermostat)
  primary_zone = config.get("primary_zone")
  heating_setpoint = None
  if primary_zone:
    zone_switch = primary_zone["switch"]
    room_temperature = get_float(primary_zone["temperature"], None)
    heating_config = primary_zone.get("heating", {})
    cooling_config = primary_zone.get("cooling", {})

    if away:
      heating_setpoint = heating_config.get("away", 18)
      cooling_setpoint = cooling_config.get("away", 30)
    else:
      heating_setpoint = get_number(heating_config.get("setpoint"), 18)
      cooling_setpoint = get_number(cooling_config.get("setpoint"), 30)
    heating_setpoint = clamp(heating_setpoint, heating_config.get("min", 5), heating_config.get("max", 30))
    cooling_setpoint = clamp(cooling_setpoint, cooling_config.get("min", 5), cooling_config.get("max", 35))

    # Start with the actual switch state
    if "primary_demand" not in changes:
      changes["primary_demand"] = (is_on(zone_switch), now() - get_age(zone_switch))
    demand, changed_time = changes["primary_demand"]

    if mode == "heat":
      zone_config = heating_config
    elif mode == "cool":
      zone_config = cooling_config
    else:
      zone_config = None

    if not zone_config:
      demand = False
    elif room_temperature is not None and now() - changed_time >= parse_duration(zone_config.get("min_cycle")):
      cold_tolerance = zone_config.get("cold_tolerance", 0.5)
      hot_tolerance = zone_config.get("hot_tolerance", 0)
      if mode == "heat":
        if demand:
          demand = room_temperature < heating_setpoint + hot_tolerance
        else:
          demand = room_temperature <= heating_setpoint - cold_tolerance
      else:
        if demand:
          demand = room_temperature > cooling_setpoint - cold_tolerance
        else:
          demand = room_temperature >= cooling_setpoint + hot_tolerance
    track_change("primary_demand", demand)

    # Cooling: optionally also open the primary zone while the secondary zone is on
    follow_secondary = (mode == "cool" and bool(cooling_config.get("follow_secondary"))
                        and is_on(config.get("secondary_zone", {}).get("enable")))

    only_when = primary_zone.get("only_when")
    if not only_when or get_state(only_when["entity"]) == str(only_when["value"]):
      set_switch(zone_switch, demand or follow_secondary)

    internal_values.update(primary_demand=demand, heating_setpoint=heating_setpoint,
                           cooling_setpoint=cooling_setpoint)

  # Rooms: must-heat (input), TRV heating, VVW thermostat
  rooms = config.get("rooms", [])
  room_states = {}
  for room in rooms:
    room_name = room["name"]
    trvs = room["trvs"]
    room_state = room_states[room_name] = {}
    room_state["heating_trvs"] = [trv for trv in trvs if get_attribute(trv, "hvac_action") == "heating"]
    room_state["radiator"] = track_change(room_name + "_rad", bool(room_state["heating_trvs"]))

    if room.get("must_heat"):
      room_state["must_heat"] = is_on(room["must_heat"])
    else:
      room_state["must_heat"] = True

    # Cold room: must-heat (with hysteresis) also while the coldest TRV is below min_temperature,
    # until the input is off and the room is above the release temperature
    min_config = room.get("min_temperature")
    if min_config:
      temperatures = [get_attribute_float(trv, "current_temperature", None) for trv in trvs]
      temperatures = [temperature for temperature in temperatures if temperature is not None]
      coldest = None
      if temperatures:
        coldest = min(temperatures)
      input_on = is_on(room.get("must_heat"))
      room_state["must_heat"] = hysteresis(
        room_name + "_must_heat",
        input_on or (coldest is not None and coldest < min_config["temperature"]),
        not input_on and coldest is not None
        and coldest > min_config.get("release", min_config["temperature"]))
      internal_values[room_name + "_must_heat"] = room_state["must_heat"]

    if room.get("vvw"):
      if trvs:
        first_trv = trvs[0]
      else:
        first_trv = None
      room_state["vvw"] = vvw_thermostat(room_name, room["vvw"], is_on(room.get("must_heat")), first_trv, mode)
      internal_values[room_name + "_vvw"] = room_state["vvw"]
    else:
      room_state["vvw"] = False

  # Secondary zone
  secondary_zone = config.get("secondary_zone")
  if secondary_zone:
    need = False
    load = secondary_zone.get("base_load", 0)
    for room in rooms:
      room_state = room_states[room["name"]]
      load += sum(entities[trv].get("load", 0) for trv in room_state["heating_trvs"])
      load += sum(entities[valve].get("load", 0) for valve in room.get("vvw", {}).get("valves", []) if is_on(valve))

      # Room needs the secondary zone when must-heat and one of its secondary sources is active
      if room.get("secondary") and room_state["must_heat"]:
        for source in room["secondary"]:
          if source == "trv":
            source_active = room_state["radiator"]
          elif source == "vvw":
            source_active = room_state["vvw"]
          else:
            source_active = is_on(source)

          if source_active:
            need = True

    # Nobody home: no demand (the zone is then released through the normal minimum times)
    if away:
      need = False

    # Startup: continue from the actual zone switch state
    if "secondary_must" not in changes:
      memory["secondary_must"] = is_on(secondary_zone["enable"])
      changes["secondary_must"] = (memory["secondary_must"], now() - get_age(secondary_zone["enable"]))

    # Load hysteresis with minimum on/off times, measured from the last change of the zone decision.
    # Switching the zone can briefly interrupt the compressor: on_after limits that to once per period,
    # unless the compressor has been unchanged (long run or long rest) for on_after as well. With the
    # compressor off (idle, or a hybrid boiler heating) the zone may switch off sooner
    secondary_age = now() - changes["secondary_must"][1]
    compressor = heatpump.get("compressor")
    on_after = parse_duration(secondary_zone.get("on_after", "63m"))
    set_condition = (need and load >= secondary_zone.get("on_load", 0)
                     and (secondary_age > on_after or (compressor and get_age(compressor) > on_after)))
    reset_condition = ((not need or load < secondary_zone.get("off_load", 0))
                       and (secondary_age > parse_duration(secondary_zone.get("off_after", "31m"))
                            or (get_state(compressor) == "off"
                                and secondary_age > parse_duration(secondary_zone.get("off_after_compressor_off",
                                                                                      "10m")))))
    secondary_must = track_change("secondary_must", hysteresis("secondary_must", set_condition, reset_condition))

    # Force, with hysteresis: each threshold has a value to start forcing and one to keep forcing
    force_config = secondary_zone.get("force", {})
    force_was_on = memory.get("secondary_force", False)

    # Rooms with "force": must-heat and a TRV below its setpoint
    if force_was_on:
      margin = force_config.get("release_margin", 0)
    else:
      margin = force_config.get("margin", 0.5)

    room_force = False
    for room in rooms:
      if room.get("force") and room_states[room["name"]]["must_heat"]:
        for trv in room["trvs"]:
          if get_attribute_float(trv, "current_temperature", 99) < get_attribute_float(trv, "temperature", 0) - margin:
            room_force = True

    # All TRVs in the "all_below" rooms below a temperature
    all_below_config = force_config.get("all_below")
    all_below = False
    if all_below_config:
      if force_was_on:
        limit = all_below_config.get("release", all_below_config["temperature"])
      else:
        limit = all_below_config["temperature"]

      all_below = True
      for room in rooms:
        if room["name"] in all_below_config["rooms"]:
          for trv in room["trvs"]:
            if get_attribute_float(trv, "current_temperature", 99) >= limit:
              all_below = False

    # No force while the primary zone itself needs heat
    if force_was_on:
      primary_margin = force_config.get("primary", {}).get("active", {}).get("margin", 0.5)
    else:
      primary_margin = force_config.get("primary", {}).get("start", {}).get("margin", 0.5)

    primary_must_heat = False
    if heating_setpoint is not None:
      primary_temperature = get_float(primary_zone["temperature"], None)
      primary_must_heat = primary_temperature is None or primary_temperature < heating_setpoint - primary_margin

    secondary_force = (room_force or all_below or is_on(force_config.get("input"))) and not primary_must_heat
    memory["secondary_force"] = secondary_force and secondary_must

    zone_enable = not away and secondary_must
    set_switch(secondary_zone["enable"], zone_enable)
    set_switch(force_config.get("switch"), zone_enable and secondary_force and is_on(secondary_zone["enable"]))
    internal_values.update(secondary_zone_load=load, secondary_zone_must_enable=secondary_must,
                           secondary_zone_force=secondary_force)

  # Room outputs: VVW valve, radiator fans, child locks
  for room in rooms:
    room_name = room["name"]
    room_state = room_states[room_name]

    vvw_config = room.get("vvw")
    if vvw_config:
      want_on = (room_state["vvw"] and (heating_active or not vvw_config.get("requires_heating_active"))
                 and (not away or not vvw_config.get("requires_presence")))
      for valve in vvw_config["valves"]:
        set_switch(valve, want_on)

    fan_config = room.get("fans")
    if fan_config:
      stop_after = parse_duration(fan_config.get("stop_after", "45m"))
      alive = (in_time_window(fan_config.get("window")) and not is_off_for("heating_active", stop_after)
               and not is_off_for(room_name + "_rad", stop_after))
      run = hysteresis(room_name + "_fans", alive and heating_active and room_state["radiator"], not alive)
      want_on = (run and not (defrost and fan_config.get("stop_on_defrost", True))
                 and (not fan_config.get("enable") or is_on(fan_config["enable"])))
      for fan_switch in fan_config["switches"]:
        set_switch(fan_switch, want_on)
      internal_values[room_name + "_fans"] = run

    for child_lock in room["child_locks"]:
      set_switch(child_lock, True)

  # DHW during defrost (hybrid): while enabled (decided outside, e.g. a shower in HA), turn the heat pump
  # off when it defrosts during DHW demand with the boiler at high power; turn it back on when the enable
  # input goes off - only if it was turned off here
  dhw_hack = config.get("dhw_defrost_hack")
  if dhw_hack:
    heatpump_switch = dhw_hack["switch"]
    enabled = is_on(dhw_hack["enable"])
    if (enabled and is_on(heatpump_switch) and is_on(heatpump.get("dhw_demand")) and defrost
        and power_boiler > dhw_hack.get("boiler_power_above", 15000)):
      memory["hp_off_by_hack"] = True
      set_switch(heatpump_switch, False)
    elif memory.get("hp_off_by_hack") and not enabled:
      if is_on(heatpump_switch):
        memory["hp_off_by_hack"] = False
      else:
        set_switch(heatpump_switch, True)
        set_switch(dhw_hack.get("disable_switch"), False)
    internal_values["heatpump_off_by_dhw_hack"] = bool(memory.get("hp_off_by_hack"))

  # Simple hysteresis switches
  for hysteresis_switch in config.get("hysteresis_switches", []):
    value = get_float(hysteresis_switch["sensor"], None)
    if value is None:
      continue

    if value < hysteresis_switch["on_below"]:
      set_switch(hysteresis_switch["switch"], True)
    elif value > hysteresis_switch["off_above"]:
      set_switch(hysteresis_switch["switch"], False)


##########
# Config #
##########
def normalize_value(value):
  """ YAML turns unquoted on/off/yes/no into booleans: convert back to "on"/"off" """
  if value is True:
    return "on"
  if value is False:
    return "off"
  return str(value)


def register_entity(reference, name, **defaults):
  """ Entity reference: a name from "entities", or an inline definition that is registered as name """
  if isinstance(reference, dict):
    entities[name] = {**defaults, **reference}
    return name
  return reference


def check_references(node, path, names):
  """ Warn about strings in the config that look like an entity name but aren't defined """
  if isinstance(node, dict):
    for key, value in node.items():
      if key != "name":
        check_references(value, f"{path}.{key}", names)
  elif isinstance(node, list):
    for index, value in enumerate(node):
      check_references(value, f"{path}[{index}]", names)
  elif isinstance(node, str) and re.fullmatch(r"[a-z][a-z0-9_]*", node) and node not in names:
    log(f"config warning: {path}: \"{node}\" is not a defined entity or room")


def load_config(config_file_name):
  """ Load config file and set up the entities and topic routing """
  global dry_run
  with open(config_file_name, encoding="utf-8") as config_file:
    config.update(yaml.safe_load(config_file))
  dry_run = os.environ.get("DRY_RUN") == "1" or config.get("dry_run", False)

  entities.update(config.get("entities", {}))

  # Register the room devices (inline or by name)
  for room in config.get("rooms", []):
    room_name = room["name"]
    if room.get("must_heat"):
      room["must_heat"] = register_entity(room["must_heat"], f"{room_name}_must_heat")

    room["trvs"] = [register_entity(trv, f"{room_name}_trv{index + 1}", type="trv", get=True)
                    for index, trv in enumerate(room.get("trvs", []))]

    secondary_sources = []
    for index, source in enumerate(room.get("secondary", [])):
      if source in ("trv", "vvw"):
        secondary_sources.append(source)
      else:
        secondary_sources.append(register_entity(source, f"{room_name}_secondary{index + 1}"))
    room["secondary"] = secondary_sources

    devices = list(room["trvs"])
    vvw_config = room.get("vvw")
    if vvw_config:
      vvw_config["valves"] = [register_entity(valve, f"{room_name}_valve{index + 1}", get=True)
                              for index, valve in enumerate(vvw_config.get("valves", []))]
      if "temperature" in vvw_config:
        vvw_config["temperature"] = register_entity(vvw_config["temperature"], f"{room_name}_temperature")

    fan_config = room.get("fans")
    if fan_config:
      fan_config["switches"] = [register_entity(fan_switch, f"{room_name}_fan{index + 1}", get=True)
                                for index, fan_switch in enumerate(fan_config.get("switches", []))]
      if "enable" in fan_config:
        fan_config["enable"] = register_entity(fan_config["enable"], f"{room_name}_fans_enable")
      devices += fan_config["switches"]

    # "child_lock: true" on a zigbee2mqtt TRV or fan: keep its child lock on
    room["child_locks"] = []
    for device in devices:
      binding = entities.get(device, {})
      if binding.get("child_lock") is True and "z2m" in binding:
        entities[device + "_lock"] = {**CHILD_LOCK_BINDING, "z2m": binding["z2m"]}
        room["child_locks"].append(device + "_lock")

  for index, hysteresis_switch in enumerate(config.get("hysteresis_switches", [])):
    hysteresis_switch["switch"] = register_entity(hysteresis_switch["switch"], f"hysteresis{index + 1}_switch")
    hysteresis_switch["sensor"] = register_entity(hysteresis_switch["sensor"], f"hysteresis{index + 1}_sensor")

  # Value maps and topic routing
  for entity, binding in entities.items():
    if "map" in binding:
      binding["map"] = {normalize_value(key): normalize_value(value) for key, value in binding["map"].items()}
    elif "z2m" in binding:
      binding["map"] = {"ON": "on", "OFF": "off"}

    if "topic" in binding:
      topic_entities.setdefault(binding["topic"], []).append(entity)
    # zigbee2mqtt devices: use their availability topic (no messages when availability is disabled in z2m)
    if "z2m" in binding and "availability_topic" not in binding:
      z2m_base = config["mqtt"].get("z2m_base", DEFAULT_Z2M_BASE)
      binding["availability_topic"] = f"{z2m_base}/{binding['z2m']}/availability"
    if "availability_topic" in binding:
      availability_entities.setdefault(binding["availability_topic"], []).append(entity)
    if "z2m" in binding:
      z2m_entities.setdefault(binding["z2m"], []).append(entity)
    if "ha" in binding:
      ha_entities[binding["ha"]] = entity

    if not ({"topic", "z2m", "ha", "command_topic"} & set(binding)):
      log(f"config warning: entity {entity} has no topic, z2m, ha or command_topic")

  names = set(entities) | {room["name"] for room in config.get("rooms", [])} | {"trv", "vvw"}
  for key, value in config.items():
    if key not in ("mqtt", "entities") and not key.startswith("x-"):
      check_references(value, key, names)


def get_required_entities():
  """ Get entities that must be available before we start controlling """
  primary_zone = config.get("primary_zone") or {}
  required = [config["heatpump"]["mode"], config["heatpump"]["heating"], config.get("presence"),
              primary_zone.get("temperature")] + config.get("required", [])
  return [entity for entity in required if entity]


def main(argv):
  """ Main program """
  global mqtt_client, dry_run
  try:
    opts, args = getopt.gnu_getopt(argv, "h", ["help", "version", "statestream", "dryrun"])
  except getopt.GetoptError as err_msg:
    show_version()
    print(f"ERROR: {err_msg}", file=sys.stderr)
    print("", file=sys.stderr)
    show_help()
    sys.exit(1)

  statestream = False
  dryrun_option = False
  for option, _ in opts:
    if option in ("-h", "--help"):
      show_version()
      show_help()
      sys.exit(0)
    elif option == "--version":
      show_version()
      sys.exit(0)
    elif option == "--statestream":
      statestream = True
    elif option == "--dryrun":
      dryrun_option = True

  if len(args) > 1:
    print("ERROR: Can only specify one config file!", file=sys.stderr)
    sys.exit(1)

  if args:
    load_config(args[0])
  else:
    load_config(DEFAULT_CONFIG_FILE)

  if dryrun_option:
    dry_run = True

  # Only print the mqtt_statestream config for HA?
  if statestream:
    print(yaml.dump({"mqtt_statestream": {"base_topic": config["mqtt"].get("statestream_base", "hass"),
                                          "publish_attributes": True,
                                          "publish_timestamps": True,
                                          "include": {"entities": sorted(ha_entities)}}}, sort_keys=False))
    return

  mqtt_config = config["mqtt"]
  publish_base = mqtt_config.get("publish_base", DEFAULT_PUBLISH_BASE)
  z2m_base = mqtt_config.get("z2m_base", DEFAULT_Z2M_BASE)
  log(f"cv_control v{MY_VERSION} started, MQTT={mqtt_config.get('host', 'localhost')}:{mqtt_config.get('port', 1883)}"
      f"{' (DRY RUN)' if dry_run else ''}")

  mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=mqtt_config.get("client_id", "cv_control"))
  if mqtt_config.get("username"):
    mqtt_client.username_pw_set(mqtt_config["username"], mqtt_config.get("password"))
  mqtt_client.will_set(f"{publish_base}/status", "offline", retain=True)
  mqtt_client.on_connect = on_connect
  mqtt_client.on_message = on_message
  mqtt_client.connect(mqtt_config.get("host", "localhost"), mqtt_config.get("port", 1883))
  mqtt_client.loop_start()

  # Wait for retained messages
  time.sleep(STARTUP_WAIT)

  # zigbee2mqtt doesn't retain states: ask for them (read-only, so also in dry run mode)
  for binding in entities.values():
    if binding.get("get") and "z2m" in binding:
      if binding.get("type") == "trv":
        keys = [binding.get("mode_key", "system_mode"), binding.get("running_key", "running_state"),
                binding.get("temperature_key", "local_temperature")]
      else:
        keys = [binding.get("key", "state")]
      mqtt_client.publish(f"{z2m_base}/{binding['z2m']}/get", json.dumps({key: "" for key in keys}))
  time.sleep(STARTUP_WAIT)

  missing_log_time = 0
  while True:
    with state_lock:
      missing = [entity for entity in get_required_entities() if get_state(entity) in UNAVAILABLE_STATES]
      if missing:
        if now() - missing_log_time > MISSING_LOG_INTERVAL:
          missing_log_time = now()
          log(f"waiting for {missing}")
      else:
        try:
          control()
          publish_internal_values()
        except Exception as exc:
          log(f"error: {exc!r}")

    time.sleep(config.get("loop_seconds", 5))


#######################
# Program entry point #
#######################
if __name__ == "__main__":
  main(sys.argv[1:])
