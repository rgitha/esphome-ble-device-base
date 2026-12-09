"""multi_proxy: an ESPHome Bluetooth proxy tuned for many simultaneous connections.

Used together with the patched bluetooth_connection and bluetooth_proxy from
this repo; the multi_proxy.yaml package wires them up.
"""

import esphome.codegen as cg
from esphome.components import (
    binary_sensor,
    esp32,
    number,
    select,
    sensor,
    switch,
    text_sensor,
)
from esphome.components.esp32.const import VARIANT_ESP32
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    DEVICE_CLASS_PROBLEM,
    ENTITY_CATEGORY_CONFIG,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
)

CODEOWNERS = ["@rgitha"]
DEPENDENCIES = ["bluetooth_proxy", "esp32_ble_tracker"]
AUTO_LOAD = ["binary_sensor", "number", "select", "sensor", "switch", "text_sensor"]

CONF_PRESET = "preset"
CONF_SHARED_APP = "high_capacity_gatt_app"
CONF_SLOTS = "slots"
CONF_HOLD_INTERVAL = "hold_interval"
CONF_ADAPTIVE_OPENING_INTERVAL = "adaptive_opening_interval"
CONF_SCAN_WINDOW = "scan_window"
CONF_PRESET_IN_EFFECT = "preset_in_effect"
CONF_SLOTS_IN_EFFECT = "slots_in_effect"
CONF_RESTART_NEEDED = "restart_needed"

PRESETS = [
    "High capacity (9 slots)",
    "Compatible (6 slots)",
    "ESPHome original (3 slots)",
]
MAX_SLOTS = 9

multi_proxy_ns = cg.esphome_ns.namespace("multi_proxy")
MultiProxy = multi_proxy_ns.class_("MultiProxy", cg.Component)
PresetSelect = multi_proxy_ns.class_("PresetSelect", select.Select)
SharedAppSwitch = multi_proxy_ns.class_("SharedAppSwitch", switch.Switch)
SlotsNumber = multi_proxy_ns.class_("SlotsNumber", number.Number)
HoldNumber = multi_proxy_ns.class_("HoldNumber", number.Number)
ScanWindowNumber = multi_proxy_ns.class_("ScanWindowNumber", number.Number)
AdaptiveSwitch = multi_proxy_ns.class_("AdaptiveSwitch", switch.Switch)


def _hidden(name):
    return {"name": name, "disabled_by_default": True}


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MultiProxy),
        cv.Optional(
            CONF_PRESET, default={"name": "Preset BLE Config"}
        ): select.select_schema(
            PresetSelect, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:tune-variant"
        ),
        cv.Optional(
            CONF_SHARED_APP, default=_hidden("High capacity GATT app")
        ): switch.switch_schema(
            SharedAppSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="DISABLED",
            icon="mdi:apps",
        ),
        cv.Optional(CONF_SLOTS, default=_hidden("Slots")): number.number_schema(
            SlotsNumber, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:counter"
        ),
        cv.Optional(
            CONF_HOLD_INTERVAL, default=_hidden("Hold interval")
        ): number.number_schema(
            HoldNumber, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:timer-outline"
        ),
        cv.Optional(
            CONF_ADAPTIVE_OPENING_INTERVAL, default=_hidden("Adaptive opening interval")
        ): switch.switch_schema(
            AdaptiveSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="DISABLED",
            icon="mdi:swap-horizontal",
        ),
        cv.Optional(
            CONF_SCAN_WINDOW, default=_hidden("Scan window")
        ): number.number_schema(
            ScanWindowNumber,
            entity_category=ENTITY_CATEGORY_CONFIG,
            unit_of_measurement="ms",
            icon="mdi:radar",
        ),
        cv.Optional(
            CONF_PRESET_IN_EFFECT, default={"name": "Preset BLE Config in effect"}
        ): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC, icon="mdi:tune-variant"
        ),
        cv.Optional(
            CONF_SLOTS_IN_EFFECT, default={"name": "Slots in effect"}
        ): sensor.sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:counter",
        ),
        cv.Optional(
            CONF_RESTART_NEEDED, default={"name": "Restart needed"}
        ): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_PROBLEM,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:restart-alert",
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add_define("USE_MULTI_PROXY")

    sel = await select.new_select(config[CONF_PRESET], options=PRESETS, fixed_options=True)
    await cg.register_parented(sel, var)
    cg.add(var.set_preset_select(sel))

    shared = await switch.new_switch(config[CONF_SHARED_APP])
    await cg.register_parented(shared, var)
    cg.add(var.set_shared_app_switch(shared))

    slots = await number.new_number(
        config[CONF_SLOTS], min_value=1, max_value=MAX_SLOTS, step=1
    )
    await cg.register_parented(slots, var)
    cg.add(var.set_slots_number(slots))

    hold = await number.new_number(
        config[CONF_HOLD_INTERVAL], min_value=0, max_value=100, step=1
    )
    await cg.register_parented(hold, var)
    cg.add(var.set_hold_number(hold))

    adaptive = await switch.new_switch(config[CONF_ADAPTIVE_OPENING_INTERVAL])
    await cg.register_parented(adaptive, var)
    cg.add(var.set_adaptive_switch(adaptive))

    window = await number.new_number(
        config[CONF_SCAN_WINDOW], min_value=10, max_value=320, step=10
    )
    await cg.register_parented(window, var)
    cg.add(var.set_scan_window_number(window))

    preset_now = await text_sensor.new_text_sensor(config[CONF_PRESET_IN_EFFECT])
    cg.add(var.set_preset_in_effect_sensor(preset_now))
    slots_now = await sensor.new_sensor(config[CONF_SLOTS_IN_EFFECT])
    cg.add(var.set_slots_in_effect_sensor(slots_now))
    restart = await binary_sensor.new_binary_sensor(config[CONF_RESTART_NEEDED])
    cg.add(var.set_restart_needed_sensor(restart))

    # Size the Bluetooth host and controller for 9 connections. Runs after
    # esp32_ble's own settings, so these win: ESPHome asks the host for
    # slots + 1, which at 9 slots is out of range and falls back to 4.
    esp32.add_idf_sdkconfig_option("CONFIG_BT_ACL_CONNECTIONS", MAX_SLOTS)
    esp32.add_idf_sdkconfig_option("CONFIG_BTDM_CTRL_BLE_MAX_CONN", MAX_SLOTS)
    if esp32.get_esp32_variant() != VARIANT_ESP32:
        # S3/C3 controllers count connections, scanning and advertising together.
        esp32.add_idf_sdkconfig_option("CONFIG_BT_CTRL_BLE_MAX_ACT", MAX_SLOTS + 1)
