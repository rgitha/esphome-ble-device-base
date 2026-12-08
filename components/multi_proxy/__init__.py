"""multi_proxy: an ESPHome Bluetooth proxy tuned for many simultaneous connections.

Used together with the patched bluetooth_connection and bluetooth_proxy from
this repo; the multi_proxy.yaml package wires them up.
"""

import esphome.codegen as cg
from esphome.components import button, esp32, number, select, switch
from esphome.components.esp32.const import VARIANT_ESP32
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    ENTITY_CATEGORY_CONFIG,
)

CODEOWNERS = ["@rgitha"]
DEPENDENCIES = ["bluetooth_proxy", "esp32_ble_tracker"]
AUTO_LOAD = ["button", "number", "select", "switch"]

CONF_MODE = "mode"
CONF_SLOTS = "slots"
CONF_HOLD_INTERVAL = "hold_interval"
CONF_ADAPTIVE_OPENING_INTERVAL = "adaptive_opening_interval"
CONF_SCAN_WINDOW = "scan_window"
CONF_RESET = "reset_to_mode_defaults"

MODES = ["Capacity", "Speed"]
MAX_SLOTS = 9

multi_proxy_ns = cg.esphome_ns.namespace("multi_proxy")
MultiProxy = multi_proxy_ns.class_("MultiProxy", cg.Component)
ModeSelect = multi_proxy_ns.class_("ModeSelect", select.Select)
SlotsNumber = multi_proxy_ns.class_("SlotsNumber", number.Number)
HoldNumber = multi_proxy_ns.class_("HoldNumber", number.Number)
ScanWindowNumber = multi_proxy_ns.class_("ScanWindowNumber", number.Number)
AdaptiveSwitch = multi_proxy_ns.class_("AdaptiveSwitch", switch.Switch)
ResetButton = multi_proxy_ns.class_("ResetButton", button.Button)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MultiProxy),
        cv.Optional(CONF_MODE, default={"name": "Mode"}): select.select_schema(
            ModeSelect, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:tune-variant"
        ),
        cv.Optional(
            CONF_SLOTS, default={"name": "Slots", "disabled_by_default": True}
        ): number.number_schema(
            SlotsNumber, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:counter"
        ),
        cv.Optional(
            CONF_HOLD_INTERVAL,
            default={"name": "Hold interval", "disabled_by_default": True},
        ): number.number_schema(
            HoldNumber, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:timer-outline"
        ),
        cv.Optional(
            CONF_ADAPTIVE_OPENING_INTERVAL,
            default={"name": "Adaptive opening interval", "disabled_by_default": True},
        ): switch.switch_schema(
            AdaptiveSwitch,
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="DISABLED",
            icon="mdi:swap-horizontal",
        ),
        cv.Optional(
            CONF_SCAN_WINDOW,
            default={"name": "Scan window", "disabled_by_default": True},
        ): number.number_schema(
            ScanWindowNumber,
            entity_category=ENTITY_CATEGORY_CONFIG,
            unit_of_measurement="ms",
            icon="mdi:radar",
        ),
        cv.Optional(
            CONF_RESET,
            default={"name": "Reset to mode defaults", "disabled_by_default": True},
        ): button.button_schema(
            ResetButton, entity_category=ENTITY_CATEGORY_CONFIG, icon="mdi:restore"
        ),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add_define("USE_MULTI_PROXY")

    sel = await select.new_select(config[CONF_MODE], options=MODES, fixed_options=True)
    await cg.register_parented(sel, var)
    cg.add(var.set_mode_select(sel))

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

    reset = await button.new_button(config[CONF_RESET])
    await cg.register_parented(reset, var)
    cg.add(var.set_reset_button(reset))

    # Size the Bluetooth host and controller for 9 connections. Runs after
    # esp32_ble's own settings, so these win: ESPHome asks the host for
    # slots + 1, which at 9 slots is out of range and falls back to 4.
    esp32.add_idf_sdkconfig_option("CONFIG_BT_ACL_CONNECTIONS", MAX_SLOTS)
    esp32.add_idf_sdkconfig_option("CONFIG_BTDM_CTRL_BLE_MAX_CONN", MAX_SLOTS)
    if esp32.get_esp32_variant() != VARIANT_ESP32:
        # S3/C3 controllers count connections, scanning and advertising together.
        esp32.add_idf_sdkconfig_option("CONFIG_BT_CTRL_BLE_MAX_ACT", MAX_SLOTS + 1)
