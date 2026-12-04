"""conn_lab: a debug-only test of which connection intervals the ESP32
Bluetooth controller accepts with several links open.

Runs a fixed matrix by itself from boot and ends with a summary table in the
log. Not for normal use: it replaces bluetooth_proxy while testing.
"""

import esphome.codegen as cg
from esphome.components import esp32_ble, esp32_ble_tracker
import esphome.config_validation as cv
from esphome.const import CONF_ID
from esphome.core import ID

DEPENDENCIES = ["esp32_ble_tracker"]
CODEOWNERS = ["@rgitha"]

CONF_FANS = "fans"
CONF_START_DELAY = "start_delay"
MAX_FANS = 5

conn_lab_ns = cg.esphome_ns.namespace("conn_lab")
ConnLab = conn_lab_ns.class_(
    "ConnLab", cg.Component, esp32_ble_tracker.ESPBTDeviceListener
)
LabSlot = conn_lab_ns.class_("LabSlot", esp32_ble_tracker.ESPBTClient)


def _consume_slots(config):
    return esp32_ble.consume_connection_slots(len(config[CONF_FANS]), "conn_lab")(
        config
    )


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ConnLab),
            cv.Required(CONF_FANS): cv.All(
                cv.ensure_list(cv.mac_address), cv.Length(min=1, max=MAX_FANS)
            ),
            cv.Optional(
                CONF_START_DELAY, default="20s"
            ): cv.positive_time_period_milliseconds,
        }
    )
    .extend(esp32_ble_tracker.ESP_BLE_DEVICE_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    _consume_slots,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await esp32_ble_tracker.register_ble_device(var, config)
    cg.add(var.set_start_delay(config[CONF_START_DELAY]))
    for index, mac in enumerate(config[CONF_FANS]):
        slot_id = ID(
            f"{config[CONF_ID].id}_slot{index}", is_declaration=True, type=LabSlot
        )
        slot = cg.new_Pvariable(slot_id, index, mac.as_hex)
        await esp32_ble_tracker.register_raw_client(slot, config)
        cg.add(var.add_slot(slot))
