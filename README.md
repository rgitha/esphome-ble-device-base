# ESPHome ble_device_base with a fast connection range

ESPHome's **ble_device_base** component with one change: a Bluetooth proxy's first
connection to a device (service discovery without cache) asks for a 7.5–11.25 ms interval
instead of a fixed 7.5 ms.

## Why

On an ESP32-S3 the Bluetooth controller refuses a new connection at a fixed 7.5 ms once
three links are open, even with free connection slots and the open links at a slow
interval. The proxy then stops at three connections. Allowing up to 11.25 ms lets the
controller fit the new link in. Service discovery on a first connection can be slightly
slower; nothing else changes.

## Use

Add to the proxy's YAML:

```yaml
external_components:
  - source: github://rgitha/esphome-ble-device-base@main
    components: [ble_device_base]
    refresh: 1d
```

The copy must match the ESPHome version you build with. **UPSTREAM_VERSION** shows which
version it is from. Each sync is tagged with its ESPHome version, so to stay on one, use
that tag instead of **main**, for example **@2026.11.2**.

## Updates

A GitHub Action checks for a new ESPHome release every week. It copies that release's
**ble_device_base**, applies **patches/fast-range.patch** and commits it. If the patch no
longer applies, the run fails and nothing changes.
