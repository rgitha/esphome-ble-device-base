# ESPHome ble_device_base with a fast connection range

ESPHome's **ble_device_base** component with one change: a Bluetooth proxy's first
connection to a device (service discovery without cache) asks for a 7.5–11.25 ms interval
instead of a fixed 7.5 ms.

## Status: it doesn't fix what it was made for

It was made for ESP32-S3 proxies, whose Bluetooth controller refuses new connections once
2–3 links are open, even with free connection slots. Allowing a range was expected to let
the controller fit the new link in.

Testing showed it doesn't: with the range, the proxy still stopped at 2 links. It isn't
recommended; stock ESPHome behaves the same or better. It stays here for testing only.

## Use

To try it anyway, add to the proxy's YAML:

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
