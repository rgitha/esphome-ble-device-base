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

## conn_lab (test component, this branch only)

**conn_lab** is a debug-only component that measures which connection intervals the ESP32
Bluetooth controller accepts with several links open. It replaces **bluetooth_proxy** while
testing, so Home Assistant can't connect through the board.

**Run it:** flash **test/bt-proxy-2-conn-lab.yaml** (ESP32-S3) or
**test/bt-proxy-1-conn-lab.yaml** (ESP32), with up to 9 peripherals of your own under
**fans**. The tests start 20 s after boot and log their progress. At the end a summary table
is printed (lines starting **CONN_LAB|**) and repeated every 2 minutes.

The board's page in Home Assistant has:

- **Tests:** which rows to run, for example **89** or **59-63,89**; **all** (or empty) runs
  every row. It is kept across reboots.
- **Run tests:** runs the selected rows now, ending a run in progress. Rebooting runs them too.
- **Progress:** the current row and about how long is left.

Rows keep their numbers, so tables from different runs can be compared.

Connections go through the tracker as the proxy's do: the scan stops, then the connection
opens, with an MTU request. A peripheral not heard within 0.4 s is skipped, not counted as a
refusal. A refused open (failing within 1 s) is tried 4 times in all, 1 s apart.

**The tests** (intervals in 1.25 ms units):

- **S1:** every link at one interval, connected one at a time until refused.
- **S2:** each new link opens at **open**, then changes to **hold**, until a new link is
  refused.
- **S3:** up to 3 links, each opened at 6 and changed to **hold**; then the last one is asked
  to change to **change**.
- **S4:** possible proxy fixes. **open unclashing 6-9**: each new link opens at the first
  value from 6 to 9 that is neither a divisor nor a multiple of an open link's interval. Then
  links opened at 6 or 7–9, as the proxy does, and changed to **hold** 11 or 13. Last,
  **open unclashing 6-12**: the same over 6 to 12.

**The table:**

| Column | Meaning |
|---|---|
| free | Peripherals that were advertising and answered |
| links | Links open when the case stopped |
| stopped by | Why no more links were added, with the last refusal's reason |
| retries | Refusals that a later attempt got past |
| upd ok/no | Changes to **hold** that took effect / didn't within 5 s |
| change | S3: whether the change took effect, and the interval after it |
| lost | Links that dropped during the case |
| intervals | Each open link's interval, as the stack reports it |
