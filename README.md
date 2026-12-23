# espos-zigbee-coordinator

A Zigbee coordinator on the boat's Wi-Fi. Your Zigbee sensors, switches and
plugs connect to a small ESP32 board placed near them, and the board hands
them to Signal K over Wi-Fi. No USB stick in the Signal K computer needed.

It works with the [signalk-zigbee](https://github.com/dirkwa/signalk-zigbee)
plugin, which finds the board by itself. Pairing devices and firmware updates
over the air both work.

## Which board

| Board                                              | Flash         | Status                          |
| -------------------------------------------------- | ------------- | ------------------------------- |
| Waveshare ESP32-C5-WIFI6-KIT (N16R8)               | 16 MB         | tested: pairing and OTA updates |
| ESP32-C6 dev kits (ESP32-C6-DevKitC-1 and similar) | 8 MB or 16 MB | builds, not tried on a board    |

Boards with 4 MB of flash are too small. An ESP32-C5 also needs PSRAM,
which every C5 module seen so far has.

## Setup

1. **Flash it once over USB** from the
   [web flasher](https://signalk-espos.github.io/signalk-espos-manager/flash/)
   in Chrome or Edge, or from the Flash page of
   [signalk-espos-manager](https://github.com/signalk-espOS/signalk-espos-manager).
   To flash by hand, write the `-merged.bin` of a
   [release](https://github.com/dirkwa/espos-zigbee-coordinator/releases) at
   offset `0x0`.
2. **Connect it to your Wi-Fi.** Join the `espOS-xxxx` network the board
   opens and enter your boat's Wi-Fi.
3. **Use it in Signal K.** Open the **Zigbee** web app of signalk-zigbee. The
   board shows up there. Press **Use this gateway**.
4. **Pair your devices.** Press **Allow pairing** and put the device into
   pairing mode.

## Updates

The board updates **over the air**, through signalk-espos-manager in Signal
K. No USB cable needed again. Your Zigbee network and paired devices survive
every update.

A board that ran another project's firmware, or one you built yourself,
needs one USB flash of a published release first. Only those are signed
with the key the updates carry.

## Good to know

- **One board, one Zigbee network, one Signal K server.** A second board is a
  second network. Set each board up on one Signal K server only.
- **Wi-Fi and Zigbee share one radio** on these chips. A handful of sensors
  is fine. For a large network or a very busy Wi-Fi, a USB stick on the
  server is the better choice.
- **No Signal K plugin?** Any Zigbee2MQTT can use the board. Set
  `adapter: zboss` and `port: tcp://<device>:6638`, or
  `port: mdns://espos-zigbee` when there is only one on the network. Use the
  [`ghcr.io/tostmann/zigbee2mqtt-esp32`](https://github.com/tostmann/esp-coordinator/blob/HEAD/ZIGBEE2MQTT.md)
  image: it has the longer timeouts a network link needs, and network backup
  and restore.

## When it misbehaves

Open the device log at `http://<device>/api/v1/logs`. Lines tagged `TRNPT`
show Zigbee2MQTT connecting and disconnecting. Report issues at
https://github.com/dirkwa/espos-zigbee-coordinator/issues.

## Building

```bash
git clone --recurse-submodules https://github.com/dirkwa/espos-zigbee-coordinator
. <ESP-IDF v6.1.1>/export.sh       # the version in .idf-version
scripts/build.sh -B build-esp32c5 -DSDKCONFIG=build-esp32c5/sdkconfig -DIDF_TARGET=esp32c5 build
```

The coordinator protocol (ZBOSS NCP) comes from
[busware's esp-coordinator](https://github.com/tostmann/esp-coordinator),
MIT-licensed. `components/zboss_ncp/UPSTREAM.md` says what changed for espOS.
The rest is Apache-2.0.
