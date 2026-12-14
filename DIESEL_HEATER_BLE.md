# Chinese diesel heaters over BLE

Driver that reads and controls Chinese diesel air heaters over Bluetooth LE, using the generic ESP32 BLE driver (`xdrv_79_esp32_ble.ino`) as its transport.

- Driver: `tasmota/tasmota_xdrv_driver/xdrv_97_esp32_ble_diesel_heater.ino`
- ESP32 only
- Enable in `tasmota/user_config_override.h`:
  ```cpp
  #define USE_BLE_ESP32
  #define USE_BLE_DIESEL_HEATER
  ```
- Turn BLE on at runtime with `SetOption115 1`

## Supported heaters

| Family | Reported as | Service / characteristics | Tested on hardware |
|---|---|---|---|
| Hcalory MVP2 (e.g. HBU1S) | `HcaloryMVP2` | `bd39`, write `bdf7`, notify `bdf8` | Yes |
| Hcalory MVP1 | `HcaloryMVP1` | `fff0`, write `fff2`, notify `fff1` | No |
| AA55 / AA66 (Vevor, BYD style), plain and encrypted | `AA55`, `AA66`, `AA55Encrypted`, `AA66Encrypted` | `ffe0`, write and notify `ffe1` | No |

The protocol is detected automatically the first time a heater is contacted: MVP2 is tried first, then MVP1, then AA55/AA66.

The protocol details come from two reference projects; this driver is an independent implementation of their findings:

- [warehog/esphome-diesel-heater-ble](https://github.com/warehog/esphome-diesel-heater-ble) (AA55/AA66)
- [Spettacolo83/homeassistant-diesel-heater](https://github.com/Spettacolo83/homeassistant-diesel-heater) (Hcalory)

## Getting started

1. Find the heater's MAC address with `BLEDevices`. Optionally give it a name with `BLEAlias <mac>=<name>`.
2. Run `DieselHeaterState <mac>`. This registers the heater, detects its protocol and reads its status.
3. From then on the heater is polled automatically.

Close the vendor's phone app first, so that it is not holding the heater's Bluetooth connection.

## Console commands

`<mac>` is a MAC address (`AABBCCDDEEFF`) or a BLE alias. Only public addresses are supported.

| Command | Effect |
|---|---|
| `DieselHeaterState <mac>` | Read the status from the heater now. |
| `DieselHeaterPower <mac> [ON\|OFF\|TOGGLE]` | Start or stop the heater. |
| `DieselHeaterMode <mac> [Temperature\|Level]` | Select thermostat or fixed-power mode. |
| `DieselHeaterTemp <mac> [0..40]` | Target temperature. Use in Temperature mode. |
| `DieselHeaterLevel <mac> [1..10]` | Power level. Use in Level mode. |
| `DieselHeaterAuto <mac> [ON\|OFF]` | Automatic start/stop. |
| `DieselHeaterError <mac> [1]` | Current error description, or the numeric code with `1`. |
| `DieselHeaterPassword <mac> [0..9999]` | Hcalory MVP2 only: PIN to try first. |
| `DieselHeaterPeriod [<seconds>]` | Automatic poll interval, shared by all heaters. 0 turns polling off. Defaults to `TelePeriod`. |

### Querying and setting

- Leave out the value to query. The answer comes from the last status read, so it does not open a connection. It is `nostate` if nothing has been read yet, and `unsupported` if the field does not apply to this heater or mode.
- Setting a value answers `queued`. The result follows over MQTT when the heater has been contacted.
- Repeating a set command while the previous one is still waiting replaces its value, so dragging a slider does not queue a connection for every step.

### Behaviour that depends on the protocol

- **Power `TOGGLE`** sends the opposite of the last status read, or of a power command still waiting. It answers `nostate` if the status has not been read yet.
- **Ventilation** is reported by Hcalory heaters but cannot be selected. Changing from Ventilation to another mode on an MVP2 turns the heater off and on again first, because the heater ignores a direct change.
- **Automatic start/stop** on Hcalory is a toggle, so the driver sends it only if the last read status differs from the requested one. Read the status at least once before using it. On AA55/AA66 only the encrypted variants report it.
- **Hcalory MVP2 authentication** is done on every connection. The heater announces its PIN, so `DieselHeaterPassword` is not normally needed.

## Status messages

Each read or command publishes to `stat/<topic>/DieselHeater/<mac>`:

```json
{
  "cmd":"state",
  "result":"ok",
  "MAC":"001122334455",
  "RSSI":-70,
  "Protocol":"HcaloryMVP2",
  "RunningState":1,
  "RunningStep":3,
  "RunningMode":"Temperature",
  "SetTemp":22,
  "AutoStartStop":false,
  "SupplyVoltage":12.3,
  "CaseTemp":45,
  "CabinTemp":22,
  "TempUnit":0,
  "ErrorCode":0,
  "ErrorText":""
}
```

| Field | Notes |
|---|---|
| `result` | `ok`, or `fail` after all retries. |
| `RunningState` | 0 off, 1 on. |
| `RunningStep` | Stage of the heater's start/run/cooldown cycle, as a number. |
| `RunningMode` | `Temperature`, `Level`, `Ventilation` or `Off`. |
| `SetTemp`, `SetLevel` | Hcalory sends one of them, and neither while off, cooling down or in error. AA55/AA66 always send `SetLevel`, plus `SetTemp` in Temperature mode. |
| `TempUnit` | 0 Celsius, 1 Fahrenheit. |
| `Altitude` | AA55/AA66 only. |
| `TankVolume`, `OilPumpType` | Encrypted AA55/AA66 only. |

The main web page shows each heater's address, running state, supply voltage and cabin temperature.

## Limitations

- Up to 4 heaters.
- Heaters are not saved across a reboot. Send a command for each one (for example `DieselHeaterState`) to resume polling.
- `DieselHeaterPeriod` and `DieselHeaterPassword` are not saved either.
- Error descriptions are taken from the reference projects and have not been confirmed against a real heater fault. They can be translated or changed with the `D_DIESELHEATER_*` defines.
