# Lufft UMB for ESPHome

ESPHome external component that polls a Lufft UMB weather station over RS485 and publishes the readings as ESPHome entities for Home Assistant.

The station uses UMB binary 1.0 at 19200 8N1. Factory addressing is class 7, device ID 1 (`0x7001`). The ESPHome device is the only UMB master on the bus.

This component was brought up against a WS400-UMB. The same UMB channels are used by the WSxxx family, so unused sensors can be omitted from YAML.

## Hardware

- A Lufft WSxxx-UMB station on RS485
- An ESPHome board with a UART and an RS485 transceiver
- A separate 12-24 V supply for the weather station

Connect RS485 A to A, B to B, and share station ground with the transceiver. Do not power the weather station from the ESP board.

Disconnect Lufft ConfigTool before ESPHome starts polling. Only one master can talk on the bus.

## Use from GitHub

```yaml
external_components:
  - source: github://Timvrakas/esphome-ws-umb
    components: [lufft_umb]

uart:
  id: uart_rs485
  tx_pin: GPIOXX
  rx_pin: GPIOXX
  baud_rate: 19200
  data_bits: 8
  parity: NONE
  stop_bits: 1

lufft_umb:
  id: weather
  uart_id: uart_rs485
  device_id: 1
  class_id: 7
  altitude: 1282
  update_interval: 30s
```

A half-duplex RS485 transceiver also needs its direction pin. On boards that expose that pin as UART RTS, set `flow_control_pin`.

`example.yaml` is a complete WS400 configuration. Copy `secrets.yaml.example` to `secrets.yaml` and fill in Wi-Fi credentials and an API encryption key.

## Local development

```yaml
external_components:
  - source:
      type: local
      path: components
```

```bash
esphome run example.yaml
```

## Hub

- **uart_id** (*Optional*): UART bus ID.
- **device_id** (*Optional*, int): UMB device ID. Defaults to `1`.
- **class_id** (*Optional*, int): UMB device class. Defaults to `7`.
- **altitude** (*Optional*, int): Station height above sea level, in meters. Range `-100` to `5000`. The factory altitude is `0`, so relative pressure matches absolute pressure until an altitude is set. This value is applied on the ESP: relative pressure is reduced to sea level from absolute pressure, air temperature, and this altitude. If the station itself already reports a different relative pressure, that station value is kept.
- **update_interval** (*Optional*, Time): Poll interval. Defaults to `30s`.

The UART bus must be 19200 8N1 with both TX and RX.

Temperatures are published in °C. Home Assistant converts temperature entities to the unit selected in the user profile.

## Sensors

```yaml
sensor:
  - platform: lufft_umb
    lufft_umb_id: weather
    temperature:
      name: Air Temperature
    dew_point:
      name: Dew Point
    humidity:
      name: Humidity
    absolute_humidity:
      name: Absolute Humidity
    pressure:
      name: Absolute Pressure
    relative_pressure:
      name: Relative Pressure
    wet_bulb_temperature:
      name: Wet Bulb Temperature
    air_density:
      name: Air Density
    wind_speed:
      name: Wind Speed
    wind_direction_degrees:
      name: Wind Direction
    precipitation:
      name: Precipitation
    precipitation_intensity:
      name: Precipitation Intensity
    heater_temperature:
      name: Precipitation Heater Temperature
    supply_voltage:
      name: Supply Voltage
    station_altitude:
      name: Station Altitude
```

| Key | UMB channel | Unit |
| --- | --- | --- |
| `temperature` | 100 | °C |
| `dew_point` | 110 | °C |
| `heater_temperature` | 113 | °C |
| `wet_bulb_temperature` | 114 | °C |
| `humidity` | 200 | % |
| `absolute_humidity` | 205 | g/m³ |
| `pressure` | 300 | hPa |
| `relative_pressure` | 305 | hPa |
| `air_density` | 310 | kg/m³ |
| `wind_speed` | 400 | m/s |
| `wind_direction_degrees` | 500 | ° |
| `precipitation` | 620 | mm |
| `precipitation_type` | 700 | WMO code |
| `precipitation_intensity` | 820 | mm/h |
| `supply_voltage` | 10000 | V |
| `station_altitude` | — | m |

`precipitation` is a running total kept on the ESP. The station counter on channel 620 starts over after a station reboot; the ESP adds each increase and, after a drop, continues from the saved total. The total is stored in flash so an ESP reboot keeps it. Relative pressure uses the hub `altitude` setting.

## Text sensor

```yaml
text_sensor:
  - platform: lufft_umb
    lufft_umb_id: weather
    precipitation_type:
      name: Precipitation Type
    config_status:
      name: Station Config
```

## Binary sensor

```yaml
binary_sensor:
  - platform: lufft_umb
    lufft_umb_id: weather
    online:
      name: Station Online
```

## Notes

- The component first requests all configured channels with UMB command `2Fh`. If the station rejects that command, it falls back to single-channel `23h` requests.
- Differential precipitation channels are not used, because those counters reset when read.
- After flashing, add the device in Home Assistant through the ESPHome integration.
