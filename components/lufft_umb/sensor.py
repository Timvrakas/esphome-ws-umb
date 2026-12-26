import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_HUMIDITY,
    CONF_PRESSURE,
    CONF_TEMPERATURE,
    CONF_WIND_DIRECTION_DEGREES,
    CONF_WIND_SPEED,
    DEVICE_CLASS_ABSOLUTE_HUMIDITY,
    DEVICE_CLASS_ATMOSPHERIC_PRESSURE,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_PRECIPITATION,
    DEVICE_CLASS_PRECIPITATION_INTENSITY,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    DEVICE_CLASS_WIND_SPEED,
    ENTITY_CATEGORY_DIAGNOSTIC,
    ICON_WATER,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_CELSIUS,
    UNIT_DEGREES,
    UNIT_GRAMS_PER_CUBIC_METER,
    UNIT_HECTOPASCAL,
    UNIT_METER,
    UNIT_METER_PER_SECOND,
    UNIT_MILLIMETER,
    UNIT_PERCENT,
    UNIT_VOLT,
)
from esphome.types import ConfigType

from . import CONF_LUFFT_UMB_ID, LufftUmbComponent

DEPENDENCIES = ["lufft_umb"]

CONF_ABSOLUTE_HUMIDITY = "absolute_humidity"
CONF_AIR_DENSITY = "air_density"
CONF_DEW_POINT = "dew_point"
CONF_HEATER_TEMPERATURE = "heater_temperature"
CONF_PRECIPITATION = "precipitation"
CONF_PRECIPITATION_INTENSITY = "precipitation_intensity"
CONF_PRECIPITATION_TYPE = "precipitation_type"
CONF_RELATIVE_PRESSURE = "relative_pressure"
CONF_STATION_ALTITUDE = "station_altitude"
CONF_SUPPLY_VOLTAGE = "supply_voltage"
CONF_WET_BULB_TEMPERATURE = "wet_bulb_temperature"

UNIT_MILLIMETERS_PER_HOUR = "mm/h"

# UMB channel numbers from the WSxxx operating manual, metric current values.
SENSOR_CHANNELS = {
    CONF_TEMPERATURE: 100,
    CONF_DEW_POINT: 110,
    CONF_HEATER_TEMPERATURE: 113,
    CONF_WET_BULB_TEMPERATURE: 114,
    CONF_HUMIDITY: 200,
    CONF_ABSOLUTE_HUMIDITY: 205,
    CONF_PRESSURE: 300,
    CONF_RELATIVE_PRESSURE: 305,
    CONF_AIR_DENSITY: 310,
    CONF_WIND_SPEED: 400,
    CONF_WIND_DIRECTION_DEGREES: 500,
    CONF_PRECIPITATION: 620,
    CONF_PRECIPITATION_TYPE: 700,
    CONF_PRECIPITATION_INTENSITY: 820,
    CONF_SUPPLY_VOLTAGE: 10000,
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LUFFT_UMB_ID): cv.use_id(LufftUmbComponent),
        cv.Optional(CONF_TEMPERATURE): sensor.sensor_schema(kind=sensor.TEMPERATURE),
        cv.Optional(CONF_DEW_POINT): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_HEATER_TEMPERATURE): sensor.sensor_schema(
            kind=sensor.TEMPERATURE,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_WET_BULB_TEMPERATURE): sensor.sensor_schema(
            kind=sensor.TEMPERATURE
        ),
        cv.Optional(CONF_HUMIDITY): sensor.sensor_schema(kind=sensor.HUMIDITY),
        cv.Optional(CONF_ABSOLUTE_HUMIDITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_GRAMS_PER_CUBIC_METER,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_ABSOLUTE_HUMIDITY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_PRESSURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_HECTOPASCAL,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_ATMOSPHERIC_PRESSURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_RELATIVE_PRESSURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_HECTOPASCAL,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_ATMOSPHERIC_PRESSURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_AIR_DENSITY): sensor.sensor_schema(
            unit_of_measurement="kg/m³",
            accuracy_decimals=3,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:weight",
        ),
        cv.Optional(CONF_WIND_SPEED): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER_PER_SECOND,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_WIND_SPEED,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_WIND_DIRECTION_DEGREES): sensor.sensor_schema(
            unit_of_measurement=UNIT_DEGREES,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:compass",
        ),
        cv.Optional(CONF_PRECIPITATION): sensor.sensor_schema(
            unit_of_measurement=UNIT_MILLIMETER,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_PRECIPITATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            icon=ICON_WATER,
        ),
        cv.Optional(CONF_PRECIPITATION_INTENSITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_MILLIMETERS_PER_HOUR,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_PRECIPITATION_INTENSITY,
            state_class=STATE_CLASS_MEASUREMENT,
            icon=ICON_WATER,
        ),
        cv.Optional(CONF_PRECIPITATION_TYPE): sensor.sensor_schema(
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:weather-pouring",
        ),
        cv.Optional(CONF_SUPPLY_VOLTAGE): sensor.sensor_schema(
            unit_of_measurement=UNIT_VOLT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_VOLTAGE,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_STATION_ALTITUDE): sensor.sensor_schema(
            unit_of_measurement=UNIT_METER,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_DISTANCE,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            state_class=STATE_CLASS_MEASUREMENT,
            icon="mdi:image-filter-hdr",
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_LUFFT_UMB_ID])
    sensors = sensor.sub_sensors(config, hub=hub)
    for key, channel in SENSOR_CHANNELS.items():
        if (var := await sensors(key, None)) is not None:
            cg.add(hub.add_sensor_channel(channel, var))
    if (var := await sensors(CONF_STATION_ALTITUDE, None)) is not None:
        cg.add(hub.set_station_altitude_sensor(var))
