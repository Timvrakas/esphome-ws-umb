import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.types import ConfigType

from . import CONF_LUFFT_UMB_ID, LufftUmbComponent
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from .sensor import CONF_PRECIPITATION_TYPE

DEPENDENCIES = ["lufft_umb"]

CONF_CONFIG_STATUS = "config_status"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LUFFT_UMB_ID): cv.use_id(LufftUmbComponent),
        cv.Optional(CONF_PRECIPITATION_TYPE): text_sensor.text_sensor_schema(
            icon="mdi:weather-pouring",
        ),
        cv.Optional(CONF_CONFIG_STATUS): text_sensor.text_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            icon="mdi:cog",
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_LUFFT_UMB_ID])
    if (
        var := await text_sensor.sub_text_sensors(config, hub=hub)(
            CONF_PRECIPITATION_TYPE, None
        )
    ) is not None:
        cg.add(hub.set_precipitation_type_text_sensor(var))
        cg.add(hub.add_channel(700))
    if (
        var := await text_sensor.sub_text_sensors(config, hub=hub)(
            CONF_CONFIG_STATUS, None
        )
    ) is not None:
        cg.add(hub.set_config_status_text_sensor(var))
