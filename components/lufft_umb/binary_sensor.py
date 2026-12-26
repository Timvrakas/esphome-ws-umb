import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_CONNECTIVITY, ENTITY_CATEGORY_DIAGNOSTIC
from esphome.types import ConfigType

from . import CONF_LUFFT_UMB_ID, LufftUmbComponent

DEPENDENCIES = ["lufft_umb"]

CONF_ONLINE = "online"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_LUFFT_UMB_ID): cv.use_id(LufftUmbComponent),
        cv.Optional(CONF_ONLINE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config: ConfigType) -> None:
    hub = await cg.get_variable(config[CONF_LUFFT_UMB_ID])
    await binary_sensor.sub_binary_sensors(config, hub=hub)(CONF_ONLINE)
