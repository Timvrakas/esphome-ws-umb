import esphome.codegen as cg
from esphome.components import uart
import esphome.config_validation as cv
from esphome.const import CONF_ALTITUDE, CONF_DEVICE_ID, CONF_ID
from esphome.types import ConfigType

DOMAIN = "lufft_umb"
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "text_sensor", "binary_sensor"]
MULTI_CONF = True

CONF_LUFFT_UMB_ID = "lufft_umb_id"
CONF_CLASS_ID = "class_id"

lufft_umb_ns = cg.esphome_ns.namespace("lufft_umb")
LufftUmbComponent = lufft_umb_ns.class_(
    "LufftUmbComponent", cg.PollingComponent, uart.UARTDevice
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(LufftUmbComponent),
            cv.Optional(CONF_DEVICE_ID, default=1): cv.int_range(min=1, max=255),
            cv.Optional(CONF_CLASS_ID, default=7): cv.int_range(min=1, max=14),
            cv.Optional(CONF_ALTITUDE): cv.int_range(min=-100, max=5000),
        }
    )
    .extend(cv.polling_component_schema("30s"))
    .extend(uart.UART_DEVICE_SCHEMA)
)

FINAL_VALIDATE_SCHEMA = uart.final_validate_device_schema(
    DOMAIN,
    baud_rate=19200,
    require_rx=True,
    require_tx=True,
    framing=uart.Framing.F_8N1,
)


async def to_code(config: ConfigType) -> None:
    var = await uart.new_uart_component(config)
    cg.add(var.set_device_address((config[CONF_CLASS_ID] << 12) | config[CONF_DEVICE_ID]))
    if CONF_ALTITUDE in config:
        cg.add(var.set_altitude(config[CONF_ALTITUDE]))
