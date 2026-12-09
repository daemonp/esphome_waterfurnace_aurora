import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import uart
import esphome.components.binary_sensor as esphome_binary_sensor
from esphome.const import (
    CONF_ID,
    CONF_ADDRESS,
    CONF_UPDATE_INTERVAL,
    DEVICE_CLASS_CONNECTIVITY,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

CONF_CONNECTED = "connected"

CODEOWNERS = ["@daemonp"]
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor"]
MULTI_CONF = True

CONF_AURORA_ID = "aurora_id"
CONF_FLOW_CONTROL_PIN = "flow_control_pin"
CONF_READ_RETRIES = "read_retries"
CONF_CONNECTED_TIMEOUT = "connected_timeout"
CONF_HAS_AXB = "has_axb"
CONF_HAS_VS_DRIVE = "has_vs_drive"
CONF_HAS_IZ2 = "has_iz2"
CONF_HAS_AWL_THERMOSTAT = "has_awl_thermostat"
CONF_NUM_IZ2_ZONES = "num_iz2_zones"
CONF_WATER_TEMPS_SWAPPED = "water_temps_swapped"
CONF_HEATING_SETPOINT_MIN = "heating_setpoint_min"
CONF_HEATING_SETPOINT_MAX = "heating_setpoint_max"
CONF_COOLING_SETPOINT_MIN = "cooling_setpoint_min"
CONF_COOLING_SETPOINT_MAX = "cooling_setpoint_max"
CONF_ZONE = "zone"
UNIT_FAHRENHEIT = "°F"

def validate_setpoint_ranges(config):
    """Validate that each setpoint range runs low to high."""
    if config[CONF_HEATING_SETPOINT_MIN] >= config[CONF_HEATING_SETPOINT_MAX]:
        raise cv.Invalid("heating_setpoint_min must be less than heating_setpoint_max")
    if config[CONF_COOLING_SETPOINT_MIN] >= config[CONF_COOLING_SETPOINT_MAX]:
        raise cv.Invalid("cooling_setpoint_min must be less than cooling_setpoint_max")
    return config


def validate_zone(value):
    """Validate zone number is 1-6."""
    value = cv.int_(value)
    if value < 1 or value > 6:
        raise cv.Invalid("Zone number must be between 1 and 6")
    return value


waterfurnace_aurora_ns = cg.esphome_ns.namespace("waterfurnace_aurora")
WaterFurnaceAurora = waterfurnace_aurora_ns.class_(
    "WaterFurnaceAurora", cg.PollingComponent, uart.UARTDevice
)

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(WaterFurnaceAurora),
            cv.Optional(CONF_ADDRESS, default=1): cv.int_range(min=1, max=247),
            cv.Optional(CONF_UPDATE_INTERVAL, default="5s"): cv.update_interval,
            cv.Optional(CONF_FLOW_CONTROL_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_READ_RETRIES, default=2): cv.int_range(min=0, max=10),
            # Connected binary sensor — monitors RS-485 communication health
            cv.Optional(CONF_CONNECTED): esphome_binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_CONNECTIVITY,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional(
                CONF_CONNECTED_TIMEOUT, default="30s"
            ): cv.positive_time_period_milliseconds,
            # Hardware override options (auto-detected if not specified)
            cv.Optional(CONF_HAS_AXB): cv.boolean,
            cv.Optional(CONF_HAS_VS_DRIVE): cv.boolean,
            cv.Optional(CONF_HAS_IZ2): cv.boolean,
            cv.Optional(CONF_HAS_AWL_THERMOSTAT): cv.boolean,
            cv.Optional(CONF_NUM_IZ2_ZONES): cv.int_range(min=0, max=6),
            # Water temperature sensor swap — use when EWT/LWT thermistors are
            # physically connected to the wrong pipes.  Corrects sensor labels,
            # COP heat-register selection, and approach temperature.
            cv.Optional(CONF_WATER_TEMPS_SWAPPED, default=False): cv.boolean,
            # Valid setpoint ranges in °F. Defaults match an AWL air thermostat;
            # a HydroStat water-to-water uses 80-140 (capped at 130) heating and
            # 40-85 cooling.
            cv.Optional(CONF_HEATING_SETPOINT_MIN, default=40.0): cv.float_range(min=0.0, max=200.0),
            cv.Optional(CONF_HEATING_SETPOINT_MAX, default=90.0): cv.float_range(min=0.0, max=200.0),
            cv.Optional(CONF_COOLING_SETPOINT_MIN, default=54.0): cv.float_range(min=0.0, max=200.0),
            cv.Optional(CONF_COOLING_SETPOINT_MAX, default=99.0): cv.float_range(min=0.0, max=200.0),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA)
)
CONFIG_SCHEMA = cv.All(CONFIG_SCHEMA, validate_setpoint_ranges)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    cg.add(var.set_address(config[CONF_ADDRESS]))

    if CONF_FLOW_CONTROL_PIN in config:
        pin = await cg.gpio_pin_expression(config[CONF_FLOW_CONTROL_PIN])
        cg.add(var.set_flow_control_pin(pin))

    cg.add(var.set_read_retries(config[CONF_READ_RETRIES]))

    # Connected binary sensor
    if CONF_CONNECTED in config:
        sens = await esphome_binary_sensor.new_binary_sensor(config[CONF_CONNECTED])
        cg.add(var.set_connected_sensor(sens))
    cg.add(var.set_connected_timeout(config[CONF_CONNECTED_TIMEOUT]))

    # Hardware override options
    if CONF_HAS_AXB in config:
        cg.add(var.set_has_axb_override(config[CONF_HAS_AXB]))
    if CONF_HAS_VS_DRIVE in config:
        cg.add(var.set_has_vs_drive_override(config[CONF_HAS_VS_DRIVE]))
    if CONF_HAS_IZ2 in config:
        cg.add(var.set_has_iz2_override(config[CONF_HAS_IZ2]))
    if CONF_HAS_AWL_THERMOSTAT in config:
        cg.add(var.set_awl_thermostat_override(config[CONF_HAS_AWL_THERMOSTAT]))
    if CONF_NUM_IZ2_ZONES in config:
        cg.add(var.set_num_iz2_zones_override(config[CONF_NUM_IZ2_ZONES]))
    cg.add(var.set_water_temps_swapped(config[CONF_WATER_TEMPS_SWAPPED]))
    cg.add(var.set_heating_setpoint_range(config[CONF_HEATING_SETPOINT_MIN],
                                          config[CONF_HEATING_SETPOINT_MAX]))
    cg.add(var.set_cooling_setpoint_range(config[CONF_COOLING_SETPOINT_MIN],
                                          config[CONF_COOLING_SETPOINT_MAX]))
