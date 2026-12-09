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

# Unit/controller profile.
CONF_THERMOSTAT = "thermostat"
CONF_OVERRIDES = "overrides"

# Nested override keys.
CONF_AXB = "axb"
CONF_VS_DRIVE = "vs_drive"
CONF_IZ2 = "iz2"
CONF_IZ2_ZONES = "iz2_zones"
CONF_WATER_TEMPS_SWAPPED = "water_temps_swapped"
CONF_HEATING_SETPOINT = "heating_setpoint"
CONF_COOLING_SETPOINT = "cooling_setpoint"
CONF_MIN = "min"
CONF_MAX = "max"

# Legacy flat keys (kept as aliases so existing configs keep working).
CONF_HAS_AXB = "has_axb"
CONF_HAS_VS_DRIVE = "has_vs_drive"
CONF_HAS_IZ2 = "has_iz2"
CONF_HAS_AWL_THERMOSTAT = "has_awl_thermostat"
CONF_NUM_IZ2_ZONES = "num_iz2_zones"
CONF_HEATING_SETPOINT_MIN = "heating_setpoint_min"
CONF_HEATING_SETPOINT_MAX = "heating_setpoint_max"
CONF_COOLING_SETPOINT_MIN = "cooling_setpoint_min"
CONF_COOLING_SETPOINT_MAX = "cooling_setpoint_max"

CONF_ZONE = "zone"
UNIT_FAHRENHEIT = "°F"

THERMOSTAT_AUTO = "auto"
THERMOSTAT_AWL = "awl"
THERMOSTAT_HYDROSTAT = "hydrostat"
THERMOSTAT_DRY_CONTACT = "dry_contact"

# C++ ThermostatProfile values (keep in sync with waterfurnace_aurora.h).
THERMOSTAT_PROFILE_IDS = {
    THERMOSTAT_AUTO: 0,
    THERMOSTAT_AWL: 1,
    THERMOSTAT_HYDROSTAT: 2,
    THERMOSTAT_DRY_CONTACT: 3,
}

# Default setpoint ranges per profile, in °F.
# HydroStat water-to-water: manual says 80-140 heating, but those units cap at
# 130; cooling is 40-85. Users can still widen with overrides.*_setpoint.
THERMOSTAT_SETPOINT_RANGES = {
    THERMOSTAT_AUTO: ((40.0, 90.0), (54.0, 99.0)),
    THERMOSTAT_AWL: ((40.0, 90.0), (54.0, 99.0)),
    THERMOSTAT_HYDROSTAT: ((80.0, 130.0), (40.0, 85.0)),
    THERMOSTAT_DRY_CONTACT: ((40.0, 90.0), (54.0, 99.0)),
}

SETPOINT_RANGE_SCHEMA = cv.Schema(
    {
        cv.Optional(CONF_MIN): cv.float_range(min=0.0, max=200.0),
        cv.Optional(CONF_MAX): cv.float_range(min=0.0, max=200.0),
    }
)

OVERRIDES_SCHEMA = cv.Schema(
    {
        # Tri-state: absent = auto-detect, true/false = force.
        cv.Optional(CONF_AXB): cv.boolean,
        cv.Optional(CONF_VS_DRIVE): cv.boolean,
        cv.Optional(CONF_IZ2): cv.boolean,
        cv.Optional(CONF_IZ2_ZONES): cv.int_range(min=0, max=6),
        cv.Optional(CONF_WATER_TEMPS_SWAPPED): cv.boolean,
        # Partial ranges are allowed: the other bound comes from the profile.
        cv.Optional(CONF_HEATING_SETPOINT): SETPOINT_RANGE_SCHEMA,
        cv.Optional(CONF_COOLING_SETPOINT): SETPOINT_RANGE_SCHEMA,
    }
)


def validate_zone(value):
    """Validate zone number is 1-6."""
    value = cv.int_(value)
    if value < 1 or value > 6:
        raise cv.Invalid("Zone number must be between 1 and 6")
    return value


def _move_legacy(config, old_key, new_key, label):
    """Move a legacy flat key into overrides, rejecting conflicting duplicates."""
    overrides = config.setdefault(CONF_OVERRIDES, {})
    if old_key not in config:
        return
    if new_key in overrides:
        raise cv.Invalid(
            f"Use either '{old_key}' or 'overrides.{new_key}', not both ({label})"
        )
    overrides[new_key] = config.pop(old_key)


def _move_legacy_range(config, range_key, legacy_min, legacy_max):
    """Move legacy flat min/max keys into overrides.<range_key>."""
    overrides = config.setdefault(CONF_OVERRIDES, {})
    rng = dict(overrides.get(range_key, {}))

    for legacy_key, short_key in ((legacy_min, CONF_MIN), (legacy_max, CONF_MAX)):
        if legacy_key not in config:
            continue
        if short_key in rng:
            raise cv.Invalid(
                f"Use either '{legacy_key}' or "
                f"'overrides.{range_key}.{short_key}', not both"
            )
        rng[short_key] = config.pop(legacy_key)

    if rng:
        overrides[range_key] = rng


def resolve_hardware_profile(config):
    """Normalise profiles, overrides and legacy aliases into one config."""
    if CONF_HAS_AWL_THERMOSTAT in config:
        if CONF_THERMOSTAT in config:
            raise cv.Invalid(
                "Use either 'has_awl_thermostat' or 'thermostat', not both"
            )
        # false used to be a no-op; map it to the explicit status-only profile.
        config[CONF_THERMOSTAT] = (
            THERMOSTAT_AWL
            if config.pop(CONF_HAS_AWL_THERMOSTAT)
            else THERMOSTAT_DRY_CONTACT
        )

    _move_legacy(config, CONF_HAS_AXB, CONF_AXB, "AXB detection")
    _move_legacy(config, CONF_HAS_VS_DRIVE, CONF_VS_DRIVE, "VS drive detection")
    _move_legacy(config, CONF_HAS_IZ2, CONF_IZ2, "IZ2 detection")
    _move_legacy(config, CONF_NUM_IZ2_ZONES, CONF_IZ2_ZONES, "IZ2 zone count")
    _move_legacy(
        config,
        CONF_WATER_TEMPS_SWAPPED,
        CONF_WATER_TEMPS_SWAPPED,
        "water temperature swap",
    )
    _move_legacy_range(
        config,
        CONF_HEATING_SETPOINT,
        CONF_HEATING_SETPOINT_MIN,
        CONF_HEATING_SETPOINT_MAX,
    )
    _move_legacy_range(
        config,
        CONF_COOLING_SETPOINT,
        CONF_COOLING_SETPOINT_MIN,
        CONF_COOLING_SETPOINT_MAX,
    )

    profile = config.setdefault(CONF_THERMOSTAT, THERMOSTAT_AUTO)
    overrides = config.setdefault(CONF_OVERRIDES, {})

    (heat_min, heat_max), (cool_min, cool_max) = THERMOSTAT_SETPOINT_RANGES[profile]

    heating = overrides.get(CONF_HEATING_SETPOINT, {})
    heating_min = float(heating.get(CONF_MIN, heat_min))
    heating_max = float(heating.get(CONF_MAX, heat_max))
    cooling = overrides.get(CONF_COOLING_SETPOINT, {})
    cooling_min = float(cooling.get(CONF_MIN, cool_min))
    cooling_max = float(cooling.get(CONF_MAX, cool_max))

    if heating_min >= heating_max:
        raise cv.Invalid(
            f"Heating setpoint range must run low to high "
            f"(got {heating_min:g} >= {heating_max:g} °F)"
        )
    if cooling_min >= cooling_max:
        raise cv.Invalid(
            f"Cooling setpoint range must run low to high "
            f"(got {cooling_min:g} >= {cooling_max:g} °F)"
        )

    # Resolved values handed to the C++ component.
    config[CONF_HEATING_SETPOINT_MIN] = heating_min
    config[CONF_HEATING_SETPOINT_MAX] = heating_max
    config[CONF_COOLING_SETPOINT_MIN] = cooling_min
    config[CONF_COOLING_SETPOINT_MAX] = cooling_max
    config[CONF_WATER_TEMPS_SWAPPED] = overrides.get(
        CONF_WATER_TEMPS_SWAPPED, False
    )
    return config


waterfurnace_aurora_ns = cg.esphome_ns.namespace("waterfurnace_aurora")
WaterFurnaceAurora = waterfurnace_aurora_ns.class_(
    "WaterFurnaceAurora", cg.PollingComponent, uart.UARTDevice
)

CONFIG_SCHEMA = cv.All(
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
            # Unit/controller profile. auto keeps the existing version-based
            # detection; the others force the thermostat path on or off.
            cv.Optional(CONF_THERMOSTAT): cv.one_of(
                THERMOSTAT_AUTO,
                THERMOSTAT_AWL,
                THERMOSTAT_HYDROSTAT,
                THERMOSTAT_DRY_CONTACT,
                lower=True,
            ),
            cv.Optional(CONF_OVERRIDES): OVERRIDES_SCHEMA,
            # --- Legacy flat keys (aliases; resolve_hardware_profile moves them) ---
            cv.Optional(CONF_HAS_AXB): cv.boolean,
            cv.Optional(CONF_HAS_VS_DRIVE): cv.boolean,
            cv.Optional(CONF_HAS_IZ2): cv.boolean,
            cv.Optional(CONF_HAS_AWL_THERMOSTAT): cv.boolean,
            cv.Optional(CONF_NUM_IZ2_ZONES): cv.int_range(min=0, max=6),
            cv.Optional(CONF_WATER_TEMPS_SWAPPED): cv.boolean,
            cv.Optional(CONF_HEATING_SETPOINT_MIN): cv.float_range(
                min=0.0, max=200.0
            ),
            cv.Optional(CONF_HEATING_SETPOINT_MAX): cv.float_range(
                min=0.0, max=200.0
            ),
            cv.Optional(CONF_COOLING_SETPOINT_MIN): cv.float_range(
                min=0.0, max=200.0
            ),
            cv.Optional(CONF_COOLING_SETPOINT_MAX): cv.float_range(
                min=0.0, max=200.0
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA),
    resolve_hardware_profile,
)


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

    cg.add(
        var.set_thermostat_profile(
            THERMOSTAT_PROFILE_IDS[config[CONF_THERMOSTAT]]
        )
    )

    overrides = config.get(CONF_OVERRIDES, {})
    if CONF_AXB in overrides:
        cg.add(var.set_axb_override(overrides[CONF_AXB]))
    if CONF_VS_DRIVE in overrides:
        cg.add(var.set_vs_drive_override(overrides[CONF_VS_DRIVE]))
    if CONF_IZ2 in overrides:
        cg.add(var.set_iz2_override(overrides[CONF_IZ2]))
    if CONF_IZ2_ZONES in overrides:
        cg.add(var.set_iz2_zones_override(overrides[CONF_IZ2_ZONES]))

    cg.add(var.set_water_temps_swapped(config[CONF_WATER_TEMPS_SWAPPED]))
    cg.add(
        var.set_heating_setpoint_range(
            config[CONF_HEATING_SETPOINT_MIN], config[CONF_HEATING_SETPOINT_MAX]
        )
    )
    cg.add(
        var.set_cooling_setpoint_range(
            config[CONF_COOLING_SETPOINT_MIN], config[CONF_COOLING_SETPOINT_MAX]
        )
    )
