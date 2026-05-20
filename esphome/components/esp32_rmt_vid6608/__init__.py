from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import esp32, esp32_rmt, number
from esphome.components.esp32 import include_builtin_idf_component
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_NUMBER, CONF_POSITION, CONF_SPEED, CONF_VALUE

CODEOWNERS = ["@pgolovachev"]
DEPENDENCIES = ["esp32"]
MULTI_CONF = True

CONF_F_PIN = "f_pin"
CONF_CW_PIN = "cw_pin"
CONF_MAX_STEPS = "max_steps"

esp32_rmt_vid6608_ns = cg.esphome_ns.namespace("esp32_rmt_vid6608")
ESP32RMTVid6608 = esp32_rmt_vid6608_ns.class_("ESP32RMTVid6608", cg.Component)
MotorPositionNumber = esp32_rmt_vid6608_ns.class_(
    "MotorPositionNumber", number.Number, cg.Component
)

ResetAction = esp32_rmt_vid6608_ns.class_("ResetAction", automation.Action)
SetValueAction = esp32_rmt_vid6608_ns.class_("SetValueAction", automation.Action)

CONFIG_SCHEMA = cv.All(
    esp32.only_on_variant(
        unsupported=list(esp32_rmt.VARIANTS_NO_RMT),
        msg_prefix="ESP32 RMT VID6608",
    ),
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ESP32RMTVid6608),
            cv.Required(CONF_F_PIN): pins.internal_gpio_output_pin_schema,
            cv.Required(CONF_CW_PIN): pins.internal_gpio_output_pin_schema,
            cv.Optional(CONF_MAX_STEPS, default=1000): cv.positive_not_null_int,
            # speed in steps/sec; limited by 15-bit RMT duration at 1 MHz clock
            cv.Optional(CONF_SPEED, default=400): cv.int_range(min=31, max=10000),
            cv.Optional(CONF_POSITION): number.number_schema(
                MotorPositionNumber
            ).extend(cv.COMPONENT_SCHEMA),
        }
    ).extend(cv.COMPONENT_SCHEMA),
)


async def to_code(config):
    include_builtin_idf_component("esp_driver_rmt")

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_f_pin(config[CONF_F_PIN][CONF_NUMBER]))
    cg.add(var.set_cw_pin(config[CONF_CW_PIN][CONF_NUMBER]))
    cg.add(var.set_max_steps(config[CONF_MAX_STEPS]))
    cg.add(var.set_speed(config[CONF_SPEED]))

    if CONF_POSITION in config:
        num = await number.new_number(
            config[CONF_POSITION],
            var,  # MotorPositionNumber(ESP32RMTVid6608 *parent)
            min_value=0,
            max_value=config[CONF_MAX_STEPS],
            step=1,
        )
        await cg.register_component(num, config[CONF_POSITION])
        cg.add(var.set_position_number(num))


@automation.register_action(
    "esp32_rmt_vid6608.reset",
    ResetAction,
    automation.maybe_simple_id({cv.GenerateID(): cv.use_id(ESP32RMTVid6608)}),
    synchronous=True,
)
async def reset_action_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    return cg.new_Pvariable(action_id, template_arg, parent)


@automation.register_action(
    "esp32_rmt_vid6608.set_value",
    SetValueAction,
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(ESP32RMTVid6608),
            cv.Required(CONF_VALUE): cv.templatable(cv.int_),
        }
    ),
    synchronous=True,
)
async def set_value_action_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    var = cg.new_Pvariable(action_id, template_arg, parent)
    template_ = await cg.templatable(config[CONF_VALUE], args, cg.int32)
    cg.add(var.set_value(template_))
    return var
