#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_timer.h"
#include "driver/mcpwm_types.h"
#include "foc.h"
#include "driver/mcpwm_prelude.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include <stdbool.h>
#include "math.h"

mcpwm_timer_handle_t timer;
mcpwm_oper_handle_t operator_u;
mcpwm_oper_handle_t operator_v;
mcpwm_oper_handle_t operator_w;
mcpwm_cmpr_handle_t comparator_u;
mcpwm_cmpr_handle_t comparator_v;
mcpwm_cmpr_handle_t comparator_w;
mcpwm_gen_handle_t generator_u;
mcpwm_gen_handle_t generator_v;
mcpwm_gen_handle_t generator_w;

#define EXAMPLE_FOC_DRV_EN_GPIO          12
#define EXAMPLE_FOC_PWM_U_GPIO           32
#define EXAMPLE_FOC_PWM_V_GPIO           33
#define EXAMPLE_FOC_PWM_W_GPIO           25

#define FOC_MCPWM_TIMER_RESOLUTION_HZ   10000000    // 10MHz, 1 tick = 0.1us
#define FOC_MCPWM_PERIOD                500         // 500 * 0.1us = 50us, 20KHz
#define FOC_WAVE_FREQ                   5           // 目标电角频率，先设置为5Hz，对应较低的机械转速
#define EXAMPLE_FOC_WAVE_AMPL           3.0f        // 单位：伏，先给3V，电机能轻轻转

#define PI 3.14

static const char *TAG = "my_foc";

void bsp_bridge_driver_init(void)
{
    gpio_config_t drv_en_config = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = 1ULL << EXAMPLE_FOC_DRV_EN_GPIO,
    };
    ESP_ERROR_CHECK(gpio_config(&drv_en_config));
}

void bsp_bridge_driver_enable(bool enable)
{
    ESP_LOGI(TAG, "%s MOSFET gate", enable ? "Enable" : "Disable");
    gpio_set_level(EXAMPLE_FOC_DRV_EN_GPIO, enable);
}

bool inverter_update_cb(mcpwm_timer_handle_t timer, const mcpwm_timer_event_data_t *edata, void *user_ctx)
{
    BaseType_t task_yield = pdFALSE;
    xSemaphoreGiveFromISR(*((SemaphoreHandle_t *)user_ctx), &task_yield);
    return task_yield;
}

void app_main(void)
{
    SemaphoreHandle_t update_semaphore = xSemaphoreCreateCounting(1, 0);

    mcpwm_timer_config_t timer_config = {
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .group_id = 0,
        .resolution_hz = FOC_MCPWM_TIMER_RESOLUTION_HZ,
        .period_ticks = FOC_MCPWM_PERIOD,
    };
    mcpwm_new_timer(&timer_config, &timer);

    // U相
    mcpwm_operator_config_t operator_config = { .group_id = 0 };
    mcpwm_new_operator(&operator_config, &operator_u);
    mcpwm_operator_connect_timer(operator_u, timer);

    mcpwm_comparator_config_t comparator_config = { .flags.update_cmp_on_tez = true };
    mcpwm_new_comparator(operator_u, &comparator_config, &comparator_u);
    mcpwm_comparator_set_compare_value(comparator_u, 0);

    mcpwm_generator_config_t generator_config = { .gen_gpio_num = EXAMPLE_FOC_PWM_U_GPIO };
    mcpwm_new_generator(operator_u, &generator_config, &generator_u);
    mcpwm_generator_set_action_on_compare_event(generator_u,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator_u, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(generator_u,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparator_u, MCPWM_GEN_ACTION_LOW));

    // V相
    mcpwm_new_operator(&operator_config, &operator_v);
    mcpwm_operator_connect_timer(operator_v, timer);

    mcpwm_new_comparator(operator_v, &comparator_config, &comparator_v);
    mcpwm_comparator_set_compare_value(comparator_v, 0);

    generator_config.gen_gpio_num = EXAMPLE_FOC_PWM_V_GPIO;
    mcpwm_new_generator(operator_v, &generator_config, &generator_v);
    mcpwm_generator_set_action_on_compare_event(generator_v,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator_v, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(generator_v,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparator_v, MCPWM_GEN_ACTION_LOW));

    // W相
    mcpwm_new_operator(&operator_config, &operator_w);
    mcpwm_operator_connect_timer(operator_w, timer);

    mcpwm_new_comparator(operator_w, &comparator_config, &comparator_w);
    mcpwm_comparator_set_compare_value(comparator_w, 0);

    generator_config.gen_gpio_num = EXAMPLE_FOC_PWM_W_GPIO;
    mcpwm_new_generator(operator_w, &generator_config, &generator_w);
    mcpwm_generator_set_action_on_compare_event(generator_w,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator_w, MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(generator_w,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, comparator_w, MCPWM_GEN_ACTION_LOW));

    mcpwm_timer_event_callbacks_t cbs = {
        .on_full = inverter_update_cb,
    };
    mcpwm_timer_register_event_callbacks(timer, &cbs, &update_semaphore);

    mcpwm_timer_enable(timer);
    mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP);

    // Enable gate driver chip
    bsp_bridge_driver_init();
    bsp_bridge_driver_enable(true);

    float voltage_ramp = 0.0f; // 引入电压斜坡变量
    float elec_theta_rad = 0.0f;

    uint32_t loop_counter = 0;
    ESP_LOGI(TAG, "Start FOC");
    while (true) {
        xSemaphoreTake(update_semaphore, portMAX_DELAY);

        float dt = (float)FOC_MCPWM_PERIOD / FOC_MCPWM_TIMER_RESOLUTION_HZ;

        // 1. 电角度积分
        elec_theta_rad += FOC_WAVE_FREQ * 2 * PI * dt;
        if (elec_theta_rad >= 2 * PI) {
            elec_theta_rad -= 2 * PI;
        }

        // 2. 电压幅值慢慢拉升，防止电机抖动
        if (voltage_ramp < EXAMPLE_FOC_WAVE_AMPL) {
            voltage_ramp += 0.02f;
            if (voltage_ramp > EXAMPLE_FOC_WAVE_AMPL) {
                voltage_ramp = EXAMPLE_FOC_WAVE_AMPL;
            }
        }

        // 3. 生成 dq 电压指令
        foc_dq_coord_t dq_out;
        dq_out.d = 0.0f;
        dq_out.q = voltage_ramp; // 只给q轴加电压，让电机产生转矩

        // 4. 逆Park -> αβ
        foc_ab_coord_t ab_out;
        foc_inverse_park_transform(&dq_out, &ab_out, elec_theta_rad);

        // 5. 逆Clarke -> 三相电压
        foc_uvw_coord_t uvw_out;
        foc_inverse_clrake_transform(&ab_out, &uvw_out);

        // 6. 电压转占空比
        // ====== 映射 (适用于 up-down / center-aligned 模式) ======
        float Vdc = 12.0f;  // 母线电压（建议测量真实值）
        float halfV = Vdc * 0.5f;

        // 1) 限幅到 [-Vdc/2, +Vdc/2]
        if (uvw_out.u >  halfV) uvw_out.u =  halfV;
        if (uvw_out.u < -halfV) uvw_out.u = -halfV;
        if (uvw_out.v >  halfV) uvw_out.v =  halfV;
        if (uvw_out.v < -halfV) uvw_out.v = -halfV;
        if (uvw_out.w >  halfV) uvw_out.w =  halfV;
        if (uvw_out.w < -halfV) uvw_out.w = -halfV;

        // 2) 规范化到 [-0.5, +0.5] (除以 Vdc)
        // 然后映射到 [0 .. period/2] 并以 period/4 居中
        float half_period   = (float)FOC_MCPWM_PERIOD * 0.5f;   // 例如 500
        float quarter_period= (float)FOC_MCPWM_PERIOD * 0.25f;  // 例如 250

        float norm_u = uvw_out.u / Vdc; // ∈ [-0.5, +0.5]
        float norm_v = uvw_out.v / Vdc;
        float norm_w = uvw_out.w / Vdc;

        int32_t cmp_u = (int32_t)(norm_u * half_period + quarter_period + 0.5f);
        int32_t cmp_v = (int32_t)(norm_v * half_period + quarter_period + 0.5f);
        int32_t cmp_w = (int32_t)(norm_w * half_period + quarter_period + 0.5f);

        // 3) 最后再裁剪，保证不会越界（严格限制到 [0, half_period]）
        int32_t max_cmp = (int32_t)half_period;
        if (cmp_u < 0) {
            cmp_u = 0;
        } else if (cmp_u > max_cmp) {
            cmp_u = max_cmp;
        }
        if (cmp_v < 0) {
            cmp_v = 0; 
        } else if (cmp_v > max_cmp) {
            cmp_v = max_cmp;
        }
        if (cmp_w < 0) {
            cmp_w = 0; 
        } else if (cmp_w > max_cmp) {
            cmp_w = max_cmp;
        }

        // 4) 打印（可选，降低频率）
        if ((loop_counter++ & 0x2FF) == 0) {
            ESP_LOGI(TAG, "UVW volts: %7.3f, %7.3f, %7.3f | cmp: %ld, %ld, %ld",
                    uvw_out.u, uvw_out.v, uvw_out.w, cmp_u, cmp_v, cmp_w);
        }

        // 5) 写入比较器
        mcpwm_comparator_set_compare_value(comparator_u, (uint32_t)cmp_u);
        mcpwm_comparator_set_compare_value(comparator_v, (uint32_t)cmp_v);
        mcpwm_comparator_set_compare_value(comparator_w, (uint32_t)cmp_w);
    }

    bsp_bridge_driver_enable(false);
}
