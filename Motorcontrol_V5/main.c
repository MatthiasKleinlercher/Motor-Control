
/*******************************************************************************
 * Optimized main.c template for PSOC™ Control C3 motor control
 *
 * Goal:
 * - keep the original high-level FSM idea
 * - support block commutation + FOC sensored + FOC sensorless
 * - reduce CPU load significantly
 *
 * Important:
 * - This file is written as a practical replacement template for your project.
 * - Generated peripheral names from Device Configurator / Solution Personality
 *   must match your project.
 * - I intentionally kept the code in one file so you can compare it with your
 *   current main.c and migrate step by step.
 * - The user said they will create the new project configuration themselves.
 *
 * Main optimization principles used here:
 * 1) No endless printf loop in main()
 * 2) Fast control work only in fast ISR
 * 3) FSM / buttons / UART streaming only in slow ISR
 * 4) PWM writes are buffered and grouped
 * 5) Block commutation does not repeatedly toggle unchanged PWM state
 * 6) ADC callback parses data once and reuses the result
 * 7) Hall ISR is kept short
 * 8) main() sleeps with __WFI()
 *
 * Recommended peripheral strategy from Infineon docs:
 * - Fast loop from ADC high-priority group end-of-conversion
 * - Slow loop from separate TCPWM timer
 * - ADC high-priority group = phase currents
 * - ADC low-priority group = Vdc, pot, temperatures
 ******************************************************************************/

/*******************************************************************************
 * Includes
 ******************************************************************************/
#include "cy_device.h"
#include "cy_pdl.h"
#include "cybsp.h"
#include "cy_retarget_io.h"

#include "cy_cordic.h"
#include "cy_dma.h"
#include "cy_gpio.h"
#include "cy_hppass.h"
#include "cy_hppass_ac.h"
#include "cy_hppass_sar.h"
#include "cy_scb_uart.h"
#include "cy_sysclk.h"
#include "cy_sysint.h"
#include "cy_syslib.h"
#include "cy_tcpwm.h"
#include "cy_tcpwm_counter.h"
#include "cy_tcpwm_pwm.h"
#include "cy_utils.h"

#include "cycfg_clocks.h"
#include "cycfg_peripherals.h"
#include "cycfg_pins.h"
#include "cycfg_routing.h"

#include "gpio_psc3_e_lqfp_80.h"
#include "mtb_hal.h"
#include "psc3m5fds2afq1_s.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*******************************************************************************
 * Build-time configuration
 ******************************************************************************/

/* Set to 1 if the fast control loop shall run directly at ADC high-priority
 * end-of-group conversion.
 * Set to 0 if you want a separate timer ISR to call motor_fast_step().
 *
 * For minimum latency and lower interrupt count, 1 is preferred.
 */
#ifndef FAST_LOOP_FROM_ADC
#define FAST_LOOP_FROM_ADC            (1U)
#endif

/* Debug stream throttling */
#ifndef DEBUG_STREAM_HZ
#define DEBUG_STREAM_HZ               (100U)
#endif

/* Slow loop rate used for state machine, buttons, UART */
#ifndef SLOW_LOOP_HZ
#define SLOW_LOOP_HZ                  (1000U)
#endif

/*******************************************************************************
 * Constants
 ******************************************************************************/
#define SYS_FREQ_HZ                   (240000000UL)

#define PI_F                          (3.14159265358979323846f)
#define TWO_PI_F                      (6.28318530717958647692f)
#define HALF_PI_F                     (1.57079632679489661923f)

#define TWO_OVER_THREE_F              (0.6666666667f)
#define ONE_OVER_THREE_F              (0.3333333333f)
#define SQRT3_OVER_2_F                (0.8660254038f)
#define ONE_OVER_SQRT3_F              (0.5773502692f)

#define VBUS_DEFAULT                  (36.0f)
#define CONTROLLER_TS                 (0.00004f)

#define MOTOR_RS                      (0.035f)
#define MOTOR_LS                      (0.000086f)

#define OPEN_LOOP_TIME_S              (5.0f)
#define OPEN_LOOP_WE_TARGET           (200.0f)
#define OPEN_LOOP_WE_MAX              (628.0f)
#define OPEN_LOOP_START_DUTY          (0.20f)

#define DBG_STARTBYTE                 (0xAAu)

/* Block commutation */
#define LUT_SIZE                      (6U)
#define PHASE_U                       (0U)
#define PHASE_V                       (1U)
#define PHASE_W                       (2U)

#define PHASE_HIGH                    (1)
#define PHASE_LOW                     (-1)
#define PHASE_OFF                     (0)

/* Prealignment */
#define M_COARSE                      (0.002f)
#define M_FINE                        (0.003f)
#define M_POL                         (0.004f)

#define INJ_ON_CYCLES_COARSE         (300)
#define INJ_OFF_CYCLES_COARSE        (400)
#define INJ_ON_CYCLES_FINE           (300)
#define INJ_OFF_CYCLES_FINE          (400)
#define INJ_ON_CYCLES_POL            (300)
#define INJ_OFF_CYCLES_POL           (400)

/*******************************************************************************
 * Helper macros
 ******************************************************************************/
#define ARRAY_SIZE(x) ((uint32_t)(sizeof(x) / sizeof((x)[0])))

/*******************************************************************************
 * Types
 ******************************************************************************/
typedef enum
{
    SYSTEM_OFF,
    SYSTEM_INIT,
    SYSTEM_ENABLE,
    SYSTEM_READY,

    SYSTEM_STARTUP_FOC_PREALIGN,
    SYSTEM_STARTUP_FOC_OPENLOOP,
    SYSTEM_RUN_FOC,
    SYSTEM_SHUTDOWN_FOC_CMD,
    SYSTEM_SHUTDOWN_FOC,

    SYSTEM_STARTUP_BLOCK,
    SYSTEM_RUN_BLOCK,
    SYSTEM_SHUTDOWN_BLOCK_CMD,
    SYSTEM_SHUTDOWN_BLOCK,

    SYSTEM_DISABLE,
    SYSTEM_FAULT
} system_state_t;

typedef enum
{
    FOC_SENSORED,
    FOC_SENSORLESS
} foc_feedback_t;

typedef enum
{
    FOC_IQ_CONTROLLED,
    FOC_SPEED_CONTROLLED
} foc_controller_t;

typedef enum
{
    ENABLE_SYSTEM,
    DISABLE_SYSTEM,
    SWITCH_CTRL_METHOD,
    SWITCH_CONTROLLER_METHOD,
    START_FOC,
    START_BLOCK,
    STOP_FOC,
    STOP_BLOCK,
    ENABLE_REQ,
    DISABLE_REQ,
    NO_REQ
} system_req_t;

typedef struct
{
    float kp;
    float ki;
    float Ts;
    float out_min;
    float out_max;

    float integrator;
    float out;
} pi_t;

typedef struct
{
    float iu;
    float iv;
    float iw;
    float idc;

    float vu;
    float vv;
    float vw;
    float vdc;

    uint16_t pcb_temp_raw;
    uint16_t bldc_temp_raw;
} adc_meas_t;

typedef struct
{
    float alpha;
    float beta;
} ab_t;

typedef struct
{
    float d;
    float q;
} dq_t;

typedef enum
{
    INJ_IDLE,
    INJ_NEXT,
    INJ_ON,
    INJ_OFF,
    INJ_DONE
} inj_state_t;

typedef struct
{
    inj_state_t st;

    float theta_list[16];
    float peaks[16];
    uint8_t theta_count;
    uint8_t idx;

    float inj_m;
    int32_t on_cycles;
    int32_t off_cycles;

    uint8_t stage;
    float theta_est_rad;
    bool theta_polar_is_north;

    volatile float theta_e_rad_final;
    volatile bool theta_e_rad_final_ready;
} prealign_t;

typedef struct
{
    volatile uint8_t lut_idx;
    volatile uint8_t prev_lut_idx;
    volatile int8_t direction;

    volatile uint32_t prev_count;
    volatile bool overflow;
    volatile uint32_t last_edge_cnt;

    volatile float we_hall;
    volatile float theta_sector;
    volatile float correct_theta;
    volatile bool correct_angle_set;
} hall_meas_t;

typedef struct
{
    float Ts;
    float Rs;
    float L_est;
    float obs_leak_rad;

    float pll_zeta;
    float pll_bw_rad;
    float kp;
    float ki;

    float max_omega;
    float max_integrator;
    float min_flux;

    float flux_alpha;
    float flux_beta;
    float flux_r_alpha;
    float flux_r_beta;
    float flux_d;
    float flux_q;

    float error;
    float integrator;

    float theta;
    float omega;

    uint8_t initialized;
} mc_pll_t;

typedef struct
{
    float ibus;
    float vbus;
    float id;
    float iq;
    float we_ref;
    float we;
    float we_hall;
    float we_obs;
    float th_obs;
    float th_hall;
    float vd;
    float vq;
    float iq_ref;
    float duty;
    uint32_t pcb_temp;
    uint32_t bldc_temp;
} print_t;

typedef struct
{
    system_state_t state;
    system_req_t request;

    foc_feedback_t foc_feedback;
    foc_controller_t foc_controller;

    uint8_t direction_cw;

    adc_meas_t adc;
    hall_meas_t hall;
    prealign_t prealign;
    mc_pll_t pll;

    pi_t pi_id;
    pi_t pi_iq;
    pi_t pi_speed;
    pi_t pi_block;

    float theta_e;
    float we_e;
    float vd_cmd;
    float vq_cmd;
    float iq_ref_mag;
    float block_duty;

    bool pwm_enabled;
    bool bridge_enabled;
    bool fast_loop_enabled;
    bool hall_irqs_enabled;

    uint32_t pwm_period;
    uint32_t slow_loop_ticks;
    uint32_t debug_divider;

    uint8_t phase_mode_cache[3];

    print_t dbg;
} motor_ctrl_t;

/*******************************************************************************
 * Generated / system interrupt config
 ******************************************************************************/
static cy_stc_sysint_t Controller_counter_intr_config = { .intrSrc = Controller_Counter_IRQ,      .intrPriority = 2U };
static cy_stc_sysint_t Speed_Measurment_intr_config   = { .intrSrc = Speed_Measurment_Counter_IRQ, .intrPriority = 3U };
static cy_stc_sysint_t hall_isr3_config               = { .intrSrc = ioss_interrupts_sec_gpio_8_IRQn, .intrPriority = 0U };
static cy_stc_sysint_t hall_isr12_config              = { .intrSrc = ioss_interrupts_sec_gpio_9_IRQn, .intrPriority = 0U };
static cy_stc_sysint_t fifo_isr_cfg                   = { .intrSrc = pass_interrupt_fifos_IRQn, .intrPriority = 1U };
static cy_stc_sysint_t pwm_reload_intr_config         = { .intrSrc = PWM_Counter_U_IRQ, .intrPriority = 4U };
static cy_stc_sysint_t Safety_intr_config             = { .intrSrc = Safety_Counter_IRQ, .intrPriority = 5U };
static cy_stc_sysint_t Message_counter_intr_config    = { .intrSrc = Message_Counter_IRQ, .intrPriority = 6U };

/*******************************************************************************
 * Debug UART
 ******************************************************************************/
static cy_stc_scb_uart_context_t DEBUG_UART_context;
static mtb_hal_uart_t DEBUG_UART_hal_obj;

/*******************************************************************************
 * Global user-visible control variables (keep for ELF / GUI compatibility)
 ******************************************************************************/
volatile float We_ref          = 0.0f;
volatile float We              = 0.0f;
volatile float Iq_ref          = 0.0f;
volatile float Iq              = 0.0f;
volatile float Id              = 0.0f;
volatile float Vd              = 0.0f;
volatile float Vq              = 0.0f;
volatile float Duty            = 0.0f;
volatile float PCB_Temp        = 0.0f;
volatile float BLDC_Temp       = 0.0f;
volatile float I_Bus           = 0.0f;
volatile float V_Bus           = 0.0f;
volatile float Va              = 0.0f;
volatile float Vb              = 0.0f;
volatile float Vc              = 0.0f;
volatile float Ia              = 0.0f;
volatile float Ib              = 0.0f;
volatile float Ic              = 0.0f;

volatile uint8_t Enable        = 0U;
volatile uint8_t Direction_CW  = 0U;
volatile uint8_t FOC           = 1U;
volatile uint8_t Torque_Controlled = 0U;
volatile uint8_t Start         = 0U;
volatile uint8_t Sensored      = 1U;

/*******************************************************************************
 * Global runtime object
 ******************************************************************************/
static motor_ctrl_t g_mc;

/*******************************************************************************
 * Hall LUTs
 ******************************************************************************/
static const uint8_t hall_to_lut[8] =
{
    255U, /* 000 */
    5U,   /* 001 */
    3U,   /* 010 */
    4U,   /* 011 */
    1U,   /* 100 */
    0U,   /* 101 */
    2U,   /* 110 */
    255U  /* 111 */
};

static const float lut_to_theta[6] =
{
    0.26179939f,
    1.57079633f,
    2.87979327f,
   -2.87979327f,
   -1.57079633f,
   -0.26179939f
};

static const float lut_to_theta_sector[6] =
{
    0.0f,
    1.04719755f,
    2.09439510f,
    3.14159265f,
   -2.09439510f,
   -1.04719755f
};

/*******************************************************************************
 * Block commutation tables
 ******************************************************************************/
static const int8_t block_lut_cw[LUT_SIZE][3] =
{
    { PHASE_HIGH, PHASE_HIGH, PHASE_LOW  },
    { PHASE_LOW,  PHASE_HIGH, PHASE_LOW  },
    { PHASE_LOW,  PHASE_HIGH, PHASE_HIGH },
    { PHASE_LOW,  PHASE_LOW,  PHASE_HIGH },
    { PHASE_HIGH, PHASE_LOW,  PHASE_HIGH },
    { PHASE_HIGH, PHASE_LOW,  PHASE_LOW  }
};

static const int8_t block_lut_ccw[LUT_SIZE][3] =
{
    { PHASE_HIGH, PHASE_LOW,  PHASE_HIGH },
    { PHASE_HIGH, PHASE_LOW,  PHASE_LOW  },
    { PHASE_HIGH, PHASE_HIGH, PHASE_LOW  },
    { PHASE_LOW,  PHASE_HIGH, PHASE_LOW  },
    { PHASE_LOW,  PHASE_HIGH, PHASE_HIGH },
    { PHASE_LOW,  PHASE_LOW,  PHASE_HIGH }
};

/*******************************************************************************
 * Forward declarations
 ******************************************************************************/
static void init_system(void);
static void enable_system_hw(void);
static void disable_system_hw(void);

static void motor_fast_step(const adc_meas_t *m);
static void motor_slow_step(void);

static void panel_command_step(void);
static void system_fsm_step(void);
static void debug_stream_step(void);

static void pwm_all_enable(void);
static void pwm_all_disable(void);
static void pwm_write_compare_buf(uint32_t cmp_u, uint32_t cmp_v, uint32_t cmp_w);
static void pwm_swap_all(void);
static void low_sides_all_on(void);
static void high_sides_all_on(void);

static void block_apply(float duty, uint8_t lut_idx, bool ccw);
static void svpwm_apply_abc(float va, float vb, float vc, float vdc, float overmod);
static void apply_voltage_vector(float theta_rad, float m);

static void prealign_start(void);
static void prealign_step_pwm(void);

static void pi_init_id(pi_t *c, float v_init);
static void pi_init_iq(pi_t *c, float v_init);
static void pi_init_speed(pi_t *c);
static void pi_init_block(pi_t *c);
static float pi_step_aw(pi_t *c, float ref, float fb);

static void pll_init(mc_pll_t *pll,
                     float Ts,
                     float Rs,
                     float L_est,
                     float observer_leak_hz,
                     float pll_bw_hz,
                     float pll_zeta,
                     float max_omega_elec);
static void pll_reset(mc_pll_t *pll, float theta_init, float omega_init);
static void pll_seed(mc_pll_t *pll, float theta_e, float omega_e);
static void pll_update(mc_pll_t *pll, float u_alpha, float u_beta, float i_alpha, float i_beta);

static inline bool is_foc_active(system_state_t st);
static inline bool is_block_active(system_state_t st);

/*******************************************************************************
 * Small math helpers
 ******************************************************************************/
static inline float satf(float x, float mn, float mx)
{
    if (x < mn) return mn;
    if (x > mx) return mx;
    return x;
}

static inline float wrap_pi(float x)
{
    while (x >= PI_F)  { x -= TWO_PI_F; }
    while (x < -PI_F)  { x += TWO_PI_F; }
    return x;
}

static inline float deg2radf(float x)
{
    return x * (PI_F / 180.0f);
}

static inline void fast_sincosf(float theta, float *s, float *c)
{
    /* Optional future optimization:
     * replace by CORDIC-based implementation if you want to squeeze more CPU.
     */
    *s = sinf(theta);
    *c = cosf(theta);
}

static inline void clarke_ab(float ia, float ib, float ic, float *alpha, float *beta)
{
    *alpha = TWO_OVER_THREE_F * (ia - 0.5f * ib - 0.5f * ic);
    *beta  = TWO_OVER_THREE_F * (SQRT3_OVER_2_F * (ib - ic));
}

static inline void park_dq(float alpha, float beta, float s, float c, float *d, float *q)
{
    *d =  c * alpha + s * beta;
    *q = -s * alpha + c * beta;
}

static inline void inv_park_ab(float d, float q, float s, float c, float *alpha, float *beta)
{
    *alpha = c * d - s * q;
    *beta  = s * d + c * q;
}

static inline void inv_clarke_abc(float alpha, float beta, float *a, float *b, float *c)
{
    *a = alpha;
    *b = -0.5f * alpha + SQRT3_OVER_2_F * beta;
    *c = -0.5f * alpha - SQRT3_OVER_2_F * beta;
}

static inline int32_t argmax_f32(const float *a, int32_t n)
{
    int32_t idx = 0;
    for (int32_t i = 1; i < n; ++i)
    {
        if (a[i] > a[idx])
        {
            idx = i;
        }
    }
    return idx;
}

static inline bool is_foc_active(system_state_t st)
{
    return (st == SYSTEM_STARTUP_FOC_PREALIGN) ||
           (st == SYSTEM_STARTUP_FOC_OPENLOOP) ||
           (st == SYSTEM_RUN_FOC) ||
           (st == SYSTEM_SHUTDOWN_FOC_CMD) ||
           (st == SYSTEM_SHUTDOWN_FOC);
}

static inline bool is_block_active(system_state_t st)
{
    return (st == SYSTEM_STARTUP_BLOCK) ||
           (st == SYSTEM_RUN_BLOCK) ||
           (st == SYSTEM_SHUTDOWN_BLOCK_CMD) ||
           (st == SYSTEM_SHUTDOWN_BLOCK);
}

/*******************************************************************************
 * UART helper
 ******************************************************************************/
static void uart_send_bytes(const uint8_t *data, uint32_t len)
{
    for (uint32_t i = 0U; i < len; ++i)
    {
        Cy_SCB_UART_Put(DEBUG_UART_HW, data[i]);
    }
}

/*******************************************************************************
 * PWM helpers
 ******************************************************************************/
static void pwm_all_enable(void)
{
    if (g_mc.pwm_enabled)
    {
        return;
    }

    Cy_TCPWM_PWM_Enable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
    g_mc.pwm_enabled = true;
}

static void pwm_all_disable(void)
{
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_U_HW, PWM_Counter_U_NUM, 0u);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_V_HW, PWM_Counter_V_NUM, 0u);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_W_HW, PWM_Counter_W_NUM, 0u);
    pwm_swap_all();

    Cy_TCPWM_PWM_Disable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_W_HW, PWM_Counter_W_NUM);

    g_mc.phase_mode_cache[0] = 0xFFU;
    g_mc.phase_mode_cache[1] = 0xFFU;
    g_mc.phase_mode_cache[2] = 0xFFU;
    g_mc.pwm_enabled = false;
}

static void pwm_write_compare_buf(uint32_t cmp_u, uint32_t cmp_v, uint32_t cmp_w)
{
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_U_HW, PWM_Counter_U_NUM, cmp_u);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_V_HW, PWM_Counter_V_NUM, cmp_v);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_W_HW, PWM_Counter_W_NUM, cmp_w);
}

static void pwm_swap_all(void)
{
    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_W_HW, PWM_Counter_W_NUM);
}

static void low_sides_all_on(void)
{
    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_U_HW, PWM_Counter_U_NUM, 0U);
    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_V_HW, PWM_Counter_V_NUM, 0U);
    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_W_HW, PWM_Counter_W_NUM, 0U);
    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}

static void high_sides_all_on(void)
{
    const uint32_t pu = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    const uint32_t pv = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    const uint32_t pw = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_W_HW, PWM_Counter_W_NUM);

    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_U_HW, PWM_Counter_U_NUM, pu);
    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_V_HW, PWM_Counter_V_NUM, pv);
    Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_W_HW, PWM_Counter_W_NUM, pw);

    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}

static void pwm_apply_phase(TCPWM_Type *hw, uint32_t num, uint8_t phase, int8_t mode, uint32_t compare)
{
    const uint8_t prev = g_mc.phase_mode_cache[phase];

    /* Only touch enable/disable when mode changes */
    if (prev != (uint8_t)(mode & 0xFF))
    {
        if (mode == PHASE_OFF)
        {
            Cy_TCPWM_PWM_Disable(hw, num);
        }
        else
        {
            Cy_TCPWM_PWM_Enable(hw, num);
        }
        g_mc.phase_mode_cache[phase] = (uint8_t)(mode & 0xFF);
    }

    if (mode == PHASE_HIGH)
    {
        Cy_TCPWM_PWM_SetCompare0BufVal(hw, num, compare);
        Cy_TCPWM_TriggerCaptureOrSwap_Single(hw, num);
    }
    else if (mode == PHASE_LOW)
    {
        Cy_TCPWM_PWM_SetCompare0BufVal(hw, num, 0U);
        Cy_TCPWM_TriggerCaptureOrSwap_Single(hw, num);
    }
    else
    {
        /* nothing */
    }
}

static void block_apply(float duty, uint8_t lut_idx, bool ccw)
{
    if (lut_idx >= LUT_SIZE)
    {
        return;
    }

    const int8_t (*lut)[3] = ccw ? block_lut_ccw : block_lut_cw;
    const uint32_t cmp = (uint32_t)((float)g_mc.pwm_period * satf(duty, 0.0f, 0.99f));

    pwm_apply_phase(PWM_Counter_U_HW, PWM_Counter_U_NUM, PHASE_U, lut[lut_idx][PHASE_U], cmp);
    pwm_apply_phase(PWM_Counter_V_HW, PWM_Counter_V_NUM, PHASE_V, lut[lut_idx][PHASE_V], cmp);
    pwm_apply_phase(PWM_Counter_W_HW, PWM_Counter_W_NUM, PHASE_W, lut[lut_idx][PHASE_W], cmp);
}

static void svpwm_apply_abc(float va, float vb, float vc, float vdc, float overmod)
{
    float vmax = fmaxf(fmaxf(va, vb), vc);
    float vmin = fminf(fminf(va, vb), vc);
    float voff = -0.5f * (vmax + vmin);

    va += voff;
    vb += voff;
    vc += voff;

    if (overmod > 0.0f)
    {
        const float scale = 1.0f + 0.15f * satf(overmod, 0.0f, 1.0f);
        va *= scale;
        vb *= scale;
        vc *= scale;
    }

    const float vbus = (vdc > 1.0f) ? vdc : VBUS_DEFAULT;

    float da = satf(0.5f + va / vbus, 0.0f, 1.0f);
    float db = satf(0.5f + vb / vbus, 0.0f, 1.0f);
    float dc = satf(0.5f + vc / vbus, 0.0f, 1.0f);

    const uint32_t cmp_u = (uint32_t)((float)g_mc.pwm_period * da);
    const uint32_t cmp_v = (uint32_t)((float)g_mc.pwm_period * db);
    const uint32_t cmp_w = (uint32_t)((float)g_mc.pwm_period * dc);

    pwm_write_compare_buf(cmp_u, cmp_v, cmp_w);
    pwm_swap_all();
}

static void apply_voltage_vector(float theta_rad, float m)
{
    float v_alpha, v_beta;
    float va, vb, vc;

    theta_rad = wrap_pi(theta_rad);

    const float vmag = m * (g_mc.adc.vdc * ONE_OVER_SQRT3_F);
    v_alpha = vmag * cosf(theta_rad);
    v_beta  = vmag * sinf(theta_rad);

    inv_clarke_abc(v_alpha, v_beta, &va, &vb, &vc);
    svpwm_apply_abc(va, vb, vc, g_mc.adc.vdc, 0.0f);
}

/*******************************************************************************
 * PI controllers
 ******************************************************************************/
static void pi_init_id(pi_t *c, float v_init)
{
    c->ki         = 406.5f;
    c->kp         = 0.0175f;
    c->out_max    = VBUS_DEFAULT * 0.5f;
    c->out_min    = -VBUS_DEFAULT * 0.5f;
    c->Ts         = CONTROLLER_TS;
    c->integrator = v_init;
    c->out        = v_init;
}

static void pi_init_iq(pi_t *c, float v_init)
{
    c->ki         = 406.5f;
    c->kp         = 0.0175f;
    c->out_max    = VBUS_DEFAULT * 0.5f;
    c->out_min    = 0.001f;
    c->Ts         = CONTROLLER_TS;
    c->integrator = v_init;
    c->out        = v_init;
}

static void pi_init_speed(pi_t *c)
{
    c->ki         = 20.0f;
    c->kp         = 0.14f;
    c->out_max    = 45.0f;
    c->out_min    = 0.001f;
    c->Ts         = CONTROLLER_TS;
    c->integrator = 0.0f;
    c->out        = 0.0f;
}

static void pi_init_block(pi_t *c)
{
    c->ki         = 0.2f;
    c->kp         = 0.0015f;
    c->out_max    = 0.99f;
    c->out_min    = 0.0f;
    c->Ts         = CONTROLLER_TS;
    c->integrator = 0.0f;
    c->out        = 0.0f;
}

static float pi_step_aw(pi_t *c, float ref, float fb)
{
    const float e = ref - fb;

    /* Parallel PI with clamped integrator */
    const float p = c->kp * e;
    const float u_unsat = p + c->integrator;
    const float u_sat = satf(u_unsat, c->out_min, c->out_max);

    /* Simple anti-windup by conditional integration */
    if ((u_unsat == u_sat) ||
        ((u_unsat > u_sat) && (e < 0.0f)) ||
        ((u_unsat < u_sat) && (e > 0.0f)))
    {
        c->integrator += c->ki * c->Ts * e;
        c->integrator = satf(c->integrator, c->out_min, c->out_max);
    }

    c->out = u_sat;
    return u_sat;
}

/*******************************************************************************
 * PLL observer
 ******************************************************************************/
static void pll_reset(mc_pll_t *pll, float theta_init, float omega_init)
{
    pll->flux_alpha   = 0.0f;
    pll->flux_beta    = 0.0f;
    pll->flux_r_alpha = 0.0f;
    pll->flux_r_beta  = 0.0f;
    pll->flux_d       = 0.0f;
    pll->flux_q       = 0.0f;
    pll->error        = 0.0f;
    pll->integrator   = omega_init;
    pll->theta        = wrap_pi(theta_init);
    pll->omega        = omega_init;
    pll->initialized  = 0U;
}

static void pll_init(mc_pll_t *pll,
                     float Ts,
                     float Rs,
                     float L_est,
                     float observer_leak_hz,
                     float pll_bw_hz,
                     float pll_zeta,
                     float max_omega_elec)
{
    pll->Ts            = Ts;
    pll->Rs            = Rs;
    pll->L_est         = L_est;
    pll->obs_leak_rad  = TWO_PI_F * observer_leak_hz;
    pll->pll_zeta      = pll_zeta;
    pll->pll_bw_rad    = TWO_PI_F * pll_bw_hz;
    pll->kp            = 2.0f * pll->pll_zeta * pll->pll_bw_rad;
    pll->ki            = pll->pll_bw_rad * pll->pll_bw_rad;
    pll->max_omega     = fabsf(max_omega_elec);
    pll->max_integrator= fabsf(max_omega_elec);
    pll->min_flux      = 1.0e-4f;

    pll_reset(pll, 0.0f, 0.0f);
}

static void pll_seed(mc_pll_t *pll, float theta_e, float omega_e)
{
    pll->theta = wrap_pi(theta_e);
    pll->omega = omega_e;
    pll->integrator = omega_e;
    pll->initialized = 1U;
}

static void pll_update(mc_pll_t *pll, float u_alpha, float u_beta, float i_alpha, float i_beta)
{
    const float e_alpha = u_alpha - pll->Rs * i_alpha;
    const float e_beta  = u_beta  - pll->Rs * i_beta;

    pll->flux_alpha += pll->Ts * (e_alpha - pll->obs_leak_rad * pll->flux_alpha);
    pll->flux_beta  += pll->Ts * (e_beta  - pll->obs_leak_rad * pll->flux_beta);

    pll->flux_r_alpha = pll->flux_alpha - pll->L_est * i_alpha;
    pll->flux_r_beta  = pll->flux_beta  - pll->L_est * i_beta;

    float flux_norm = sqrtf(pll->flux_r_alpha * pll->flux_r_alpha +
                            pll->flux_r_beta  * pll->flux_r_beta);
    if (flux_norm < pll->min_flux)
    {
        flux_norm = pll->min_flux;
    }

    if (pll->initialized == 0U)
    {
        if (flux_norm > 10.0f * pll->min_flux)
        {
            pll->theta = atan2f(pll->flux_r_beta, pll->flux_r_alpha);
            pll->initialized = 1U;
        }
    }

    float s, c;
    fast_sincosf(pll->theta, &s, &c);

    pll->flux_d =  c * pll->flux_r_alpha + s * pll->flux_r_beta;
    pll->flux_q = -s * pll->flux_r_alpha + c * pll->flux_r_beta;

    pll->error = pll->flux_q / flux_norm;

    pll->integrator += pll->ki * pll->Ts * pll->error;
    pll->integrator = satf(pll->integrator, -pll->max_integrator, pll->max_integrator);

    pll->omega = pll->integrator + pll->kp * pll->error;
    pll->omega = satf(pll->omega, -pll->max_omega, pll->max_omega);

    pll->theta = wrap_pi(pll->theta + pll->Ts * pll->omega);
}

/*******************************************************************************
 * Hall helpers
 ******************************************************************************/
static inline uint8_t read_hall_state(void)
{
    const uint8_t h1 = (uint8_t)Cy_GPIO_Read(HALL1_PORT, HALL1_PIN);
    const uint8_t h2 = (uint8_t)Cy_GPIO_Read(HALL2_PORT, HALL2_PIN);
    const uint8_t h3 = (uint8_t)Cy_GPIO_Read(HALL3_PORT, HALL3_PIN);
    return (uint8_t)((h1 << 2) | (h2 << 1) | h3);
}

static inline int8_t get_direction(uint8_t lut_idx, uint8_t prev_lut_idx)
{
    const int8_t diff = (int8_t)lut_idx - (int8_t)prev_lut_idx;
    if ((diff == 1) || (diff == -5)) { return 1; }
    if ((diff == -1) || (diff == 5)) { return -1; }
    return 0;
}

static inline float get_correct_theta(uint8_t lut_idx, uint8_t prev_lut_idx)
{
    if ((lut_idx == 1U && prev_lut_idx == 0U) || (lut_idx == 0U && prev_lut_idx == 1U)) { return lut_to_theta[0]; }
    if ((lut_idx == 2U && prev_lut_idx == 1U) || (lut_idx == 1U && prev_lut_idx == 2U)) { return lut_to_theta[1]; }
    if ((lut_idx == 3U && prev_lut_idx == 2U) || (lut_idx == 2U && prev_lut_idx == 3U)) { return lut_to_theta[2]; }
    if ((lut_idx == 4U && prev_lut_idx == 3U) || (lut_idx == 3U && prev_lut_idx == 4U)) { return lut_to_theta[3]; }
    if ((lut_idx == 5U && prev_lut_idx == 4U) || (lut_idx == 4U && prev_lut_idx == 5U)) { return lut_to_theta[4]; }
    if ((lut_idx == 0U && prev_lut_idx == 5U) || (lut_idx == 5U && prev_lut_idx == 0U)) { return lut_to_theta[5]; }
    return 0.0f;
}

static inline float hall_get_we(const hall_meas_t *h)
{
    return h->we_hall;
}

static inline float hall_get_theta(const hall_meas_t *h)
{
    const uint32_t now = Cy_TCPWM_Counter_GetCounter(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    const uint32_t diff = now - h->last_edge_cnt;
    float dt = (float)diff / (float)SYS_FREQ_HZ;
    float dtheta = h->we_hall * dt;

    if (g_mc.direction_cw != 0U)
    {
        dtheta = -dtheta;
    }

    return wrap_pi(h->theta_sector + dtheta);
}

/*******************************************************************************
 * Prealignment helpers
 ******************************************************************************/
static volatile bool g_inj_collect_now = false;
static volatile float g_inj_theta_now = 0.0f;
static volatile float g_last_imag = 0.0f;

static void prealign_prepare_coarse(prealign_t *p)
{
    p->theta_count = 12U;
    p->idx = 0U;

    for (uint32_t i = 0U; i < 12U; ++i)
    {
        const float th = (float)i * (PI_F / 6.0f);
        p->theta_list[i] = wrap_pi(th);
        p->peaks[i] = 0.0f;
    }
}

static void prealign_prepare_six_around(prealign_t *p, float theta0, float delta_rad)
{
    static const float k[6] = { -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f };
    p->theta_count = 6U;
    p->idx = 0U;

    for (uint32_t i = 0U; i < 6U; ++i)
    {
        p->theta_list[i] = wrap_pi(theta0 + k[i] * delta_rad);
        p->peaks[i] = 0.0f;
    }
}

static void prealign_prepare_polarity(prealign_t *p, float theta0)
{
    p->theta_count = 2U;
    p->idx = 0U;
    p->theta_list[0] = wrap_pi(theta0);
    p->theta_list[1] = wrap_pi(theta0 + PI_F);
    p->peaks[0] = 0.0f;
    p->peaks[1] = 0.0f;
}

static void prealign_start(void)
{
    memset(&g_mc.prealign, 0, sizeof(g_mc.prealign));

    g_mc.prealign.st = INJ_NEXT;
    g_mc.prealign.stage = 0U;
    g_mc.prealign.inj_m = M_COARSE;
    g_mc.prealign.theta_e_rad_final_ready = false;

    g_inj_theta_now = 0.0f;
    g_inj_collect_now = false;
    g_last_imag = 0.0f;

    prealign_prepare_coarse(&g_mc.prealign);
    NVIC_EnableIRQ(pwm_reload_intr_config.intrSrc);
    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}

static void prealign_step_pwm(void)
{
    prealign_t *p = &g_mc.prealign;

    switch (p->st)
    {
        case INJ_IDLE:
            return;

        case INJ_NEXT:
        {
            if (p->idx >= p->theta_count)
            {
                p->st = INJ_DONE;
                break;
            }

            g_last_imag = 0.0f;
            const float th = p->theta_list[p->idx];
            g_inj_theta_now = th;
            apply_voltage_vector(th, p->inj_m);

            if (p->stage == 0U)
            {
                p->on_cycles  = INJ_ON_CYCLES_COARSE;
                p->off_cycles = INJ_OFF_CYCLES_COARSE;
            }
            else if ((p->stage == 1U) || (p->stage == 2U))
            {
                p->on_cycles  = INJ_ON_CYCLES_FINE;
                p->off_cycles = INJ_OFF_CYCLES_FINE;
            }
            else
            {
                p->on_cycles  = INJ_ON_CYCLES_POL;
                p->off_cycles = INJ_OFF_CYCLES_POL;
            }

            g_inj_collect_now = false;
            p->st = INJ_ON;
        }
        break;

        case INJ_ON:
        {
            if (p->on_cycles == 2)
            {
                g_inj_collect_now = true;
            }

            if (--p->on_cycles <= 0)
            {
                low_sides_all_on();
                g_inj_collect_now = false;
                p->st = INJ_OFF;
            }
        }
        break;

        case INJ_OFF:
        {
            if (--p->off_cycles <= 0)
            {
                p->peaks[p->idx] = g_last_imag;
                p->idx++;
                p->st = INJ_NEXT;
            }
        }
        break;

        case INJ_DONE:
        {
            const int32_t k = argmax_f32(p->peaks, p->theta_count);
            const float theta0 = p->theta_list[k];

            if (p->stage == 0U)
            {
                p->stage = 1U;
                p->inj_m = M_FINE;
                prealign_prepare_six_around(p, theta0, deg2radf(15.0f));
                p->st = INJ_NEXT;
            }
            else if (p->stage == 1U)
            {
                p->stage = 2U;
                p->inj_m = M_FINE;
                prealign_prepare_six_around(p, theta0, deg2radf(7.5f));
                p->st = INJ_NEXT;
            }
            else if (p->stage == 2U)
            {
                p->stage = 3U;
                p->inj_m = M_POL;
                p->theta_est_rad = theta0;
                prealign_prepare_polarity(p, theta0);
                p->st = INJ_NEXT;
            }
            else
            {
                const int32_t k2 = argmax_f32(p->peaks, 2);
                p->theta_polar_is_north = (k2 == 0);
                float theta_final = p->theta_est_rad;
                if (k2 == 1)
                {
                    theta_final = wrap_pi(theta_final + PI_F);
                }

                p->theta_e_rad_final = theta_final;
                p->theta_e_rad_final_ready = true;
                NVIC_DisableIRQ(pwm_reload_intr_config.intrSrc);
                g_mc.state = SYSTEM_STARTUP_FOC_OPENLOOP;
            }
        }
        break;

        default:
            break;
    }
}

/*******************************************************************************
 * System / mode helpers
 ******************************************************************************/
static void sevSw_on(void)
{
    const uint32_t period = Cy_TCPWM_PWM_GetPeriod0(SevSw_Counter_HW, SevSw_Counter_NUM);
    Cy_TCPWM_PWM_SetCompare0Val(SevSw_Counter_HW, SevSw_Counter_NUM, period);
    Cy_TCPWM_TriggerStart_Single(SevSw_Counter_HW, SevSw_Counter_NUM);
    g_mc.bridge_enabled = true;
}

static void sevSw_off(void)
{
    Cy_TCPWM_PWM_SetCompare0Val(SevSw_Counter_HW, SevSw_Counter_NUM, 0U);
    Cy_TCPWM_TriggerStart_Single(SevSw_Counter_HW, SevSw_Counter_NUM);
    g_mc.bridge_enabled = false;
}

static void foc_switch_ctrl_method(void)
{
    if (g_mc.foc_feedback == FOC_SENSORLESS)
    {
        g_mc.foc_feedback = FOC_SENSORED;
    }
    else
    {
        const float th_h = hall_get_theta(&g_mc.hall);
        const float we_h = hall_get_we(&g_mc.hall);
        pll_seed(&g_mc.pll, th_h, we_h);
        g_mc.foc_feedback = FOC_SENSORLESS;
    }
}

static void open_loop_voltage_step(float *vd, float *vq, float we_mag)
{
    const float vq_boost = 4.5f;
    const float we_ramp  = 0.0009f;

    *vd = 0.0f;
    *vq = vq_boost + we_ramp * we_mag;
}

/*******************************************************************************
 * Debug
 ******************************************************************************/
static void debug_stream_step(void)
{
    /* send at reduced rate only */
    g_mc.debug_divider++;
    if (g_mc.debug_divider < (SLOW_LOOP_HZ / DEBUG_STREAM_HZ))
    {
        return;
    }
    g_mc.debug_divider = 0U;

    uint8_t frame[1U + 4U * 4U];
    float payload[4];

    payload[0] = g_mc.dbg.we_hall;
    payload[1] = g_mc.dbg.we_obs;
    payload[2] = g_mc.dbg.th_hall;
    payload[3] = g_mc.dbg.th_obs;

    frame[0] = DBG_STARTBYTE;
    memcpy(&frame[1], payload, sizeof(payload));
    uart_send_bytes(frame, sizeof(frame));
}

/*******************************************************************************
 * Command + FSM
 ******************************************************************************/
static void panel_command_step(void)
{
    if (g_mc.request != NO_REQ)
    {
        return;
    }

    g_mc.foc_controller = (Torque_Controlled != 0U) ? FOC_IQ_CONTROLLED : FOC_SPEED_CONTROLLED;
    g_mc.foc_feedback   = (Sensored != 0U) ? FOC_SENSORED : FOC_SENSORLESS;

    if (Enable == 0U)
    {
        if (is_foc_active(g_mc.state))
        {
            g_mc.request = STOP_FOC;
            return;
        }

        if (is_block_active(g_mc.state))
        {
            g_mc.request = STOP_BLOCK;
            return;
        }

        if (g_mc.state == SYSTEM_READY)
        {
            g_mc.request = DISABLE_REQ;
            return;
        }

        return;
    }

    if ((Enable == 1U) && (g_mc.state == SYSTEM_OFF))
    {
        g_mc.request = ENABLE_REQ;
        return;
    }

    if (g_mc.state == SYSTEM_READY)
    {
        if (Start == 1U)
        {
            g_mc.request = (FOC != 0U) ? START_FOC : START_BLOCK;
        }
        return;
    }

    if (Start == 0U)
    {
        if (is_foc_active(g_mc.state))
        {
            g_mc.request = STOP_FOC;
            return;
        }

        if (is_block_active(g_mc.state))
        {
            g_mc.request = STOP_BLOCK;
            return;
        }

        return;
    }

    if (is_foc_active(g_mc.state))
    {
        if (Direction_CW != g_mc.direction_cw)
        {
            g_mc.request = STOP_FOC;
            return;
        }

        if (FOC == 0U)
        {
            g_mc.request = START_BLOCK;
            return;
        }
    }

    if (is_block_active(g_mc.state))
    {
        if (Direction_CW != g_mc.direction_cw)
        {
            g_mc.request = STOP_BLOCK;
            return;
        }

        if (FOC != 0U)
        {
            g_mc.request = START_FOC;
            return;
        }
    }
}

static void system_fsm_step(void)
{
    switch (g_mc.state)
    {
        case SYSTEM_OFF:
        {
            if (g_mc.request == ENABLE_REQ)
            {
                g_mc.state = SYSTEM_ENABLE;
            }
        }
        break;

        case SYSTEM_INIT:
        {
            init_system();
            g_mc.state = SYSTEM_OFF;
        }
        break;

        case SYSTEM_ENABLE:
        {
            enable_system_hw();
            sevSw_on();
            high_sides_all_on();
            g_mc.state = SYSTEM_READY;
            g_mc.request = NO_REQ;
        }
        break;

        case SYSTEM_READY:
        {
            if (g_mc.request == START_FOC)
            {
                g_mc.direction_cw = (Direction_CW != 0U) ? 1U : 0U;
                g_mc.foc_controller = (Torque_Controlled != 0U) ? FOC_IQ_CONTROLLED : FOC_SPEED_CONTROLLED;
                g_mc.foc_feedback   = (Sensored != 0U) ? FOC_SENSORED : FOC_SENSORLESS;

                NVIC_EnableIRQ(hall_isr12_config.intrSrc);
                NVIC_EnableIRQ(hall_isr3_config.intrSrc);
                g_mc.hall_irqs_enabled = true;

                pwm_all_enable();
                Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);

#if (FAST_LOOP_FROM_ADC == 0U)
                Cy_TCPWM_TriggerStart_Single(Controller_Counter_HW, Controller_Counter_NUM);
                NVIC_EnableIRQ(Controller_counter_intr_config.intrSrc);
#endif
                pll_init(&g_mc.pll, CONTROLLER_TS, MOTOR_RS, MOTOR_LS, 2.0f, 15.0f, 0.9f, 630.0f);
                prealign_start();

                g_mc.theta_e = 0.0f;
                g_mc.we_e = 0.0f;
                g_mc.vd_cmd = 0.0f;
                g_mc.vq_cmd = 0.0f;
                g_mc.iq_ref_mag = 0.01f;

                g_mc.state = SYSTEM_STARTUP_FOC_PREALIGN;
                g_mc.request = NO_REQ;
            }
            else if (g_mc.request == START_BLOCK)
            {
                g_mc.direction_cw = (Direction_CW != 0U) ? 1U : 0U;

                NVIC_EnableIRQ(hall_isr12_config.intrSrc);
                NVIC_EnableIRQ(hall_isr3_config.intrSrc);
                g_mc.hall_irqs_enabled = true;

                pwm_all_enable();

#if (FAST_LOOP_FROM_ADC == 0U)
                Cy_TCPWM_TriggerStart_Single(Controller_Counter_HW, Controller_Counter_NUM);
                NVIC_EnableIRQ(Controller_counter_intr_config.intrSrc);
#endif

                g_mc.block_duty = 0.0f;
                pi_init_block(&g_mc.pi_block);

                g_mc.state = SYSTEM_STARTUP_BLOCK;
                g_mc.request = NO_REQ;
            }
            else if (g_mc.request == DISABLE_REQ)
            {
                g_mc.state = SYSTEM_DISABLE;
            }
        }
        break;

        case SYSTEM_RUN_FOC:
        {
            if (g_mc.request == STOP_FOC)
            {
                g_mc.state = SYSTEM_SHUTDOWN_FOC_CMD;
                g_mc.request = NO_REQ;
            }
            else if (g_mc.request == START_BLOCK)
            {
                g_mc.state = SYSTEM_SHUTDOWN_FOC_CMD;
            }
            else if (g_mc.request == SWITCH_CTRL_METHOD)
            {
                foc_switch_ctrl_method();
                g_mc.request = NO_REQ;
            }
            else if (g_mc.request == SWITCH_CONTROLLER_METHOD)
            {
                g_mc.foc_controller = (g_mc.foc_controller == FOC_IQ_CONTROLLED) ?
                                      FOC_SPEED_CONTROLLED : FOC_IQ_CONTROLLED;
                g_mc.request = NO_REQ;
            }
        }
        break;

        case SYSTEM_RUN_BLOCK:
        {
            if (g_mc.request == STOP_BLOCK)
            {
                g_mc.state = SYSTEM_SHUTDOWN_BLOCK_CMD;
                g_mc.request = NO_REQ;
            }
            else if (g_mc.request == START_FOC)
            {
                g_mc.state = SYSTEM_SHUTDOWN_BLOCK_CMD;
            }
        }
        break;

        case SYSTEM_DISABLE:
        {
#if (FAST_LOOP_FROM_ADC == 0U)
            NVIC_DisableIRQ(Controller_counter_intr_config.intrSrc);
#endif
            pwm_all_disable();
            sevSw_off();
            disable_system_hw();
            g_mc.state = SYSTEM_OFF;
            g_mc.request = NO_REQ;
        }
        break;

        case SYSTEM_FAULT:
        {
            if (is_foc_active(g_mc.state))
            {
                g_mc.state = SYSTEM_SHUTDOWN_FOC_CMD;
            }
            else if (is_block_active(g_mc.state))
            {
                g_mc.state = SYSTEM_SHUTDOWN_BLOCK_CMD;
            }
            else
            {
                g_mc.state = SYSTEM_DISABLE;
            }
        }
        break;

        default:
            /* runtime states are mainly progressed in fast ISR */
            break;
    }
}

/*******************************************************************************
 * Fast motor loop
 ******************************************************************************/
static void motor_fast_step(const adc_meas_t *m)
{
    const float we_ref = satf(We_ref, OPEN_LOOP_WE_TARGET, OPEN_LOOP_WE_MAX);

    /* =========================
     * BLOCK COMMUTATION
     * ========================= */
    if (is_block_active(g_mc.state))
    {
        const float we_m = hall_get_we(&g_mc.hall);

        if (g_mc.state == SYSTEM_STARTUP_BLOCK)
        {
            g_mc.block_duty += OPEN_LOOP_START_DUTY * (CONTROLLER_TS / OPEN_LOOP_TIME_S);
            if (g_mc.block_duty >= OPEN_LOOP_START_DUTY)
            {
                g_mc.block_duty = OPEN_LOOP_START_DUTY;
                pi_init_block(&g_mc.pi_block);
                g_mc.state = SYSTEM_RUN_BLOCK;
            }
        }
        else if ((g_mc.state == SYSTEM_RUN_BLOCK) || (g_mc.state == SYSTEM_SHUTDOWN_BLOCK_CMD))
        {
            float target_we = we_ref;

            if (g_mc.state == SYSTEM_SHUTDOWN_BLOCK_CMD)
            {
                target_we = 10.0f;
                if (fabsf(we_m) <= 20.0f)
                {
                    g_mc.state = SYSTEM_SHUTDOWN_BLOCK;
                }
            }

            g_mc.block_duty = pi_step_aw(&g_mc.pi_block, target_we, we_m);
        }
        else if (g_mc.state == SYSTEM_SHUTDOWN_BLOCK)
        {
            g_mc.block_duty = 0.0f;
            block_apply(0.0f, g_mc.hall.lut_idx, (g_mc.direction_cw != 0U));
            g_mc.state = SYSTEM_READY;
        }

        block_apply(g_mc.block_duty, g_mc.hall.lut_idx, (g_mc.direction_cw != 0U));

        We = we_m;
        Duty = g_mc.block_duty;

        g_mc.dbg.we = we_m;
        g_mc.dbg.we_hall = we_m;
        g_mc.dbg.duty = g_mc.block_duty;
        return;
    }

    /* =========================
     * FOC
     * ========================= */
    if ((g_mc.state == SYSTEM_STARTUP_FOC_OPENLOOP) ||
        (g_mc.state == SYSTEM_RUN_FOC) ||
        (g_mc.state == SYSTEM_SHUTDOWN_FOC_CMD) ||
        (g_mc.state == SYSTEM_SHUTDOWN_FOC))
    {
        float i_alpha, i_beta;
        clarke_ab(m->iu, m->iv, m->iw, &i_alpha, &i_beta);

        /* Use commanded voltage from previous cycle for observer */
        static float v_alpha_prev = 0.0f;
        static float v_beta_prev  = 0.0f;

        pll_update(&g_mc.pll, v_alpha_prev, v_beta_prev, i_alpha, i_beta);

        if (g_mc.prealign.theta_e_rad_final_ready)
        {
            g_mc.theta_e = g_mc.prealign.theta_e_rad_final;
            g_mc.prealign.theta_e_rad_final_ready = false;
        }

        float s = 0.0f;
        float c = 1.0f;
        float id = 0.0f;
        float iq = 0.0f;
        float vd = 0.0f;
        float vq = 0.0f;

        if (g_mc.state == SYSTEM_STARTUP_FOC_OPENLOOP)
        {
            g_mc.we_e += OPEN_LOOP_WE_TARGET * (CONTROLLER_TS / OPEN_LOOP_TIME_S);
            if (g_mc.we_e > OPEN_LOOP_WE_TARGET)
            {
                g_mc.we_e = OPEN_LOOP_WE_TARGET;
            }

            g_mc.theta_e = wrap_pi(g_mc.theta_e + CONTROLLER_TS * g_mc.we_e);
            fast_sincosf(g_mc.theta_e, &s, &c);
            park_dq(i_alpha, i_beta, s, c, &id, &iq);

            open_loop_voltage_step(&vd, &vq, g_mc.we_e);

            if (g_mc.we_e >= OPEN_LOOP_WE_TARGET)
            {
                if (g_mc.foc_feedback == FOC_SENSORLESS)
                {
                    pll_seed(&g_mc.pll, g_mc.theta_e, g_mc.we_e);
                }

                pi_init_id(&g_mc.pi_id, vd);
                pi_init_iq(&g_mc.pi_iq, fabsf(vq));
                pi_init_speed(&g_mc.pi_speed);

                g_mc.state = SYSTEM_RUN_FOC;
            }
        }
        else if ((g_mc.state == SYSTEM_RUN_FOC) || (g_mc.state == SYSTEM_SHUTDOWN_FOC_CMD))
        {
            if (g_mc.foc_feedback == FOC_SENSORED)
            {
                g_mc.we_e    = hall_get_we(&g_mc.hall);
                g_mc.theta_e = hall_get_theta(&g_mc.hall);
            }
            else
            {
                g_mc.we_e    = fabsf(g_mc.pll.omega);
                g_mc.theta_e = g_mc.pll.theta;
            }

            fast_sincosf(g_mc.theta_e, &s, &c);
            park_dq(i_alpha, i_beta, s, c, &id, &iq);

            if (g_mc.state == SYSTEM_SHUTDOWN_FOC_CMD)
            {
                if (g_mc.we_e <= (OPEN_LOOP_WE_TARGET + 10.0f))
                {
                    g_mc.state = SYSTEM_SHUTDOWN_FOC;
                }
            }

            if (g_mc.foc_controller == FOC_SPEED_CONTROLLED)
            {
                g_mc.iq_ref_mag = pi_step_aw(&g_mc.pi_speed, we_ref, g_mc.we_e);
            }
            else
            {
                g_mc.iq_ref_mag = fabsf(Iq_ref);

                if (g_mc.we_e < OPEN_LOOP_WE_TARGET)
                {
                    g_mc.foc_controller = FOC_SPEED_CONTROLLED;
                    We_ref = OPEN_LOOP_WE_TARGET;
                }
                if (g_mc.we_e > OPEN_LOOP_WE_MAX)
                {
                    g_mc.foc_controller = FOC_SPEED_CONTROLLED;
                    We_ref = OPEN_LOOP_WE_MAX;
                }
            }

            vd = pi_step_aw(&g_mc.pi_id, 0.0f, id);
            vq = pi_step_aw(&g_mc.pi_iq, g_mc.iq_ref_mag, iq);
        }
        else if (g_mc.state == SYSTEM_SHUTDOWN_FOC)
        {
            const float dwe = OPEN_LOOP_WE_TARGET * (CONTROLLER_TS / OPEN_LOOP_TIME_S);

            if (g_mc.we_e > 0.0f)
            {
                g_mc.we_e -= dwe;
                if (g_mc.we_e < 0.0f)
                {
                    g_mc.we_e = 0.0f;
                }
            }

            if (g_mc.we_e > 0.0f)
            {
                g_mc.theta_e = wrap_pi(g_mc.theta_e + CONTROLLER_TS * g_mc.we_e);
                fast_sincosf(g_mc.theta_e, &s, &c);
                park_dq(i_alpha, i_beta, s, c, &id, &iq);
                open_loop_voltage_step(&vd, &vq, g_mc.we_e);
            }
            else
            {
                vd = 0.0f;
                vq = 0.0f;
                g_mc.state = SYSTEM_READY;
            }
        }

        g_mc.vd_cmd = vd;
        g_mc.vq_cmd = vq;

        float v_alpha, v_beta;
        inv_park_ab(vd, vq, s, c, &v_alpha, &v_beta);

        v_alpha_prev = v_alpha;
        v_beta_prev  = v_beta;

        float va, vb, vc;
        inv_clarke_abc(v_alpha, v_beta, &va, &vb, &vc);

        pwm_all_enable();
        svpwm_apply_abc(va, vb, vc, m->vdc, 0.5f);

        /* export */
        We = g_mc.we_e;
        Iq = iq;
        Id = id;
        Vq = vq;
        Vd = vd;

        g_mc.dbg.we = g_mc.we_e;
        g_mc.dbg.we_ref = we_ref;
        g_mc.dbg.iq = iq;
        g_mc.dbg.id = id;
        g_mc.dbg.vq = vq;
        g_mc.dbg.vd = vd;
        g_mc.dbg.iq_ref = g_mc.iq_ref_mag;
        g_mc.dbg.we_obs = g_mc.pll.omega;
        g_mc.dbg.th_obs = g_mc.pll.theta;
        g_mc.dbg.we_hall = hall_get_we(&g_mc.hall);
        g_mc.dbg.th_hall = hall_get_theta(&g_mc.hall);

        return;
    }

    /* no active motor control state */
}

/*******************************************************************************
 * Slow loop
 ******************************************************************************/
static void buttons_step(void)
{
    static uint8_t sw1_prev = 1U;
    static uint8_t sw2_prev = 1U;

    const uint8_t sw1 = (uint8_t)Cy_GPIO_Read(SW1_PORT, SW1_NUM);
    const uint8_t sw2 = (uint8_t)Cy_GPIO_Read(SW2_PORT, SW2_NUM);

    const bool sw1_press = (sw1_prev == 1U) && (sw1 == 0U);
    const bool sw2_press = (sw2_prev == 1U) && (sw2 == 0U);

    sw1_prev = sw1;
    sw2_prev = sw2;

    if (sw1_press)
    {
        Start = 1U;
    }
    if (sw2_press)
    {
        Start = 0U;
    }
}

static void motor_slow_step(void)
{
    buttons_step();
    panel_command_step();
    system_fsm_step();

    PCB_Temp = (float)g_mc.adc.pcb_temp_raw;
    BLDC_Temp = (float)g_mc.adc.bldc_temp_raw;
    I_Bus = g_mc.adc.idc;
    V_Bus = g_mc.adc.vdc;

    g_mc.dbg.pcb_temp = g_mc.adc.pcb_temp_raw;
    g_mc.dbg.bldc_temp = g_mc.adc.bldc_temp_raw;
    g_mc.dbg.ibus = g_mc.adc.idc;
    g_mc.dbg.vbus = g_mc.adc.vdc;

    debug_stream_step();
}

/*******************************************************************************
 * Interrupt handlers
 ******************************************************************************/
void speed_measurment_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    g_mc.hall.overflow = true;
    Cy_TCPWM_ClearInterrupt(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM, intr);
}

void safety_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(Safety_Counter_HW, Safety_Counter_NUM);

    /* Optional:
     * direct transition to fault if no hall edge / timeout / external issue.
     */
    /* g_mc.state = SYSTEM_FAULT; */

    Cy_TCPWM_ClearInterrupt(Safety_Counter_HW, Safety_Counter_NUM, intr);
}

void hall_interrupt_handler(void)
{
    const uint8_t hall_state = read_hall_state();
    const uint8_t lut_idx = hall_to_lut[hall_state];

    if (lut_idx == 255U)
    {
        Cy_GPIO_ClearInterrupt(HALL1_PORT, HALL1_PIN);
        Cy_GPIO_ClearInterrupt(HALL2_PORT, HALL2_PIN);
        Cy_GPIO_ClearInterrupt(HALL3_PORT, HALL3_PIN);
        return;
    }

    hall_meas_t *h = &g_mc.hall;
    h->lut_idx = lut_idx;
    h->direction = get_direction(lut_idx, h->prev_lut_idx);
    h->theta_sector = lut_to_theta_sector[lut_idx];
    h->correct_theta = get_correct_theta(lut_idx, h->prev_lut_idx);
    h->correct_angle_set = (h->correct_theta != 0.0f);
    h->prev_lut_idx = lut_idx;

    /* restart safety timeout */
    Cy_TCPWM_Counter_SetCounter(Safety_Counter_HW, Safety_Counter_NUM, 0U);
    Cy_TCPWM_TriggerStart_Single(Safety_Counter_HW, Safety_Counter_NUM);

    /* speed measurement counter assumed free-running after enable */
    const uint32_t count = Cy_TCPWM_Counter_GetCounter(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);

    if (h->last_edge_cnt != 0U)
    {
        if (!h->overflow)
        {
            const uint32_t diff = count - h->prev_count;
            if (diff > 0U)
            {
                const float time_per_hall = (float)diff / (float)SYS_FREQ_HZ;
                const float we_mag = TWO_PI_F / (time_per_hall * (float)LUT_SIZE);
                h->we_hall = we_mag;
            }
        }
        else
        {
            h->overflow = false;
        }
    }

    h->prev_count = count;
    h->last_edge_cnt = count;

    Cy_GPIO_ClearInterrupt(HALL1_PORT, HALL1_PIN);
    Cy_GPIO_ClearInterrupt(HALL2_PORT, HALL2_PIN);
    Cy_GPIO_ClearInterrupt(HALL3_PORT, HALL3_PIN);
}

void pwm_reload_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(PWM_Counter_U_HW, PWM_Counter_U_NUM);

    if ((intr & CY_TCPWM_INT_ON_TC) != 0U)
    {
        if (g_mc.state == SYSTEM_STARTUP_FOC_PREALIGN)
        {
            prealign_step_pwm();
        }
    }

    Cy_TCPWM_ClearInterrupt(PWM_Counter_U_HW, PWM_Counter_U_NUM, intr);
}

#if (FAST_LOOP_FROM_ADC == 0U)
void controller_counter_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(Controller_Counter_HW, Controller_Counter_NUM);

    if (is_foc_active(g_mc.state) || is_block_active(g_mc.state))
    {
        adc_meas_t local = g_mc.adc;
        motor_fast_step(&local);
    }

    Cy_TCPWM_ClearInterrupt(Controller_Counter_HW, Controller_Counter_NUM, intr);
}
#else
void controller_counter_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(Controller_Counter_HW, Controller_Counter_NUM);
    Cy_TCPWM_ClearInterrupt(Controller_Counter_HW, Controller_Counter_NUM, intr);
}
#endif

void message_counter_intr_handler(void)
{
    const uint32_t intr = Cy_TCPWM_GetInterruptStatusMasked(Message_Counter_HW, Message_Counter_NUM);
    motor_slow_step();
    Cy_TCPWM_ClearInterrupt(Message_Counter_HW, Message_Counter_NUM, intr);
}

void pass_0_sar_0_fifo_0_buffer_0_callback(void)
{
    const uint32_t intr_status = Cy_HPPASS_FIFO_GetInterruptStatusMasked();
    const uint8_t fifo_idx = 0U;

    static int16_t adc_data[16];
    static uint8_t adc_chan[16];

    if ((intr_status & CY_HPPASS_INTR_FIFO_0_LEVEL) != 0U)
    {
        const uint8_t count = Cy_HPPASS_FIFO_ReadAll(fifo_idx, adc_data, adc_chan);

        int16_t raw_iu = 0, raw_iv = 0, raw_iw = 0, raw_idc = 0;
        int16_t raw_vu = 0, raw_vv = 0, raw_vw = 0, raw_vdc = 0;

        for (uint8_t i = 0U; i < count; ++i)
        {
            switch (adc_chan[i])
            {
                case 0U: raw_iu  = adc_data[i]; break;
                case 1U: raw_iv  = adc_data[i]; break;
                case 2U: raw_iw  = adc_data[i]; break;
                case 3U: raw_idc = adc_data[i]; break;
                case 4U: raw_vu  = adc_data[i]; break;
                case 5U: raw_vv  = adc_data[i]; break;
                case 6U: raw_vw  = adc_data[i]; break;
                case 7U: raw_vdc = adc_data[i]; break;
                default: break;
            }
        }

        adc_meas_t m = g_mc.adc;

        /* Current scaling */
        float iu = -0.0189f * (float)raw_iu + 38.352f;
        float iv = -0.0184f * (float)raw_iv + 37.684f;
        float iw = -0.0172f * (float)raw_iw + 35.205f;
        float i_off = (iu + iv + iw) * ONE_OVER_THREE_F;
        iu -= i_off;
        iv -= i_off;
        iw -= i_off;

        m.iu = iu;
        m.iv = iv;
        m.iw = iw;
        m.idc = -0.0280f * (float)raw_idc + 57.082f;

        /* Voltage scaling */
        float vu = 0.0220f * (float)raw_vu - 0.2378f;
        float vv = 0.0219f * (float)raw_vv - 0.1068f;
        float vw = 0.0219f * (float)raw_vw - 0.1021f;
        float v_off = (vu + vv + vw) * ONE_OVER_THREE_F;
        vu -= v_off;
        vv -= v_off;
        vw -= v_off;

        m.vu = vu;
        m.vv = vv;
        m.vw = vw;
        m.vdc = 0.0220f * (float)raw_vdc - 0.1133f;

        m.pcb_temp_raw = (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(8U);
        m.bldc_temp_raw = (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(9U);

        g_mc.adc = m;

        /* export for ELF / GUI */
        Ia = m.iu; Ib = m.iv; Ic = m.iw;
        Va = m.vu; Vb = m.vv; Vc = m.vw;

        if ((g_mc.state == SYSTEM_STARTUP_FOC_PREALIGN) && g_inj_collect_now)
        {
            float i_alpha, i_beta;
            float s, c;
            float id, iq;

            clarke_ab(m.iu, m.iv, m.iw, &i_alpha, &i_beta);
            fast_sincosf(g_inj_theta_now, &s, &c);
            park_dq(i_alpha, i_beta, s, c, &id, &iq);
            (void)iq;

            g_last_imag = fabsf(id);
            g_inj_collect_now = false;
        }

#if (FAST_LOOP_FROM_ADC == 1U)
        if (is_foc_active(g_mc.state) || is_block_active(g_mc.state))
        {
            motor_fast_step(&m);
        }
#endif

        Cy_HPPASS_FIFO_ClearInterrupt(CY_HPPASS_INTR_FIFO_0_LEVEL);
    }

    Cy_HPPASS_FIFO_ClearInterrupt(intr_status);
}

/*******************************************************************************
 * Init / enable / disable
 ******************************************************************************/
static void enable_system_hw(void)
{
    Cy_TCPWM_Counter_Enable(Test_Counter_HW, Test_Counter_NUM);

    Cy_TCPWM_Counter_Enable(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    Cy_SysInt_Init(&Speed_Measurment_intr_config, speed_measurment_intr_handler);
    NVIC_EnableIRQ(Speed_Measurment_intr_config.intrSrc);
    Cy_TCPWM_TriggerStart_Single(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);

    Cy_TCPWM_Counter_Enable(Safety_Counter_HW, Safety_Counter_NUM);
    Cy_SysInt_Init(&Safety_intr_config, safety_intr_handler);
    NVIC_EnableIRQ(Safety_intr_config.intrSrc);
    

    Cy_TCPWM_Counter_Enable(Controller_Counter_HW, Controller_Counter_NUM);
    Cy_SysInt_Init(&Controller_counter_intr_config, controller_counter_intr_handler);

    Cy_TCPWM_PWM_Enable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
    Cy_TCPWM_PWM_Enable(SevSw_Counter_HW, SevSw_Counter_NUM);
	
    NVIC_EnableIRQ(fifo_isr_cfg.intrSrc);
}

static void disable_system_hw(void)
{
    Cy_TCPWM_Counter_Disable(Test_Counter_HW, Test_Counter_NUM);

    Cy_TCPWM_Counter_Disable(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    NVIC_DisableIRQ(Speed_Measurment_intr_config.intrSrc);

    Cy_TCPWM_Counter_Disable(Safety_Counter_HW, Safety_Counter_NUM);
    NVIC_DisableIRQ(Safety_intr_config.intrSrc);

    Cy_TCPWM_Counter_Disable(Controller_Counter_HW, Controller_Counter_NUM);
    NVIC_DisableIRQ(Controller_counter_intr_config.intrSrc);

    Cy_TCPWM_PWM_Disable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
    Cy_TCPWM_PWM_Disable(SevSw_Counter_HW, SevSw_Counter_NUM);

    NVIC_DisableIRQ(hall_isr12_config.intrSrc);
    NVIC_DisableIRQ(hall_isr3_config.intrSrc);
    NVIC_DisableIRQ(fifo_isr_cfg.intrSrc);
    NVIC_DisableIRQ(pwm_reload_intr_config.intrSrc);

    g_mc.hall_irqs_enabled = false;
    g_mc.pwm_enabled = false;
    g_mc.bridge_enabled = false;
}

static void init_system(void)
{
    cy_rslt_t result;

    memset(&g_mc, 0, sizeof(g_mc));
    g_mc.state = SYSTEM_INIT;
    g_mc.request = NO_REQ;
    g_mc.phase_mode_cache[0] = 0xFFU;
    g_mc.phase_mode_cache[1] = 0xFFU;
    g_mc.phase_mode_cache[2] = 0xFFU;

    /* UART */
    result = Cy_SCB_UART_Init(DEBUG_UART_HW, &DEBUG_UART_config, &DEBUG_UART_context);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }
    Cy_SCB_UART_Enable(DEBUG_UART_HW);

    result = mtb_hal_uart_setup(&DEBUG_UART_hal_obj, &DEBUG_UART_hal_config, &DEBUG_UART_context, NULL);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

    result = cy_retarget_io_init(&DEBUG_UART_hal_obj);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

    /* HPPASS */
    if(CY_HPPASS_SUCCESS != Cy_HPPASS_Init(&pass_0_config)) { CY_ASSERT(0); }
    Cy_HPPASS_AC_Start(0U, 100U);

    /* Counters / PWM */
    if (Cy_TCPWM_Counter_Init(Test_Counter_HW, Test_Counter_NUM, &Test_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_Counter_Init(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM, &Speed_Measurment_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_Counter_Init(Safety_Counter_HW, Safety_Counter_NUM, &Safety_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_Counter_Init(Controller_Counter_HW, Controller_Counter_NUM, &Controller_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_Counter_Init(Message_Counter_HW, Message_Counter_NUM, &Message_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }

    if (Cy_TCPWM_PWM_Init(PWM_Counter_U_HW, PWM_Counter_U_NUM, &PWM_Counter_U_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_PWM_Init(PWM_Counter_V_HW, PWM_Counter_V_NUM, &PWM_Counter_V_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_PWM_Init(PWM_Counter_W_HW, PWM_Counter_W_NUM, &PWM_Counter_W_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }
    if (Cy_TCPWM_PWM_Init(SevSw_Counter_HW, SevSw_Counter_NUM, &SevSw_Counter_config) != CY_TCPWM_SUCCESS) { CY_ASSERT(0); }

    g_mc.pwm_period = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_U_HW, PWM_Counter_U_NUM);

    /* IRQ init */
    Cy_SysInt_Init(&hall_isr12_config, hall_interrupt_handler);
    Cy_SysInt_Init(&hall_isr3_config, hall_interrupt_handler);
    Cy_SysInt_Init(&pwm_reload_intr_config, pwm_reload_intr_handler);
    Cy_SysInt_Init(&fifo_isr_cfg, pass_0_sar_0_fifo_0_buffer_0_callback);

    /* GPIO */
    Cy_GPIO_Pin_Init(HALL1_PORT, HALL1_PIN, &HALL1_config);
    Cy_GPIO_Pin_Init(HALL2_PORT, HALL2_PIN, &HALL2_config);
    Cy_GPIO_Pin_Init(HALL3_PORT, HALL3_PIN, &HALL3_config);
    Cy_GPIO_Pin_Init(FAN_PWM_PORT, FAN_PWM_PIN, &FAN_PWM_config);
    Cy_GPIO_Pin_Init(ERROR_PORT, ERROR_PIN, &ERROR_config);
    Cy_GPIO_Pin_Init(SW1_PORT, SW1_NUM, &SW1_config);
    Cy_GPIO_Pin_Init(SW2_PORT, SW2_NUM, &SW2_config);

    /* ADC FIFO ISR */
    Cy_HPPASS_FIFO_SetInterruptMask(CY_HPPASS_INTR_FIFO_0_LEVEL);
    
    Cy_TCPWM_Counter_Enable(Message_Counter_HW, Message_Counter_NUM);
    Cy_SysInt_Init(&Message_counter_intr_config, message_counter_intr_handler);
    NVIC_EnableIRQ(Message_counter_intr_config.intrSrc);
    Cy_TCPWM_TriggerStart_Single(Message_Counter_HW, Message_Counter_NUM);
}

/*******************************************************************************
 * main
 ******************************************************************************/
int main(void)
{
    const cy_rslt_t result = cybsp_init();
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    __enable_irq();

    /* default startup values */
    Enable = 1U;
    Direction_CW = 0U;
    FOC = 1U;
    Torque_Controlled = 0U;
    Sensored = 1U;

    g_mc.state = SYSTEM_INIT;
	init_system();
	
    for (;;)
    {
        __WFI();
    }
}

/* [] END OF FILE */
