/*******************************************************************************
* Header Files
*******************************************************************************/
#include "cy_cordic.h"
#include "cy_device.h"
#include "cy_dma.h"
#include "cy_hppass_ac.h"
#include "cy_hppass_sar.h"
#include "cy_sysclk.h"
#include "cy_sysint.h"
#include "cy_syslib.h"
#include "cy_tcpwm.h"
#include "cy_tcpwm_pwm.h"
#include "cy_utils.h"
#include "cycfg_peripherals.h"
#include "cycfg_pins.h"
#include "cyip_flashc.h"
#include "cyip_hppass.h"
#include "gpio_psc3_e_lqfp_80.h"
#include "mtb_hal.h"
#include "cybsp.h"
#include "psc3m5fds2afq1_s.h"
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <cy_retarget_io.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "cy_gpio.h"
#include "cy_hppass.h"
#include "cy_cordic.h"
#include "cy_pdl.h"
#include <stdbool.h>
#include "Scopecapture.h"

// include for TCPWM
#include "cy_tcpwm_counter.h"
#include "cy_tcpwm_pwm.h"
#include "cy_sysclk.h"
#include "cycfg_routing.h"

#if defined (CY_USING_HAL)
#include "cyhal_hwmgr.h"
#include "cyhal.h"
#endif /* defined (CY_USING_HAL) */

#if defined (CY_USING_HAL_LITE)
#include "cyhal_hw_types.h"
#endif /* defined (CY_USING_HAL_LITE) */

#if defined (COMPONENT_MTB_HAL)
#include "mtb_hal.h"
#include "cycfg_clocks.h"
#include "mtb_hal_hw_types.h"
#endif /* defined (COMPONENT_MTB_HAL) */

//includes for DEBUG_UART
#include "cy_scb_uart.h"
#include "cy_sysclk.h"

#if defined (CY_USING_HAL)
#include "cyhal_hwmgr.h"
#include "cyhal.h"
#endif /* defined (CY_USING_HAL) */

#if defined (COMPONENT_MTB_HAL)
#include "mtb_hal.h"
#include "cycfg_clocks.h"
#include "mtb_hal_hw_types.h"
#endif /* defined (COMPONENT_MTB_HAL) */

#if defined (CY_USING_HAL_LITE)
#include "cyhal_hw_types.h"
#endif /* defined (CY_USING_HAL_LITE) */


/*******************************************************************************
* defines
*******************************************************************************/

// ADC calibartion type
typedef struct
{
    uint32_t target;        // e.g. 2048
    uint32_t warmup;        // e.g. 64

    volatile bool running;
    volatile bool done;

    uint32_t cnt_iu, cnt_iv, cnt_iw, cnt_idc;
    uint32_t cnt_vu, cnt_vv, cnt_vw, cnt_vdc;

    uint32_t wu_iu,  wu_iv,  wu_iw,  wu_idc;
    uint32_t wu_vu,  wu_vv,  wu_vw,  wu_vdc;

    int64_t acc_iu, acc_iv, acc_iw, acc_idc;
    int64_t acc_vu, acc_vv, acc_vw, acc_vdc;

    // result for offset at 0A / 0V
    int16_t off_iu, off_iv, off_iw, off_idc;
    int16_t off_vu, off_vv, off_vw;

    // Busvoltage can not be calibrated with 0V
    int16_t base_vdc_raw;

} adc_cal_ls_clamp_t;

// raw values (ISR/Frame)
typedef struct
{
    int16_t iu, iv, iw, idc;
    int16_t vu, vv, vw, vdc;
} adc_frame_t;

// Amps and Volts values
typedef struct
{
    float32_t iu, iv, iw, idc;   // A
    float32_t vu, vv, vw, vdc;   // V
} meas_si_t;

// Transformation struct
typedef struct { float32_t alpha, beta; } ab_t;
typedef struct { float32_t d, q; } dq_t;

// states of pre alignment
/*
typedef enum {INJ_IDLE, INJ_NEXT, INJ_ON, INJ_OFF, INJ_DONE} inj_state_t;
typedef struct
{
    inj_state_t st;

    float32_t theta_list[16];
    float32_t peaks[16];
    uint8_t  theta_count;
    uint8_t  idx;

    float32_t inj_m;
    int32_t on_cycles;
    int32_t off_cycles;

    uint8_t stage;              // 0 coarse, 1 fine15, 2 fine7p5, 3 polarity
    float32_t theta_est_rad;    // Result (rad)
    bool theta_polar_is_north;
    
    volatile float32_t theta_e_rad_final;
    volatile bool theta_e_rad_final_ready;

} prealign_t;
*/
typedef enum
{
    PA_IDLE = 0,
    PA_NEXT,
    PA_ON,
    PA_OFF,
    PA_STAGE_DONE,
    PA_DONE,
    PA_ERROR
} prealign_state_t;

typedef struct
{
    float32_t Ts_s;
    float32_t tau_s;

    float32_t m_coarse;
    float32_t m_fine;
    float32_t m_polarity;

    uint16_t on_cycles;
    uint16_t off_cycles;
    uint16_t blank_cycles;

    uint8_t stage;
    uint8_t idx;
    uint8_t theta_count;

    float32_t theta_list[16];
    float32_t response[16];

    float32_t theta_best_rad;
    float32_t theta_final_rad;

    bool final_ready;
    bool active;

    prealign_state_t state;

    uint16_t cnt;
    float32_t i_peak;
    float32_t i_sum;
    uint16_t i_samples;

    float32_t inj_theta_now;
    float32_t inj_m_now;

} prealign_t;

// PI controller struct
typedef struct 
{
    float32_t kp;       // proportional gain
    float32_t ki;       // integral gain (per second)
    float32_t Ts;       // sample time [s]
    float32_t out_min;  // actuator min
    float32_t out_max;  // actuator max
    float32_t prevU;
    float32_t prevE;
    bool useIntFlag;
} PI_t;

// Slide Mode Observer Variablen
typedef struct
{
	// ---- Motor/System Konstanten ----
	float32_t R; //Strangwiderstand
	float32_t L; //Stanginduktivität
	float32_t Ts; // Abtastzeit
	float32_t fs; // Abtastfrequenz
	float32_t p; //Poolparzahl
	PI_t c;
	float32_t prevTh;
	float32_t dtheta_sum;
	uint32_t dtheta_count;
	float32_t speed_avg_samples;
	
	// ---- LPF auf Back-EMF ----
	float32_t w_e0_emf; // LPF-Bandbreite
	float32_t k0; //LPF-Koeffizient k0 = w_e0_emf/fs
	float32_t alpha_emf; // EMF-Filter-Grenzfrequenz [rad/s]
	float32_t ealpha_f; //LPF Zustand alpha
	float32_t ebeta_f; //LPF-Zustand beta
	
	float32_t i_alpha_f, i_beta_f;
	float32_t u_alpha_f, u_beta_f;
	float32_t i_alpha_f_prev, i_beta_f_prev;
	float32_t di_alpha_f, di_beta_f;
	float32_t alpha_i, alpha_di;
	float32_t phase_err;
	float32_t e_mag;
	
	// ---- Vorherige Werte ----
	float32_t i_alpha_prev;
	float32_t i_beta_prev;
	float32_t theta_hat;
	float32_t omega_hat; 
	float32_t theta_prev;
	float32_t Kp_pll;
	float32_t Ki_pll;
	float32_t integ_e;
	float32_t theta_emf_raw;
	// ---- Ergebnisse ----
	float32_t theta_rad; //{0;2PI}
	float32_t w_rad_s;
	float32_t n;
	float32_t omega_hat_f;
	float32_t alpha_omega;
	int8_t direction;
	float32_t theta_shift;
	float32_t theta_emf_dbg;
} smo_t;
smo_t SMO;

typedef struct
{
    /* ===== Parameter ===== */
    float32_t Ts;               /* Abtastzeit [s] */
    float32_t Rs;               /* Statorwiderstand [Ohm] */
    float32_t L_est;            /* Induktivität für Flusskorrektur [H], meist Lq oder Ls */
    float32_t obs_leak_rad;     /* Leak des Flussbeobachters [rad/s] */

    float32_t pll_zeta;         /* Dämpfung der PLL */
    float32_t pll_bw_rad;       /* natürliche Kreisfreq. der PLL [rad/s] */
    float32_t kp;               /* PLL-Kp */
    float32_t ki;               /* PLL-Ki */

    float32_t max_omega;        /* maximale elektrische Kreisfrequenz [rad/s] */
    float32_t max_integrator;   /* Begrenzung Integrator */
    float32_t min_flux;         /* Schutz gegen Division durch 0 */

    /* ===== Zustände ===== */
    float32_t flux_alpha;       /* geschätzter Statorfluss alpha */
    float32_t flux_beta;        /* geschätzter Statorfluss beta */

    float32_t flux_r_alpha;     /* geschätzter Rotorfluss alpha */
    float32_t flux_r_beta;      /* geschätzter Rotorfluss beta */

    float32_t flux_d;           /* d-Komponente des Rotorflusses */
    float32_t flux_q;           /* q-Komponente des Rotorflusses */

    float32_t error;            /* normierter PLL-Fehler */
    float32_t integrator;       /* Integratorzustand der PLL */

    float32_t theta;            /* geschätzter elektrischer Winkel [rad] */
    float32_t omega;            /* geschätzte elektrische Kreisfrequenz [rad/s] */

    uint8_t initialized;    /* optionale Initialisierung */
    
    float32_t theta_out;
    float32_t omega_out;
} mc_pll_t;

/* Sensorless range in electrical rad/s */
#define SL_OMEGA_MIN_RAD_PER_SEC   (200.0f)
#define SL_OMEGA_MAX_RAD_PER_SEC   (628.0f)
/*
/* Flux observer leakage frequency.*/
#define SL_FLUX_LEAK_HZ            (3.0f)

 /* PLL bandwidth */
#define SL_PLL_BW_HZ               (15.0f)

 /* PLL damping */
#define SL_PLL_ZETA                (1.0f)

 /* Estimated speed output low-pass*/
#define SL_OMEGA_LPF_HZ            (80.0f)

/* Minimum rotor flux magnitude for valid angle */
#define SL_MIN_FLUX_WB             (1.0e-6f)

typedef struct
{
    /* Motor parameters */
    float32_t rs_ohm;             /* Phase resistance [Ohm] */
    float32_t ls_h;               /* Phase inductance [H] */
    float32_t ts;                 /* Observer sample time [s] */

    /* Flux observer parameters */
    float32_t leak_hz;            /* Leakage frequency [Hz] */
    float32_t leak_rad;           /* Leakage angular frequency [rad/s] */
    float32_t leak_a;             /* Exact discrete leakage factor */
    float32_t leak_b;             /* Exact discrete input factor */

    /* PLL parameters */
    float32_t pll_bw_hz;          /* PLL bandwidth [Hz] */
    float32_t pll_zeta;           /* PLL damping */
    float32_t pll_kp;             /* PLL proportional gain */
    float32_t pll_ki;             /* PLL integral gain */

    /* Speed filter */
    float32_t omega_lpf_a;        /* Low-pass coefficient for omega_lpf */

    /* Stator flux states */
    float32_t psi_s_alpha;        /* Estimated stator flux alpha [Wb] */
    float32_t psi_s_beta;         /* Estimated stator flux beta [Wb] */

    /* Rotor flux estimate */
    float32_t psi_r_alpha;        /* Estimated rotor flux alpha [Wb] */
    float32_t psi_r_beta;         /* Estimated rotor flux beta [Wb] */
    float32_t psi_r_mag;          /* Estimated rotor flux magnitude [Wb] */

    /* Raw angle from flux observer */
    float32_t theta_raw;          /* Raw electrical rotor angle [rad] */
    float32_t theta_comp;         /* Phase-compensated raw angle [rad] */

    /* PLL states */
    float32_t theta;              /* Estimated electrical rotor angle [rad] */
    float32_t omega;              /* Estimated electrical rotor speed [rad/s] */
    float32_t omega_lpf;          /* Filtered speed for monitoring/control [rad/s] */
    float32_t pll_integrator;     /* PLL integrator state [rad/s] */
    float32_t pll_error;          /* Last PLL angle error [rad] */

    /* Validity information */
    bool valid;                   /* true if observer signal is plausible */
    bool initialized;             /* true after init */
} SensorlessObserver_t;

//Block
#define BLOCK_START_TARGET_WE        (200.0f)     // elektrische rad/s
#define BLOCK_START_DIR              (+1)         //

#define BLOCK_START_KICK_DUTY        (0.15f)      // Start-Duty für die erste Runde
#define BLOCK_START_KICK_DUTY_MAX    (0.25f)
#define BLOCK_START_KICK_DUTY_STEP   (0.02f)

#define BLOCK_START_RAMP_MAX_DUTY    (0.3f)
#define BLOCK_START_RAMP_TIME_S      (1.20f)

#define BLOCK_START_HOLD_TICKS       ((uint16_t)((0.060f / CONTROLLER_INTERRUPT_TIME) + 0.5f))
#define BLOCK_START_STEP_TICKS       ((uint16_t)((0.030f / CONTROLLER_INTERRUPT_TIME) + 0.5f))
#define BLOCK_START_STALL_TICKS      ((uint16_t)((0.180f / CONTROLLER_INTERRUPT_TIME) + 0.5f))

#define BLOCK_START_MIN_HALL_EDGES   (2u)

#define BLOCK_START_RAMP_STEP        ((BLOCK_START_RAMP_MAX_DUTY - BLOCK_START_KICK_DUTY) / \
                                      (BLOCK_START_RAMP_TIME_S / CONTROLLER_INTERRUPT_TIME))

typedef enum
{
    BLOCK_START_IDLE = 0,
    BLOCK_START_HOLD,
    BLOCK_START_FORCE_ONE_REV,
    BLOCK_START_RAMP_HALL
} block_start_state_t;

typedef struct
{
    block_start_state_t state;

    uint8_t cmd_idx;
    uint8_t steps_done;

    uint16_t tick;

    uint32_t edge_start;
    uint32_t edge_last;

    float32_t duty;

} block_start_t;

static block_start_t block_start;

// Hall measurmente
typedef struct
{
    volatile uint8_t   lut_idx;    
    volatile uint8_t   prev_lut_idx;
    volatile uint32_t edge_count;
    
    volatile uint32_t  prev_Count;
    volatile bool	   overflow;
	
	volatile bool	   correct_angle_set;
	volatile float32_t correct_theta;
	
	volatile float32_t we_hall;
	
	volatile uint32_t last_edge_cnt;
	volatile float32_t theta_sector;
} hall_meas_t;

enum {
    HALL_FAULT_NONE          = 0,
    HALL_FAULT_INVALID_STATE = 1u << 0,
    HALL_FAULT_INVALID_TRANS = 1u << 1,
    HALL_FAULT_GLITCH        = 1u << 2,
    HALL_FAULT_TIMEOUT       = 1u << 3,
};



// Params for pre alignment
#define M_COARSE              (0.002f)
#define M_FINE                (0.003f)
#define M_POL                 (0.004f)

#define INJ_ON_CYCLES_COARSE  (300)
#define INJ_OFF_CYCLES_COARSE (400)

#define INJ_ON_CYCLES_FINE    (300)
#define INJ_OFF_CYCLES_FINE   (400)

#define INJ_ON_CYCLES_POL     (300)
#define INJ_OFF_CYCLES_POL    (400)

// Values
#define TWO_PI          6.2831853072f
#define PI              3.1415926536f
#define TWO_o_THREE     0.6666666667f
#define SQRT3_o_2       0.8660254038f
#define ONE_o_SQRT3     0.5773502692f
#define ONE_o_THREE     0.3333333333f

// system frequenzy
#define SysFreq 240000000

// Block defines
// LUT_SIZE for Block
#define LUT_SIZE 6

// Values for High, Low and High Z
#define HIGH                                1
#define LOW                                -1
#define OFF                                 0

// Values for Phases 
#define A                                   0
#define B                                   1
#define C                                   2

//Controller Interrupt Time
#define CONTROLLER_INTERRUPT_TIME 0.00032  // 320 µs

// Voltage supoply
#define VDD 36.0f

// Rated Current
#define Ir 35.0f

// MotorValues
#define RS 0.035f
#define LS 0.000086f

//Communication
#define DBG_STARTBYTE   (0xAAu)
#define DBG_WORDS       (8u)
#define DBG_PAYLOAD_LEN (DBG_WORDS * 4u)   // 32 Bytes

// print global vars
typedef struct
{
	float32_t ibus;
	float32_t vbus;
	float32_t id;
	float32_t iq;
	float32_t we_ref;
	float32_t we;
	float32_t we_hall;
	float32_t we_OBS;
	float32_t th_obs;
	float32_t th_hall;
	float32_t vd;
	float32_t vq;
	float32_t valpha;
	float32_t vbeta;
	float32_t ialpha;
	float32_t ibeta;
	float32_t iq_ref;
	float32_t Duty;
	uint32_t PCB_TEMP;
	uint32_t BLDC_TEMP;
}Print_t;


/*******************************************************************************
* Macros
*******************************************************************************/


/*******************************************************************************
* Global Variables
*******************************************************************************/

// ===== Control selection / FSM requests =====
typedef enum {	SYSTEM_OFF, SYSTEM_INIT, SYSTEM_ENABLE, SYSTEM_READY, 
				SYSTEM_STARTUP_FOC_PREALIGN, SYSTEM_FOC_INIT, SYSTEM_STARTUP_FOC_OPENLOOP, SYSTEM_RUN_FOC, SYSTEM_SHUTDOWN_FOC_CMD, SYSTEM_SHUTDOWN_FOC,
				SYSTEM_TURN_BLOCK, SYSTEM_STARTUP_BLOCK, SYSTEM_RUN_FOC_TO_BLOCK,SYSTEM_RUN_BLOCK, SYSTEM_SHUTDOWN_BLOCK_CMD, SYSTEM_SHUTDOWN_BLOCK, 
				SYSTEM_DISABLE, SYSTEM_FAULT} system_state_t;
volatile system_state_t system_state = SYSTEM_INIT;

typedef enum {	FOC_SENSORED, FOC_SENSORLESS} foc_type_t;
volatile foc_type_t foc_type = FOC_SENSORED;
volatile bool foc_type_changed_flag = false;

typedef enum {	FOC_IQ_CONTROLLED, FOC_SPEED_CONTROLLED} foc_controller_type_t;
volatile foc_controller_type_t foc_controller_type = FOC_SPEED_CONTROLLED;

typedef enum {	ENABLE_SYSTEM,
				DISABLE_SYSTEM,
				SWITCH_CTRL_METHODE,
				SWITCH_CONTROLLER_METHODE,
				START_FOC,
				START_BLOCK,
				STOP_FOC,
				STOP_BLOCK,
				ENABLE,
				DISABLE,
				NO_REQ }system_req_t;
volatile system_req_t system_req = NO_REQ;

// Interruptconfig
cy_stc_sysint_t Controller_counter_intr_config = { .intrSrc = Controller_Counter_IRQ, .intrPriority = 2U };
cy_stc_sysint_t Speed_Measurment_intr_config   = { .intrSrc = Speed_Measurment_Counter_IRQ, .intrPriority = 3U };
cy_stc_sysint_t hall_isr3_config               = { .intrSrc = ioss_interrupts_sec_gpio_8_IRQn, .intrPriority = 0U };
cy_stc_sysint_t hall_isr12_config              = { .intrSrc = ioss_interrupts_sec_gpio_9_IRQn, .intrPriority = 0U };
cy_stc_sysint_t fifo_isr_cfg             	   = { .intrSrc = pass_interrupt_fifos_IRQn, .intrPriority = 1U };
cy_stc_sysint_t pwm_reload_intr_config         = { .intrSrc = PWM_Counter_U_IRQ, .intrPriority =4U};
cy_stc_sysint_t Safety_intr_config			   = { .intrSrc = Safety_Counter_IRQ, .intrPriority = 5U};
cy_stc_sysint_t Uart_intr_config			   = { .intrSrc = Message_Counter_IRQ, .intrPriority = 6U};

// DEBUG_UART
static cy_stc_scb_uart_context_t DEBUG_UART_context;
static mtb_hal_uart_t DEBUG_UART_hal_obj;

// ADC - Calibration
adc_cal_ls_clamp_t adc_calibration;

// ADC - meas values with voltage and current data
volatile  meas_si_t adc_meas;

// calculated voltages for transformation
volatile ab_t invClarkeVoltage;
volatile dq_t invParkVoltage;

// prealignment
prealign_t preAlignment;
volatile bool inj_collect_now = false;     // gets true in ON
volatile float32_t inj_theta_now = 0.0f;
volatile float32_t last_imag = 0.0f;       // ADC-ISR writes values in Peak

// Hall measurement
static hall_meas_t hall_values = {};

// PLL
static mc_pll_t mc_pll;
static SensorlessObserver_t sl_obs;

// Block
const uint8_t hall_to_lut[8] =
{
    255, // 000
    5,   // 001
    3,   // 010
    4,   // 011
    1,   // 100
    0,   // 101
    2,   // 110
    255  // 111
};

const float32_t lut_to_theta[6] = 
{
	0.26179939,
	1.57079633,
	2.87979327,
	-2.87979327,
	-1.57079633,
	-0.26179939
};

const float32_t lut_to_theta_sector[6] = 
{
	0.0,
	1.04719755,
	2.0943951,
	3.14159265,
	-2.0943951,
	-1.04719755
};

// For elf:
volatile float32_t We_ref = 0.0;
volatile float32_t We = 0.0;
volatile float32_t Iq_ref = 0.0;
volatile float32_t Iq = 0.0;
volatile float32_t Id = 0.0;
volatile float32_t Vd = 0.0;
volatile float32_t Vq = 0.0;
volatile float32_t Duty = 0.0;
volatile float32_t PCB_Temp = 0.0;
volatile float32_t BLDC_Temp = 0.0;
volatile float32_t I_Bus = 0.0;
volatile float32_t V_Bus = 0.0;
volatile float32_t Va = 0.0;
volatile float32_t Vb = 0.0;
volatile float32_t Vc = 0.0;
volatile float32_t Ia = 0.0;
volatile float32_t Ib = 0.0;
volatile float32_t Ic = 0.0;
volatile uint8_t Enable = 0U;
volatile uint8_t FOC = 0U;
volatile uint8_t Torque_Controlled = 0U;
volatile uint8_t Start = 0U;
volatile uint8_t Sensored = 0U;

// Test Vars
volatile Print_t PrintVars;
volatile float32_t ALPHA = 0.0f;
volatile float32_t BETA = 0.0f;
volatile bool kp_on = true;
/*******************************************************************************
* Functions
*******************************************************************************/
void enable();
void disable();
void init();
void pass_0_sar_0_fifo_0_buffer_0_callback();
void pwm_reload_intr_handler();
void controller_counter_intr_handler();
void speed_measurment_intr_handler();
void adc_calibration_start_lowside_clamp(uint32_t target_samples, uint32_t warmup_samples);
void adc_calibration_feed_lowside_clamp(const int16_t *data, const uint8_t *chan, uint8_t n);
void low_sides_all_on(void);
void high_sides_all_on(void);
static inline void _clarke_ab(float32_t ia, float32_t ib, float32_t ic, float32_t *alpha, float32_t *beta);
static inline void _park_dq(float32_t alpha, float32_t beta, float32_t s, float32_t c, float32_t *d, float32_t *q);
static inline void _inv_park_ab(float32_t d, float32_t q, float32_t s, float32_t c, float32_t *alpha, float32_t *beta);
static inline void _inv_clarke_abc(float32_t alpha, float32_t beta, float32_t *a, float32_t *b, float32_t *c);
static inline float32_t _wrap_pi(float32_t x);
static inline int32_t _argmax_f32(const float32_t *a, int n);
static inline void _apply_vector_rad(float32_t theta_rad, float32_t m);
static inline void _prepare_coarse(prealign_t *p);
static inline void _prepare_six_around(prealign_t *p, float32_t theta0, float32_t delta_rad);
static inline void _prepare_polarity(prealign_t *p, float32_t theta0);
static inline void _prealign_start(void);
static inline void _prealign_step_pwm(void);
float32_t Prealign_GetThetaRad(const prealign_t *pa);
static inline float32_t _DEG2RAD_F(float32_t x);
static inline void _svpwm(float32_t Va, float32_t Vb, float32_t Vc, float32_t overmod);
void set_PWM(TCPWM_Type* hw, uint32_t num, uint8_t phase, int16_t lut_array[LUT_SIZE][3],uint8_t lut_idx, float32_t duty);
static inline float32_t _sat(float32_t x, float32_t min, float32_t max);
void SMO_Init(smo_t *smo, PI_t *pll);
static inline void _SMO_Update(smo_t *smo, PI_t *pll, float32_t iAlpha, float32_t iBeta, float32_t vAlpha, float32_t vBeta);
void init_pi_smo(PI_t *s);
//static inline float32_t _SMO_GetTheta(const smo_t* smo);
//static inline float32_t _SMO_GetOmega(const smo_t* smo);
//static inline float32_t _SMO_GetSpeed(const smo_t* smo);
static inline void _mc_pll_reset(mc_pll_t *pll, float32_t theta_init, float32_t omega_init);
static inline void _mc_pll_init(mc_pll_t *pll, float32_t Ts, float32_t Rs, float32_t L_est, float32_t observer_leak_hz, float32_t pll_bw_hz, float32_t pll_zeta, float32_t max_omega_elec);
static inline void _mc_pll_update(mc_pll_t *pll, float32_t u_alpha, float32_t u_beta, float32_t i_alpha, float32_t i_beta);
static inline void _mc_pll_seed(mc_pll_t *pll, float32_t theta_e, float32_t omega_e);
static inline float32_t _pi_controller_step(PI_t *c, float32_t setpoint, float32_t measurement);
void init_pi_d(PI_t *d, float32_t vd);
void init_pi_q(PI_t *q, float32_t vq);
void init_pi_speed(PI_t *s);
static inline void _open_loop_step(float32_t *vd, float32_t *vq, float32_t we);
void Poti_read(void);
void safety_intr_handler();
static inline void _pwm_all_enable();
static inline void _pwm_all_disable();
uint8_t read_hall_state(void);
static inline int8_t _get_direction(uint8_t lut_idx, uint8_t prev_lut_idx);
static inline float32_t _get_correct_theta(uint8_t lut_idx, uint8_t prev_lut_idx);
void hall_interrupt_handler(void);
static inline float32_t _HALL_get_theta(const hall_meas_t* h);
static inline float32_t _HALL_get_we(hall_meas_t* hall);
static void init_pi_block_speed(PI_t *s);
static void system_fsm_step();
static inline void _Block(float32_t Duty, uint8_t lut_idx);
static inline void foc_switch_ctrl_methode();
void sevSw_on();
void sevSw_off();
static inline bool _is_foc_active(system_state_t st);
static inline bool _is_block_active(system_state_t st);
static void panel_command_step(void);
static void panel_command_step(void);
static inline uint8_t _block_step_idx(uint8_t idx, int8_t dir);
static inline void _BlockStartup_Begin(block_start_t *bs, uint8_t start_idx, uint32_t edge_count);
static inline bool _BlockStartup_Step(block_start_t *bs,
                                      hall_meas_t *hall,
                                      PI_t *speed_pi,
                                      float32_t *duty_out,
                                      float32_t *we_out);
                                      
static inline uint8_t _block_step_idx(uint8_t idx, int8_t dir);
static inline void _BlockStartup_Begin(block_start_t *bs, uint8_t start_idx, uint32_t edge_count);
static inline bool _BlockStartup_Step(block_start_t *bs,
                                      hall_meas_t *hall,
                                      PI_t *speed_pi,
                                      float32_t *duty_out,
                                      float32_t *we_out);                                      
/*******************************************************************************
* Function Definitions
*******************************************************************************/

/*******************************************************************************
* Function Name: main
********************************************************************************
* Summary:
* This is the main function for CPU. It...
*    1.
*    2.
*
* Parameters:
*  void
*
* Return:
*  int
*
*******************************************************************************/

/*******************************************************************************
* Function Name: static inline bool _is_foc_active(system_state_t st)
				 static inline bool _is_block_active(system_state_t st)

* Helpers: State groups
*******************************************************************************/


static inline bool _is_foc_active(system_state_t st)
{
    return (st == SYSTEM_STARTUP_FOC_PREALIGN) ||
           (st == SYSTEM_STARTUP_FOC_OPENLOOP) ||
           (st == SYSTEM_RUN_FOC);
}

static inline bool _is_block_active(system_state_t st)
{
    return (st == SYSTEM_STARTUP_BLOCK) ||
           (st == SYSTEM_RUN_BLOCK);
}

/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _pwm_all_enable()

* enables all three PWM Counter
*******************************************************************************/

static inline void _pwm_all_enable()
{
    Cy_TCPWM_PWM_Enable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
}

/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _pwm_all_disable()

* disables all three PWM Counter
*******************************************************************************/

static inline void _pwm_all_disable()
{
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_U_HW, PWM_Counter_U_NUM, 0u);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_V_HW, PWM_Counter_V_NUM, 0u);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_W_HW, PWM_Counter_W_NUM, 0u);

    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_W_HW, PWM_Counter_W_NUM);

    Cy_TCPWM_PWM_Disable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
}

/******************************************************************************/

/*******************************************************************************
* Function Name: void low_sides_all_on(void)

* sets all three phases to Ground
*******************************************************************************/
void low_sides_all_on(void)
{
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_U_HW, PWM_Counter_U_NUM, 0U);
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_V_HW, PWM_Counter_V_NUM, 0U);
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_W_HW, PWM_Counter_W_NUM, 0U);
	
	Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}

/******************************************************************************/

/*******************************************************************************
* Function Name: void high_sides_all_on(void)

* sets all three phases to VDC
*******************************************************************************/
void high_sides_all_on(void)
{
	uint32_t PWM_U_PeriodVal = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_U_HW, PWM_Counter_U_NUM);
	uint32_t PWM_V_PeriodVal = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_V_HW, PWM_Counter_V_NUM);
	uint32_t PWM_W_PeriodVal = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_W_HW, PWM_Counter_W_NUM);
	
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_U_HW, PWM_Counter_U_NUM, PWM_U_PeriodVal);
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_V_HW, PWM_Counter_V_NUM, PWM_V_PeriodVal);
	Cy_TCPWM_PWM_SetCompare0Val(PWM_Counter_W_HW, PWM_Counter_W_NUM, PWM_W_PeriodVal);
	
	Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _clarke_ab(float32_t ia, float32_t ib, float32_t ic, float32_t *alpha, float32_t *beta)

* Clarke Transformation from a,b,c to alpha, beta
*******************************************************************************/
static inline void _clarke_ab(float32_t ia, float32_t ib, float32_t ic, float32_t *alpha, float32_t *beta)
{
    // power-invariant Clarke (2/3 Skalierung)
    *alpha = TWO_o_THREE * (ia - 0.5*ib - 0.5*ic);
    *beta  = TWO_o_THREE * (SQRT3_o_2 * (ib - ic));
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _park_dq(float32_t alpha, float32_t beta, float32_t s, float32_t c, float32_t *d, float32_t *q)

* Park Transformation from alpha, beta to d, q
*******************************************************************************/
static inline void _park_dq(float32_t alpha, float32_t beta, float32_t s, float32_t c, float32_t *d, float32_t *q)
{
    *d = c*alpha + s*beta;
    *q = -s*alpha + c*beta;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _park_dq(float32_t alpha, float32_t beta, float32_t s, float32_t c, float32_t *d, float32_t *q)

* inverse Park Transformation from d, q to alpha, beta
*******************************************************************************/
static inline void _inv_park_ab(float32_t d, float32_t q, float32_t s, float32_t c, float32_t *alpha, float32_t *beta)
{
    *alpha = c*d - s*q;
    *beta  = s*d + c*q;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _inv_clarke_abc(float32_t alpha, float32_t beta, float32_t *a, float32_t *b, float32_t *c)

* inverse Park Transformation from alpha, beta to a, b, c
*******************************************************************************/
static inline void _inv_clarke_abc(float32_t alpha, float32_t beta, float32_t *a, float32_t *b, float32_t *c)
{
    *a = alpha;
    *b = -0.5*alpha + SQRT3_o_2*beta;
    *c = -0.5*alpha - SQRT3_o_2*beta;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _svpwm()

* -
*******************************************************************************/
/* TODO: Has to be documented */
static inline void _svpwm(float32_t Va, float32_t Vb, float32_t Vc, float32_t overmod)
{	
	float32_t Vmax = fmaxf(fmaxf(Va, Vb), Vc);
	float32_t Vmin = fminf(fminf(Va, Vb), Vc);
	float32_t Voff = -0.5*(Vmax+Vmin);
	
	Va += Voff; Vb += Voff; Vc += Voff;
	
	if (overmod > 0.0f)
	{
		float32_t scale = 1.0f + 0.15f * _sat(overmod,0.0f,1.0f);
		Va *= scale; Vb *= scale; Vc *= scale;
	}
	
	float32_t da = _sat(0.5f + Va / VDD, 0.0f, 1.0f);
	float32_t db = _sat(0.5f + Vb / VDD, 0.0f, 1.0f);
	float32_t dc = _sat(0.5f + Vc / VDD, 0.0f, 1.0f);
	
	uint32_t PWM_Period = Cy_TCPWM_PWM_GetPeriod0(PWM_Counter_U_HW, PWM_Counter_U_NUM);
	
	uint32_t compareU = PWM_Period * da;
	uint32_t compareV = PWM_Period * db;
	uint32_t compareW = PWM_Period * dc;
	
	Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_U_HW, PWM_Counter_U_NUM, compareU);
	Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_V_HW, PWM_Counter_V_NUM, compareV);
	Cy_TCPWM_PWM_SetCompare0BufVal(PWM_Counter_W_HW, PWM_Counter_W_NUM, compareW);
	
	Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_U_HW, PWM_Counter_U_NUM);
	Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_V_HW, PWM_Counter_V_NUM);
	Cy_TCPWM_TriggerCaptureOrSwap_Single(PWM_Counter_W_HW, PWM_Counter_W_NUM);	
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _Block(float32_t Duty, uint8_t lut_idx, bool direction_is_math_pos)

* -
*******************************************************************************/

static inline void _Block(float32_t duty, uint8_t lut_idx)
{	
/*
	static int16_t cclut[LUT_SIZE][3] =
	{
		{ HIGH, LOW,  OFF },
	    { HIGH, OFF, LOW },
	    { OFF, HIGH, LOW }, 
	    { LOW, HIGH, OFF }, 
	    { LOW, OFF, HIGH }, 
	    { OFF, LOW, HIGH }  
	};

	static int16_t lut[LUT_SIZE][3] = 
	{
		{HIGH, OFF, LOW},
		{OFF, HIGH, LOW},
		{LOW, HIGH, OFF},
		{LOW, OFF, HIGH},
		{OFF, LOW, HIGH},
		{HIGH, LOW,  OFF}
	};
	*/
	static int16_t lut[LUT_SIZE][3] =
	{
		{ HIGH, HIGH,  LOW },
	    { LOW, HIGH, LOW },
	    { LOW, HIGH, HIGH }, 
	    { LOW, LOW, HIGH }, 
	    { HIGH, LOW, HIGH }, 
	    { HIGH, LOW, LOW }  
	};
	
	static int16_t cclut[LUT_SIZE][3] = 
	{
		{HIGH, LOW, HIGH},
		{HIGH, LOW, LOW},
		{HIGH, HIGH, LOW},
		{LOW, HIGH, LOW},
		{LOW, HIGH, HIGH},
		{LOW, LOW,  HIGH}
	};
	
	set_PWM(PWM_Counter_U_HW, PWM_Counter_U_NUM, A, lut, lut_idx, duty);
	set_PWM(PWM_Counter_V_HW, PWM_Counter_V_NUM, B, lut, lut_idx, duty);
	set_PWM(PWM_Counter_W_HW, PWM_Counter_W_NUM, C, lut, lut_idx, duty);

}

void set_PWM(TCPWM_Type* hw, uint32_t num, uint8_t phase, int16_t lut_array[LUT_SIZE][3],uint8_t lut_idx, float32_t duty)
{
	uint32_t compare = (uint32_t)(Cy_TCPWM_PWM_GetPeriod0(hw, num) * duty);
	
	switch(lut_array[lut_idx][phase])
		{
			case HIGH:
				Cy_TCPWM_PWM_Enable(hw, num);
				Cy_TCPWM_PWM_SetCompare0BufVal(hw, num, compare);
				Cy_TCPWM_TriggerCaptureOrSwap_Single(hw, num);
				break;
			
			case LOW:
				Cy_TCPWM_PWM_Enable(hw, num);
				Cy_TCPWM_PWM_SetCompare0BufVal(hw, num, 0);
				Cy_TCPWM_TriggerCaptureOrSwap_Single(hw, num);
				break;
			
			case OFF:
				Cy_TCPWM_PWM_Disable(hw, num);
				break;
				
		}
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _apply_vector_rad(float32_t theta_rad, float32_t m)

* Applies a voltage vector based on theta_rad and factor m
*******************************************************************************/
static inline void _apply_vector_rad(float32_t theta_rad, float32_t m)
{
    theta_rad = _wrap_pi(theta_rad);

    float32_t Vmag = m * (adc_meas.vdc * ONE_o_SQRT3);
    invClarkeVoltage.alpha = Vmag * cosf(theta_rad);
    invClarkeVoltage.beta  = Vmag * sinf(theta_rad);
	float32_t va, vb, vc;
	_inv_clarke_abc(invClarkeVoltage.alpha, invClarkeVoltage.beta, &va, &vb, &vc);
    _svpwm(va, vb, vc, 0.0);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _prepare_coarse(prealign_t *p)
				 static inline void _prepare_six_around(prealign_t *p, float32_t theta0, float32_t delta_rad)
				 static inline void _prepare_polarity(prealign_t *p, float32_t theta0)

* Functions for pre Alignement
*******************************************************************************/
/*
static inline void _prepare_coarse(prealign_t *p)
{
    // 12 angle: 0..330° with 30°- steps (π/6)
    p->theta_count = 12;
    p->idx = 0;

    for (int i = 0; i < 12; i++)
    {
        float32_t th = (float32_t)i * (PI/6.0f);  
        p->theta_list[i] = _wrap_pi(th);
        p->peaks[i] = 0.0f;
    }
}

static inline void _prepare_six_around(prealign_t *p, float32_t theta0, float32_t delta_rad)
{
    static const float32_t k[6] = {-2.5f, -1.5f, -0.5f, +0.5f, +1.5f, +2.5f};
    p->theta_count = 6;
    p->idx = 0;

    for (int i = 0; i < 6; i++)
    {
        p->theta_list[i] = _wrap_pi(theta0 + k[i] * delta_rad);
        p->peaks[i] = 0.0f;
    }
}

static inline void _prepare_polarity(prealign_t *p, float32_t theta0)
{
    p->theta_count = 2;
    p->idx = 0;
    p->theta_list[0] = _wrap_pi(theta0);
    p->theta_list[1] = _wrap_pi(theta0 + PI);
    p->peaks[0] = p->peaks[1] = 0.0f;
}
*/
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline float32_t _wrap_pi(float32_t x)

* Function used to wrap angle in [-pi; +pi] 
*******************************************************************************/
static inline float32_t _wrap_pi(float32_t x)
{
    while (x >= PI)  x -= TWO_PI;
    while (x < -PI)  x += TWO_PI;
    return x;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: inline float32_t _sat(float32_t x, float32_t min, float32_t max)

* Function satuats between max and min value
*******************************************************************************/
static inline float32_t _sat(float32_t x, float32_t min, float32_t max)
{
	if(x < min) return min;
	if(x > max) return max;
	return x;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline float32_t _DEG2RAD_F(float32_t x)

* Function used to calcultate deg out of rad
*******************************************************************************/
static inline float32_t _DEG2RAD_F(float32_t x)
{
    return x*(PI/180.0f);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline int32_t _argmax_f32(const float32_t *a, int n)

* Function used to get the maximum value out of multiple values
*******************************************************************************/
static inline int32_t _argmax_f32(const float32_t *a, int n)
{
    int k = 0;
    for (int i = 1; i < n; i++)
        if (a[i] > a[k]) k = i;
    return k;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void speed_measurment_intr_handler(void)

* Interrupt handler uses Hall signals to calculate the electical and machincal speed of the machine
*******************************************************************************/
void speed_measurment_intr_handler()
{
	uint32_t intrStatus = Cy_TCPWM_GetInterruptStatusMasked(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
	
	hall_values.overflow = true;
	
	Cy_TCPWM_ClearInterrupt(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM, intrStatus);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void safety_intr_handler()

* Interrupt handler to turn off the machine
*******************************************************************************/
void safety_intr_handler()
{
	uint32_t intrStatus = Cy_TCPWM_GetInterruptStatusMasked(Safety_Counter_HW, Safety_Counter_NUM);
	
    //system_state = SYSTEM_FAULT;
	
	Cy_TCPWM_ClearInterrupt(Safety_Counter_HW, Safety_Counter_NUM, intrStatus);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void foc_switch_ctrl_methode()

* 
*******************************************************************************/

static inline void _SMO_Seed(smo_t *smo, float32_t theta_e, float32_t omega_e)
{
    theta_e = _wrap_pi(theta_e);
	
	smo->theta_hat   = theta_e - smo->theta_shift;
    smo->theta_rad   = theta_e;

    smo->omega_hat   = omega_e;
    smo->omega_hat_f = omega_e;

    // PLL-Integrator auf aktuelle elektrische Frequenz vorladen
    smo->integ_e     = omega_e;

}

static inline void _SMO_SeedFromFOCAngle(smo_t *smo, float32_t theta_foc, float32_t omega_e)
{
    theta_foc = _wrap_pi(theta_foc);

    /*
     * Weil _SMO_GetTheta() später theta_hat + theta_shift zurückgibt,
     * muss theta_hat so gesetzt werden, dass direkt nach dem Seed gilt:
     *
     * theta_rad == theta_foc
     */
    smo->theta_hat = _wrap_pi(theta_foc + smo->theta_shift);
    smo->theta_rad = theta_foc;

    smo->omega_hat   = omega_e;
    smo->omega_hat_f = omega_e;

    smo->integ_e = omega_e;

    smo->i_alpha_prev = 0.0f;
    smo->i_beta_prev  = 0.0f;
}

static inline void foc_switch_ctrl_methode()
{
    if (foc_type == FOC_SENSORLESS)
    {
        foc_type = FOC_SENSORED;
    }
    else
    {
        float32_t th_h = _HALL_get_theta(&hall_values);
        float32_t we_h = _HALL_get_we(&hall_values);

        SMO.theta_hat   = _wrap_pi(th_h);
        SMO.theta_rad   = _wrap_pi(th_h);
        SMO.omega_hat   = we_h;
        SMO.omega_hat_f = we_h;
        SMO.integ_e     = we_h;
        SMO.theta_shift = 0.87;

        foc_type = FOC_SENSORLESS;
    }
}

/******************************************************************************/

/*******************************************************************************
* Function Name: void SMO_Init(smo_t *smo)
				 void inline _SMO_Update(smo_t *smo, float32_t iAlpha, float32_t iBeta, float32_t vAlpha, float32_t vBeta)
				 static inline float32_t _SMO_GetTheta(const smo_t* smo)
				 static inline float32_t _SMO_GetOmega(const smo_t* smo)
				 static inline float32_t _SMO_GetSpeed(const smo_t* smo)
				 
* All function for Slidemode Observer to calc. the rotor angle
*******************************************************************************/

void SMO_Init(smo_t *smo, PI_t *pll)
{
	smo->R = RS;
    smo->L = LS;
    smo->Ts = CONTROLLER_INTERRUPT_TIME;
    smo->fs = 1.0/CONTROLLER_INTERRUPT_TIME;
    smo->p  = 1.0;
    
    smo->ealpha_f = 0.0f;  smo->ebeta_f = 0.0f;
    smo->i_alpha_prev = 0.0f;  smo->i_beta_prev = 0.0f;
    smo->theta_prev = 0.0f;
    
    // PLL-Startwerte (z.B. aus deinem Open-Loop)
    smo->theta_hat = 0.0f;
    smo->omega_hat = 0.0f;
    smo->integ_e   = 0.0f;

    float w_pll = TWO_PI * 5.35;
    SMO.Kp_pll = 0.56 * w_pll;
    SMO.Ki_pll = (w_pll*w_pll);
    SMO.theta_emf_raw = 0.0f;
    
    SMO.w_e0_emf = w_pll * 20.0;
    SMO.alpha_emf = 1.0f - expf(-SMO.w_e0_emf * CONTROLLER_INTERRUPT_TIME);
    if (SMO.alpha_emf > 1.0f) SMO.alpha_emf = 1.0f;
    if (SMO.alpha_emf < 0.0f) SMO.alpha_emf = 0.0f;
    
    smo->theta_rad = 0.0;
    smo->w_rad_s = 0.0f;
    
    smo->alpha_omega = 0.0613;
    
    smo->i_alpha_f = 0.0;
	smo->i_beta_f = 0.0;
    
    smo->omega_hat_f = 0.0f;
    
    smo->theta_shift = 0.86; //0.36f
    
    void init_pi_smo(PI_t *s);
    
}
/*
static inline void _SMO_Update(smo_t *smo, PI_t *pll, float32_t iAlpha, float32_t iBeta, float32_t vAlpha, float32_t vBeta)
{
    const float32_t PHASE_ERR_MAX = 0.8f;      // rad, Begrenzung für PLL-Fehler
    const float32_t EMF_MIN = 0.002f;          // V, Mindestwert gegen Division durch 0
	
	// 1) Alpha/Beta-Ströme filtern
	// alpha_i vorher in der Init berechnen:
	// alpha_i = 1 - expf(-2*pi*fc_i*Ts)
	
	
	smo->i_alpha_f += 0.06*(iAlpha - smo->i_alpha_f); //0.206
	smo->i_beta_f += 0.06*(iBeta - smo->i_beta_f);
	smo->u_alpha_f += 0.06*(vAlpha - smo->u_alpha_f);
	smo->u_beta_f += 0.06*(vBeta - smo->u_beta_f);

	 // 2) Stromänderung aus den gefilterten Strömen berechnen
	 // Wichtig: Wenn du i filterst, dann auch R*i und L*di/dt mit i_f rechnen.

	
	float32_t di_alpha = (smo->i_alpha_f - smo->i_alpha_f_prev) * smo->fs;
	float32_t di_beta  = (smo->i_beta_f  - smo->i_beta_f_prev)  * smo->fs;
	
	smo->i_alpha_f_prev = smo->i_alpha_f;
	smo->i_beta_f_prev  = smo->di_beta_f;

	 
	float32_t e_alpha = smo->u_alpha_f - (smo->R * smo->i_alpha_f) - (smo->L * di_alpha);
	float32_t e_beta  = smo->u_beta_f  - (smo->R * smo->i_beta_f)  - (smo->L * di_beta);

	smo->ealpha_f += 0.06*(e_alpha - smo->ealpha_f);
	smo->ebeta_f += 0.06*(e_beta - smo->ebeta_f);
	

	 float32_t sin_t = sinf(smo->theta_hat);
	float32_t cos_t = cosf(smo->theta_hat);
	
	float32_t e_mag = sqrtf((smo->ealpha_f * smo->ealpha_f) +
	                        (smo->ebeta_f  * smo->ebeta_f));
	float32_t inv_e_mag = 1.0f / fmaxf(e_mag, EMF_MIN);
	
	float32_t phase_err = ((smo->ebeta_f * sin_t) +
	                        (smo->ealpha_f * cos_t)) * inv_e_mag;
	

	smo->omega_hat = _pi_controller_step(pll, 0.0, phase_err);


	smo->theta_hat = _wrap_pi(smo->theta_hat + (smo->Ts * smo->omega_hat));
	
	smo->theta_rad = _wrap_pi(smo->theta_hat + smo->theta_shift);
	
	smo->omega_hat_f = 	smo->omega_hat;
	
	smo->theta_emf_dbg = _wrap_pi(atan2f(-smo->ealpha_f, smo->ebeta_f));
	smo->e_mag = e_mag;
	smo->phase_err = phase_err;
}
*/
static inline void _SMO_Update(smo_t *smo, PI_t *pll, float32_t iAlpha, float32_t iBeta, float32_t vAlpha, float32_t vBeta)
{
	const float32_t di_alpha = (iAlpha - smo->i_alpha_prev) * smo->fs;
    const float32_t di_beta  = (iBeta  - smo->i_beta_prev)  * smo->fs;
	
	// EMF = v - R*i - L*di/dt
    float32_t e_alpha = vAlpha - (smo->R * iAlpha) - (smo->L * di_alpha);
    float32_t e_beta  = vBeta  - (smo->R * iBeta)  - (smo->L * di_beta);
	
	const float32_t a = smo->alpha_emf;
    smo->ealpha_f += a * (e_alpha - smo->ealpha_f);
    smo->ebeta_f  += a * (e_beta  - smo->ebeta_f);
	
	float32_t e_theta = -((smo->ebeta_f * sinf(smo->theta_hat)) + (smo->ealpha_f * cosf(smo->theta_hat)));
	
	// PLL mit einfachem Antiwindup
    const float32_t OMEGA_MAX = 670.0f;
    float32_t omega_u = smo->Kp_pll * e_theta + smo->integ_e;
    float32_t omega_limited = fminf(fmaxf(omega_u, -OMEGA_MAX), OMEGA_MAX);
    smo->omega_hat = omega_limited;
    
    // Back-calculation (k_aw ≈ ω_n)
    const float k_aw = 2.0f * 3.14159265f * 15.0f;
    smo->integ_e += (smo->Ki_pll * e_theta + (omega_limited - omega_u) * k_aw) * smo->Ts;
	
    smo->theta_hat = _wrap_pi(smo->theta_hat + smo->Ts * smo->omega_hat);
    smo->theta_rad = _wrap_pi(smo->theta_hat + smo->theta_shift);

    // w-Glättung (für Anzeige)
    smo->omega_hat_f += smo->alpha_omega * (smo->omega_hat - smo->omega_hat_f);
	
    smo->i_alpha_prev = iAlpha;
    smo->i_beta_prev  = iBeta;
}


static inline float32_t _SMO_GetTheta(const smo_t* smo){ return smo->theta_rad; }
static inline float32_t _SMO_GetOmega(const smo_t* smo){ return smo->omega_hat_f; }
static inline float32_t _SMO_GetSpeed(const smo_t* smo){ return (smo->omega_hat / (TWO_PI * smo->p)) * 60.0f;}

/******************************************************************************/


/*******************************************************************************
* Function Name: 

				 
* 
*******************************************************************************/

uint8_t read_hall_state(void)
{
    uint8_t H1 = Cy_GPIO_Read(HALL1_PORT, HALL1_PIN);
    uint8_t H2 = Cy_GPIO_Read(HALL2_PORT, HALL2_PIN);
    uint8_t H3 = Cy_GPIO_Read(HALL3_PORT, HALL3_PIN);
    return (H1 << 2) | (H2 << 1) | H3;
}



void hall_interrupt_handler(void)
{
	
	uint8_t lut_index = hall_to_lut[read_hall_state()];
	
    if (lut_index == 255U)
    {
        Cy_GPIO_ClearInterrupt(HALL1_PORT, HALL1_PIN);
        Cy_GPIO_ClearInterrupt(HALL2_PORT, HALL2_PIN);
        Cy_GPIO_ClearInterrupt(HALL3_PORT, HALL3_PIN);
        return;
    }
	
	
	hall_values.lut_idx    = lut_index;
	hall_values.theta_sector = lut_to_theta_sector[lut_index];
	hall_values.edge_count++;
	hall_values.prev_lut_idx = lut_index;
	
	if (Cy_TCPWM_Counter_GetStatus(Safety_Counter_HW, Safety_Counter_NUM) & CY_TCPWM_COUNTER_STATUS_COUNTER_RUNNING)
	{
		Cy_TCPWM_TriggerStopOrKill_Single(Safety_Counter_HW, Safety_Counter_NUM);
		Cy_TCPWM_Counter_SetCounter(Safety_Counter_HW, Safety_Counter_NUM, 0U);
	}
	Cy_TCPWM_TriggerStart_Single(Safety_Counter_HW, Safety_Counter_NUM);
	
	if (Cy_TCPWM_Counter_GetStatus(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM) & CY_TCPWM_COUNTER_STATUS_COUNTER_RUNNING)
	{
		uint32_t count = Cy_TCPWM_Counter_GetCounter(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
		if (hall_values.overflow == false)
        {
            uint32_t diff_count = (count - hall_values.prev_Count);
            if (diff_count > 0u)
            {
                float32_t timePerHall = (float32_t)diff_count / (float32_t)SysFreq;
                float32_t we_mag = TWO_PI / (timePerHall * (float32_t)LUT_SIZE);
                hall_values.we_hall = we_mag;
            }
            hall_values.prev_Count = count;
        }
		else 
		{
			hall_values.prev_Count = count;
			hall_values.overflow = false;	
		}
		hall_values.last_edge_cnt = count;
	}
	else 
	{
		Cy_TCPWM_TriggerStart_Single(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
        hall_values.prev_Count = Cy_TCPWM_Counter_GetCounter(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
        hall_values.last_edge_cnt = hall_values.prev_Count;
	}
	
    Cy_GPIO_ClearInterrupt(HALL1_PORT, HALL1_PIN);
    Cy_GPIO_ClearInterrupt(HALL2_PORT, HALL2_PIN);
    Cy_GPIO_ClearInterrupt(HALL3_PORT, HALL3_PIN);
}

static inline float32_t _HALL_get_theta(const hall_meas_t* h)
{
    uint32_t now = Cy_TCPWM_Counter_GetCounter(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    uint32_t diff = (now - h->last_edge_cnt);
    float32_t dt = (float32_t)diff / (float32_t)SysFreq;

    float32_t dtheta = h->we_hall * dt;

    return _wrap_pi(h->theta_sector + dtheta);
}

static inline float32_t _HALL_get_we(hall_meas_t* hall) {return hall->we_hall;}
/******************************************************************************/


/*******************************************************************************
* Function Name: float32_t inline _pi_controller_step(PI_t *c, float32_t setpoint, float32_t measurement)

* PI COntroller function
*******************************************************************************/
static inline uint8_t _block_step_idx(uint8_t idx, int8_t dir)
{
    if (dir >= 0)
    {
        return (idx >= 5u) ? 0u : (uint8_t)(idx + 1u);
    }
    else
    {
        return (idx == 0u) ? 5u : (uint8_t)(idx - 1u);
    }
}

static inline void _BlockStartup_Begin(block_start_t *bs, uint8_t start_idx, uint32_t edge_count)
{
    memset(bs, 0, sizeof(*bs));

    bs->state      = BLOCK_START_HOLD;
    bs->cmd_idx    = start_idx;
    bs->steps_done = 0u;
    bs->tick       = 0u;

    bs->edge_start = edge_count;
    bs->edge_last  = edge_count;

    bs->duty       = BLOCK_START_KICK_DUTY;
}

static inline bool _BlockStartup_Step(block_start_t *bs,
                                      hall_meas_t *hall,
                                      PI_t *speed_pi,
                                      float32_t *duty_out,
                                      float32_t *we_out)
{
    bool startup_done = false;

    uint32_t edges_now = hall->edge_count;
    float32_t we_now = hall->we_hall;

    switch (bs->state)
    {
        case BLOCK_START_IDLE:
        {
            bs->state = BLOCK_START_HOLD;
            bs->tick = 0u;
        } break;

        case BLOCK_START_HOLD:
        {
            /*
             * Anfangssektor kurz halten.
             * Dadurch baut sich Drehmoment auf, bevor die Zwangskommutierung startet.
             */
            _Block(bs->duty, bs->cmd_idx);

            bs->tick++;

            if (bs->tick >= BLOCK_START_HOLD_TICKS)
            {
                bs->tick = 0u;
                bs->steps_done = 0u;
                bs->edge_start = edges_now;
                bs->edge_last = edges_now;
                bs->state = BLOCK_START_FORCE_ONE_REV;
            }
        } break;

        case BLOCK_START_FORCE_ONE_REV:
        {
            /*
             * Eine elektrische Runde mit konstantem Duty zwangsweise drehen.
             * Hier NICHT Hall verwenden, sondern cmd_idx aktiv weiterschalten.
             */
            _Block(bs->duty, bs->cmd_idx);

            bs->tick++;

            if (bs->tick >= BLOCK_START_STEP_TICKS)
            {
                bs->tick = 0u;
                bs->cmd_idx = _block_step_idx(bs->cmd_idx, BLOCK_START_DIR);
                bs->steps_done++;

                if (bs->steps_done >= 6u)
                {
                    uint32_t edge_diff = edges_now - bs->edge_start;

                    if (edge_diff >= BLOCK_START_MIN_HALL_EDGES)
                    {
                        /*
                         * Rotor wurde mitgenommen.
                         * Jetzt auf echte Hall-Kommutierung wechseln und Duty rampen.
                         */
                        bs->state = BLOCK_START_RAMP_HALL;
                        bs->tick = 0u;
                        bs->edge_last = edges_now;

                        if (hall->lut_idx < 6u)
                            bs->cmd_idx = hall->lut_idx;
                    }
                    else
                    {
                        /*
                         * Rotor wurde noch nicht sicher mitgenommen.
                         * Start-Duty erhöhen und nochmal eine Runde versuchen.
                         */
                        bs->duty += BLOCK_START_KICK_DUTY_STEP;

                        if (bs->duty > BLOCK_START_KICK_DUTY_MAX)
                            bs->duty = BLOCK_START_KICK_DUTY_MAX;

                        bs->steps_done = 0u;
                        bs->tick = 0u;
                        bs->edge_start = edges_now;

                        if (hall->lut_idx < 6u)
                            bs->cmd_idx = hall->lut_idx;

                        bs->state = BLOCK_START_HOLD;
                    }
                }
            }
        } break;

        case BLOCK_START_RAMP_HALL:
        {
            /*
             * Ab hier normale Hall-Kommutierung,
             * aber Duty wird offen hochgerampt, bis 200 rad/s erreicht sind.
             */
            uint8_t idx = hall->lut_idx;

            if (idx >= 6u)
                idx = bs->cmd_idx;

            bs->cmd_idx = idx;

            _Block(bs->duty, idx);

            /*
             * Duty langsam erhöhen.
             */
            bs->duty += BLOCK_START_RAMP_STEP;

            if (bs->duty > BLOCK_START_RAMP_MAX_DUTY)
                bs->duty = BLOCK_START_RAMP_MAX_DUTY;

            /*
             * Stall-Erkennung:
             * Wenn länger keine Hall-Flanke kommt, nochmal zwangsweise eine Runde drehen.
             */
            if (edges_now != bs->edge_last)
            {
                bs->edge_last = edges_now;
                bs->tick = 0u;
            }
            else
            {
                bs->tick++;

                if ((bs->tick >= BLOCK_START_STALL_TICKS) &&
                    (we_now < (0.5f * BLOCK_START_TARGET_WE)))
                {
                    bs->tick = 0u;
                    bs->steps_done = 0u;
                    bs->edge_start = edges_now;
                    bs->state = BLOCK_START_FORCE_ONE_REV;
                }
            }

            /*
             * Umschalten in den geschlossenen Block-Speed-Regler.
             */
            if (we_now >= BLOCK_START_TARGET_WE)
            {
                init_pi_block_speed(speed_pi);

                /*
                 * Wichtig:
                 * PI-Ausgang auf aktuellen Duty setzen,
                 * damit beim Übergang kein Duty-Sprung nach unten entsteht.
                 */
                speed_pi->prevU = bs->duty;
                speed_pi->prevE = 0.0f;
                speed_pi->useIntFlag = true;

                startup_done = true;
            }
        } break;

        default:
        {
            bs->state = BLOCK_START_HOLD;
            bs->tick = 0u;
        } break;
    }

    *duty_out = bs->duty;
    *we_out = we_now;

    return startup_done;
}
/******************************************************************************/


/*******************************************************************************
* Function Name: float32_t inline _pi_controller_step(PI_t *c, float32_t setpoint, float32_t measurement)

* PI COntroller function
*******************************************************************************/
static inline float32_t _pi_controller_step(PI_t *c, float32_t setpoint, float32_t measurement)
{
	float32_t e = setpoint - measurement;
	
	float32_t u_unsat; 

	if (c->useIntFlag) u_unsat = c->prevU + c->kp * (e - c->prevE + c->ki * c->Ts * e);
	//else u_unsat = c->prevU + c->kp * (e - c->prevE);
	else u_unsat = c->kp * e;
	
	float32_t u_sat = _sat(u_unsat, c->out_min, c->out_max);
	
	if (u_unsat - u_sat > 0.01 || u_unsat - u_sat < -0.01) c->useIntFlag = false;
	else c->useIntFlag = true;

	c->prevE = e;
	c->prevU = u_sat;
	
	return u_sat;
}
/******************************************************************************/


/*******************************************************************************
* Function Name: static inline void _open_loop_step(float32_t *vd, float32_t *vq, float32_t we)

* Interrupt handler uses Hall signals to calculate the electical and machincal speed of the machine
*******************************************************************************/
static inline void _open_loop_step(float32_t *vd, float32_t *vq, float32_t we_mag)
{
    const float32_t vq_boost = 4.5f; 
    const float32_t we_ramp  = 0.0009f;  

    *vd = 0.0;
    *vq = vq_boost + we_ramp * we_mag;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void controller_counter_intr_handler()

* Interrupt handler for controller
*******************************************************************************/
void controller_counter_intr_handler()
{
	uint32_t intrStatus = Cy_TCPWM_GetInterruptStatusMasked(Controller_Counter_HW, Controller_Counter_NUM);
	Cy_TCPWM_ClearInterrupt(Controller_Counter_HW, Controller_Counter_NUM, intrStatus);
}

void controller()
{
	static const float32_t OL_TIME = 5.0;
	static const float32_t OL_WE = 200.0f;
	static const float32_t MAX_WE = 628.0f;
	static const float32_t OL_DUTY = 0.2;
	static const float32_t CALL_TIME = CONTROLLER_INTERRUPT_TIME;
	static const float32_t dwe = OL_WE * CALL_TIME / OL_TIME;
	static float32_t dduty = OL_DUTY * CALL_TIME/OL_TIME;
	meas_si_t measurment_data = adc_meas;
	
	float32_t we_ref = _sat(We_ref, OL_WE, MAX_WE);
	static float32_t we = 0.0f;
	
	static PI_t speed_block;
	static float32_t duty = 0.0;
	static uint8_t lut_index;
	static uint32_t count = 0U;
	
	static float32_t valpha_cmd_prev = 0.0f;
	static float32_t vbeta_cmd_prev  = 0.0f;
	static float32_t th;
	static PI_t d;
	static PI_t q;
	static PI_t speed_foc;
	static PI_t pll;
	float32_t iq_ref = _sat(Iq_ref, 0.01f, 40.0f);
	static float32_t ialpha = 0.0, ibeta = 0.0;
	static float32_t id = 0.0f, iq = 0.0f;
	static float32_t vd, vq;
	static float32_t valpha, vbeta;
	static float32_t va, vb, vc;
	static float32_t c = 0.0f, s = 0.0f;

	
	switch (system_state) 
	{
		case SYSTEM_TURN_BLOCK:
			we = 0.0;
			th = 0.0;
			count = 0U;
			system_state = SYSTEM_STARTUP_BLOCK;
		/*
			uint8_t start_idx = hall_to_lut[read_hall_state()];

		    if (start_idx == 255U)
		    {
		        low_sides_all_on();
		        duty = 0.0f;
		        system_state = SYSTEM_FAULT;
		        break;
		    }
		
		    hall_values.lut_idx = start_idx;
		    hall_values.prev_lut_idx = start_idx;
		    hall_values.theta_sector = lut_to_theta_sector[start_idx];
		
		    hall_values.we_hall = 0.0f;
		    hall_values.overflow = false;
		    hall_values.edge_count = 0u;
		
		    _BlockStartup_Begin(&block_start, start_idx, hall_values.edge_count);
		
		    duty = BLOCK_START_KICK_DUTY;
		    we = 0.0f;
		
		    system_state = SYSTEM_STARTUP_BLOCK;
		*/
		break;
		
		case SYSTEM_STARTUP_BLOCK:
		/*
		    if (_BlockStartup_Step(&block_start, &hall_values, &speed_block, &duty, &we))
		    {
		        system_state = SYSTEM_RUN_BLOCK;
		    }
		*/
			we += dwe;
			th = _wrap_pi(th + CALL_TIME *we);
			
		    c = cosf(th);
		    s = sinf(th);
		    _park_dq(ialpha, ibeta, s, c, &id, &iq);
		    
		    _open_loop_step(&vd, &vq, we);
			
			_inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
	    	
		    if (we >= OL_WE /2.0)
		    {	
				init_pi_block_speed(&speed_block);
				init_pi_d(&d, vd);
		        init_pi_q(&q, vq);
		        init_pi_speed(&speed_foc);
				speed_block.prevU = OL_DUTY;
		        system_state = SYSTEM_RUN_BLOCK;
		    }
		
		break;
		
		case SYSTEM_RUN_FOC_TO_BLOCK:
			_clarke_ab(measurment_data.iu, measurment_data.iv, measurment_data.iw, &ialpha, &ibeta);
			
			we = _HALL_get_we(&hall_values);
		    th = _HALL_get_theta(&hall_values);
		        
			
			c = cosf(th);
			s = sinf(th);
		    _park_dq(ialpha, ibeta, s, c, &id, &iq);
		    
		    iq_ref = _pi_controller_step(&speed_foc, OL_WE, we);
		
		    vd = _pi_controller_step(&d, 0.0f, id);
		    vq = _pi_controller_step(&q, iq_ref, iq);
		    
		    _inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
	    	
	    	if (count >=7000) 
	    	{
				count = 0U;
				system_state = SYSTEM_RUN_BLOCK;
			}
		break;
		
		case SYSTEM_RUN_BLOCK:
			we = _HALL_get_we(&hall_values);
			
			duty = _pi_controller_step(&speed_block, we_ref, we);
			
			_Block(duty, hall_values.lut_idx);			
		break;
		
		case SYSTEM_SHUTDOWN_BLOCK_CMD:
			we = _HALL_get_we(&hall_values);
			
			duty = _pi_controller_step(&speed_block, OL_WE, we);
			
			_Block(duty, hall_values.lut_idx);	
			
			if (we <= 1.1 * OL_WE) system_state = SYSTEM_SHUTDOWN_BLOCK;	
		break;
		
		case SYSTEM_SHUTDOWN_BLOCK:
			we = _HALL_get_we(&hall_values);
			
			duty = _pi_controller_step(&speed_block, 0.0, we);
			
			_Block(duty, hall_values.lut_idx);	
			
			if (we <= 10.0)
			{
				_Block(0.0, hall_values.lut_idx);
				system_state = SYSTEM_READY;	
			}		
			
		break;
		
		case SYSTEM_FOC_INIT:
			we = 0.0;
			th = preAlignment.theta_final_rad;
			_SMO_Seed(&SMO, th, we);
			system_state = SYSTEM_STARTUP_FOC_OPENLOOP;
		break;
		
		case SYSTEM_STARTUP_FOC_OPENLOOP:	    	
			_clarke_ab(measurment_data.iu, measurment_data.iv, measurment_data.iw, &ialpha, &ibeta);
			_SMO_Update(&SMO, &pll, ialpha, ibeta, valpha_cmd_prev, vbeta_cmd_prev);
			
			
			we += dwe;
			th = _wrap_pi(th + CALL_TIME *we);
			
		    c = cosf(th);
		    s = sinf(th);
		    _park_dq(ialpha, ibeta, s, c, &id, &iq);
		    
		    _open_loop_step(&vd, &vq, we);
			
			_inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
	    	
		    if (we >= OL_WE)
		    {
				valpha_cmd_prev = valpha;
				vbeta_cmd_prev = vbeta;
				
		        _SMO_Seed(&SMO, th, we);
		        init_pi_d(&d, vd);
		        init_pi_q(&q, vq);
		        init_pi_speed(&speed_foc);
		
		        system_state = SYSTEM_RUN_FOC;
		    }
		break;
		
		case SYSTEM_RUN_FOC:
			_clarke_ab(measurment_data.iu, measurment_data.iv, measurment_data.iw, &ialpha, &ibeta);
			
			_SMO_Update(&SMO, &pll, ialpha, ibeta, valpha_cmd_prev, vbeta_cmd_prev);
			
			if(foc_type == FOC_SENSORLESS)
			{
		        we = _SMO_GetOmega(&SMO);
				th = _SMO_GetTheta(&SMO);	
			}
			else 
			{
				we = _HALL_get_we(&hall_values);
		        th = _HALL_get_theta(&hall_values);
		        /*
		        if (foc_type_changed_flag)
		        {
					_SMO_Seed(&SMO, th, we);
					foc_type_changed_flag = false;
					foc_type =FOC_SENSORLESS;
				}
				*/
			}
			
			c = cosf(th);
			s = sinf(th);
		    _park_dq(ialpha, ibeta, s, c, &id, &iq);
		    
		    if (foc_controller_type == FOC_SPEED_CONTROLLED)
		    {
		        iq_ref = _pi_controller_step(&speed_foc, we_ref, we);
		    }
		    else
		    {
		        if (we < OL_WE)
		        {
		            foc_controller_type = FOC_SPEED_CONTROLLED;
		            We_ref = OL_WE;
		        }
		        if (we > OL_WE)
		        {
		            foc_controller_type = FOC_SPEED_CONTROLLED;
		            We_ref = MAX_WE;
		        }
		    }			
			
		    vd = _pi_controller_step(&d, 0.0f, id);
		    vq = _pi_controller_step(&q, iq_ref, iq);
		    
		    _inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
		    valpha_cmd_prev = valpha;
			vbeta_cmd_prev = vbeta;
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
		break;
		
		case SYSTEM_SHUTDOWN_FOC_CMD:
			_clarke_ab(measurment_data.iu, measurment_data.iv, measurment_data.iw, &ialpha, &ibeta);
			
			_SMO_Update(&SMO, &pll, ialpha, ibeta, valpha_cmd_prev, vbeta_cmd_prev);
			
			if(foc_type == FOC_SENSORLESS)
			{
		        we = _SMO_GetOmega(&SMO);
				th = _SMO_GetTheta(&SMO);	
			}
			else 
			{
				we = _HALL_get_we(&hall_values);
		        th     = _HALL_get_theta(&hall_values);
		        
		        /*
		        if (foc_type_changed_flag)
		        {
					_SMO_Seed(&SMO, th, we);
					foc_type_changed_flag = false;
					foc_type =FOC_SENSORLESS;
				}
				*/
			}
			
			c = cosf(th);
			s = sinf(th);
		    _park_dq(ialpha, ibeta, s, c, &id, &iq);

		    iq_ref = _pi_controller_step(&speed_foc, OL_WE, we);
			
			if(we <= 1.1f *OL_WE) system_state = SYSTEM_SHUTDOWN_FOC;
			
		    vd = _pi_controller_step(&d, 0.0f, id);
		    vq = _pi_controller_step(&q, iq_ref, iq);
		    
		    _inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
		    valpha_cmd_prev = valpha;
			vbeta_cmd_prev = vbeta;
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
		break;
		
		case SYSTEM_SHUTDOWN_FOC:
			if (we > 0.0f)
		    {
		        we -= dwe;
		        th = _wrap_pi(th + CALL_TIME * we);
		
		        c = cosf(th);
		        s = sinf(th);
		        _park_dq(ialpha, ibeta, s, c, &id, &iq);
		
		        _open_loop_step(&vd, &vq, we);
		    }
		    else if (we <= 0.0f)
		    {
		        vd = 0.0f;
		        vq = 0.0f;
		        we = 0.0f;
		        id = 0.0f;
		        iq = 0.0f;
		        low_sides_all_on();
		        system_state = SYSTEM_READY;
		    }
		    _inv_park_ab(vd, vq, s, c, &valpha, &vbeta);
			_inv_clarke_abc(valpha, vbeta, &va, &vb, &vc);
	    	_svpwm(va, vb, vc, 0.5f);
		break;
	}
	
	We = we;
	Iq = iq;
	Id = id;
	Vq = vq;
	Vd = vd;
	
	// Testing
	PrintVars.we_OBS = _SMO_GetOmega(&SMO);
	PrintVars.th_obs = _SMO_GetTheta(&SMO);
	PrintVars.Duty = duty;
	PrintVars.we = we;
	PrintVars.th_hall = th;
}


void init_pi_d(PI_t *d, float32_t vd)
{
	d->ki 			= 406.5; //406.5
	d->kp			= 0.0175; //0.0175
	d->out_max		= VDD/2.0;
	d->out_min		= -VDD/2.0;
	d->Ts			= CONTROLLER_INTERRUPT_TIME;
	d->prevE		= 0.0;
	d->prevU		= vd;
	d->useIntFlag	= true;
}

void init_pi_q(PI_t *q, float32_t vq)
{
	q->ki 			= 406.5; //406.5
	q->kp			= 0.0175; // 0.0175
	q->out_max		= VDD/2.0;
	q->out_min		= 0.001;
	q->Ts			= CONTROLLER_INTERRUPT_TIME;
	q->prevE		= 0.0;
	q->prevU		= vq;
	q->useIntFlag	= true;
}

void init_pi_speed(PI_t *s)
{
	s->ki 			= 60.7;//40.7
	s->kp			= 1.48;	
	s->out_max		= 70.0;
	s->out_min		= 0.001;
	s->Ts			= CONTROLLER_INTERRUPT_TIME;
	s->prevE		= 0.0;
	s->prevU		= 0.0;
	s->useIntFlag	= true;
}

void init_pi_smo(PI_t *s)
{
	s->ki 			= 8882.64;
	s->kp			= 94.0;	
	s->out_max		= 670.0;
	s->out_min		= 0.0;
	s->Ts			= CONTROLLER_INTERRUPT_TIME;
	s->prevE		= 0.0;
	s->prevU		= 0.0;
	s->useIntFlag	= true;
}

static void init_pi_block_speed(PI_t *s)
{
    s->ki = 0.2;
    s->kp = 0.002; //0.0015
    s->out_max = 0.99;
    s->out_min = 0.0f;
    s->Ts = CONTROLLER_INTERRUPT_TIME;
    s->prevE = 0.0f;
    s->prevU = 0.0f;
    s->useIntFlag = true;
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void speed_measurment_intr_handler(void)

* Interrupt handler used for pre alligenment (TODO: enable and disable for pwm interrupt has to be done)
*******************************************************************************/
void pwm_reload_intr_handler()
{
	uint32_t intrStatus = Cy_TCPWM_GetInterruptStatusMasked(PWM_Counter_U_HW, PWM_Counter_U_NUM);
	if (intrStatus & CY_TCPWM_INT_ON_TC)
    {
        if (system_state == SYSTEM_STARTUP_FOC_PREALIGN)
        {
            //_prealign_step_pwm();
        }
        // else: später SYSTEM_READY -> FOC Control Loop
    }
	Cy_TCPWM_ClearInterrupt(PWM_Counter_U_HW, PWM_Counter_U_NUM, intrStatus);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _prealign_start(void)

* Has to be called when system_state = SYSTEM_PRE_ALIGNMENT (TODO: Has to be called when system_state = SYSTEM_PRE_ALIGNMENT)
*******************************************************************************/
/*
static inline void _prealign_start(void)
{
	NVIC_EnableIRQ(pwm_reload_intr_config.intrSrc);
    memset(&preAlignment, 0, sizeof(preAlignment));

    preAlignment.st = INJ_NEXT;
    preAlignment.stage = 0;
	inj_theta_now = 0.0f;
	preAlignment.theta_e_rad_final_ready = false;
    preAlignment.inj_m = M_COARSE;
    _prepare_coarse(&preAlignment);
    
    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}
*/
/******************************************************************************/

/*******************************************************************************
* Function Name: static inline void _prealign_step_pwm(void)

* function to do pre alignment (TODO: function has to be checked and tested, is called in pwm_reload)
*******************************************************************************/
/*
static inline void _prealign_step_pwm(void)
{
    switch (preAlignment.st)
    {
        case INJ_IDLE:
            return;

        case INJ_NEXT:
        {
            if (preAlignment.idx >= preAlignment.theta_count)
            {
                preAlignment.st = INJ_DONE;
                break;
            }
			
			last_imag = 0.0f;
            float32_t th = preAlignment.theta_list[preAlignment.idx];
     		
            inj_theta_now = th;
            _apply_vector_rad(th, preAlignment.inj_m);

            // per cycle
            if (preAlignment.stage == 0) 
            {
                preAlignment.on_cycles  = INJ_ON_CYCLES_COARSE;
                preAlignment.off_cycles = INJ_OFF_CYCLES_COARSE;
            } 
            else if (preAlignment.stage == 1 || preAlignment.stage == 2) 
            {
                preAlignment.on_cycles  = INJ_ON_CYCLES_FINE;
                preAlignment.off_cycles = INJ_OFF_CYCLES_FINE;
            } 
            else 
            {
                preAlignment.on_cycles  = INJ_ON_CYCLES_POL;
                preAlignment.off_cycles = INJ_OFF_CYCLES_POL;
            }

            inj_collect_now = false;
            preAlignment.st = INJ_ON;
        } break;

        case INJ_ON:
        {
            if (preAlignment.on_cycles == 2) 
            {
                inj_collect_now = true;   // ADC-ISR nimmt jetzt last_imag
            }

            if (--preAlignment.on_cycles <= 0)
            {
                low_sides_all_on();       // OFF-Phase (Phasen clamp)
                inj_collect_now = false;
                preAlignment.st = INJ_OFF;
            }
        } break;

        case INJ_OFF:
        {
            if (--preAlignment.off_cycles <= 0)
            {
                preAlignment.peaks[preAlignment.idx] = last_imag;
                preAlignment.idx++;
                preAlignment.st = INJ_NEXT;
            }
        } break;

        case INJ_DONE:
        {
            int k = _argmax_f32(preAlignment.peaks, preAlignment.theta_count);
            float32_t theta0 = preAlignment.theta_list[k];

            if (preAlignment.stage == 0)
            {
                preAlignment.stage = 1;
                preAlignment.inj_m = M_FINE;
                _prepare_six_around(&preAlignment, theta0, _DEG2RAD_F(15.0f));
                preAlignment.st = INJ_NEXT;
            }
            else if (preAlignment.stage == 1)
            {
                preAlignment.stage = 2;
                preAlignment.inj_m = M_FINE;
                _prepare_six_around(&preAlignment, theta0, _DEG2RAD_F(7.5f));
                preAlignment.st = INJ_NEXT;
            }
            else if (preAlignment.stage == 2)
            {
                preAlignment.stage = 3;
                preAlignment.inj_m = M_POL;
                preAlignment.theta_est_rad = theta0;
                _prepare_polarity(&preAlignment, theta0);
                preAlignment.st = INJ_NEXT;
            }
            else
            {
                int k2 = _argmax_f32(preAlignment.peaks, 2);
                preAlignment.theta_polar_is_north = (k2 == 0);

                float32_t theta_final = preAlignment.theta_est_rad;
                if (k2 == 1) theta_final = _wrap_pi(theta_final + PI);

                preAlignment.theta_e_rad_final = theta_final;
				preAlignment.theta_e_rad_final_ready = true;
				NVIC_DisableIRQ(pwm_reload_intr_config.intrSrc);
                // Prealignment edning:
                system_state = SYSTEM_FOC_INIT;
            }
        } break;
    }
}
*/

static inline uint16_t pa_time_to_cycles(float32_t t_s, float32_t Ts_s)
{
    uint16_t n = (uint16_t)((t_s / Ts_s) + 0.5f);
    return (n < 1u) ? 1u : n;
}

static int pa_argmax(const float32_t *x, uint8_t n)
{
    int k = 0;
    float32_t max = x[0];

    for (uint8_t i = 1; i < n; i++)
    {
        if (x[i] > max)
        {
            max = x[i];
            k = i;
        }
    }

    return k;
}

void Prealign_Init(prealign_t *pa,
                   float32_t Ts_s,
                   float32_t tau_s,
                   float32_t m_coarse,
                   float32_t m_fine,
                   float32_t m_polarity)
{
    memset(pa, 0, sizeof(*pa));

    pa->Ts_s       = Ts_s;
    pa->tau_s      = tau_s;

    pa->m_coarse   = m_coarse;
    pa->m_fine     = m_fine;
    pa->m_polarity = m_polarity;

    pa->on_cycles    = pa_time_to_cycles(tau_s, Ts_s);
    pa->off_cycles   = pa_time_to_cycles(10.0f * tau_s, Ts_s);
    pa->blank_cycles = pa_time_to_cycles(0.20f * tau_s, Ts_s);

    if (pa->blank_cycles >= pa->on_cycles)
        pa->blank_cycles = 1u;

    pa->state = PA_IDLE;
}

static void Prealign_PrepareCoarse(prealign_t *pa)
{
    pa->theta_count = 12u;

    for (uint8_t i = 0; i < pa->theta_count; i++)
    {
        float32_t th = -PI + ((float32_t)i * (PI / 6.0f));   // 30°
        pa->theta_list[i] = _wrap_pi(th);
        pa->response[i] = 0.0f;
    }

    pa->idx = 0;
}

static void Prealign_PrepareAround(prealign_t *pa,
                                   float32_t center_rad,
                                   float32_t step_rad)
{
    pa->theta_count = 5u;

    pa->theta_list[0] = _wrap_pi(center_rad - 2.0f * step_rad);
    pa->theta_list[1] = _wrap_pi(center_rad - 1.0f * step_rad);
    pa->theta_list[2] = _wrap_pi(center_rad);
    pa->theta_list[3] = _wrap_pi(center_rad + 1.0f * step_rad);
    pa->theta_list[4] = _wrap_pi(center_rad + 2.0f * step_rad);

    for (uint8_t i = 0; i < pa->theta_count; i++)
        pa->response[i] = 0.0f;

    pa->idx = 0;
}

static void Prealign_PreparePolarity(prealign_t *pa, float32_t theta_rad)
{
    pa->theta_count = 2u;

    pa->theta_list[0] = _wrap_pi(theta_rad);
    pa->theta_list[1] = _wrap_pi(theta_rad + PI);

    pa->response[0] = 0.0f;
    pa->response[1] = 0.0f;

    pa->idx = 0;
}

void Prealign_Start(prealign_t *pa)
{
    pa->stage = 0u;
    pa->idx = 0u;
    pa->final_ready = false;
    pa->active = true;

    pa->inj_m_now = pa->m_coarse;
    pa->theta_best_rad = 0.0f;
    pa->theta_final_rad = 0.0f;

    Prealign_PrepareCoarse(pa);

    pa->state = PA_NEXT;

    NVIC_EnableIRQ(pwm_reload_intr_config.intrSrc);
    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
}

bool Prealign_IsReady(const prealign_t *pa)
{
    return pa->final_ready;
}

float32_t Prealign_GetThetaRad(const prealign_t *pa)
{
    return pa->theta_final_rad;
}

void Prealign_Step(prealign_t *pa, float32_t i_alpha, float32_t i_beta)
{
    if (!pa->active)
        return;

    switch (pa->state)
    {
        case PA_IDLE:
            break;

        case PA_NEXT:
        {
            if (pa->idx >= pa->theta_count)
            {
                pa->state = PA_STAGE_DONE;
                break;
            }

            pa->inj_theta_now = pa->theta_list[pa->idx];

            pa->cnt = 0u;
            pa->i_peak = 0.0f;
            pa->i_sum = 0.0f;
            pa->i_samples = 0u;

            _apply_vector_rad(pa->inj_theta_now, pa->inj_m_now);

            pa->state = PA_ON;
        } break;

        case PA_ON:
        {
            float32_t c = cosf(pa->inj_theta_now);
            float32_t s = sinf(pa->inj_theta_now);

            float32_t i_d_inj = (i_alpha * c) + (i_beta * s);

            if (pa->cnt >= pa->blank_cycles)
            {
                if (i_d_inj > pa->i_peak)
                    pa->i_peak = i_d_inj;

                pa->i_sum += i_d_inj;
                pa->i_samples++;
            }

            pa->cnt++;

            if (pa->cnt >= pa->on_cycles)
            {
                low_sides_all_on();

                if (pa->i_samples > 0u)
                {
                    /*
                     * Peak ist für Sättigungs-/Induktivitätsmessung meist robuster.
                     * Mittelwert kannst du alternativ verwenden:
                     * pa->response[pa->idx] = pa->i_sum / (float32_t)pa->i_samples;
                     */
                    pa->response[pa->idx] = pa->i_peak;
                }
                else
                {
                    pa->response[pa->idx] = 0.0f;
                }

                pa->cnt = 0u;
                pa->state = PA_OFF;
            }
        } break;

        case PA_OFF:
        {
            pa->cnt++;

            if (pa->cnt >= pa->off_cycles)
            {
                pa->idx++;
                pa->state = PA_NEXT;
            }
        } break;

        case PA_STAGE_DONE:
        {
            int k = pa_argmax(pa->response, pa->theta_count);
            float32_t theta = pa->theta_list[k];

            if (pa->stage == 0u)
            {
                pa->stage = 1u;
                pa->inj_m_now = pa->m_fine;
                Prealign_PrepareAround(pa, theta, PI / 12.0f);      // 15°
                pa->state = PA_NEXT;
            }
            else if (pa->stage == 1u)
            {
                pa->stage = 2u;
                pa->inj_m_now = pa->m_fine;
                Prealign_PrepareAround(pa, theta, PI / 24.0f);      // 7.5°
                pa->state = PA_NEXT;
            }
            else if (pa->stage == 2u)
            {
                pa->stage = 3u;
                pa->theta_best_rad = theta;
                pa->inj_m_now = pa->m_polarity;
                Prealign_PreparePolarity(pa, theta);
                pa->state = PA_NEXT;
            }
            else
            {
                int kp = pa_argmax(pa->response, 2u);

                if (kp == 0)
                    pa->theta_final_rad = _wrap_pi(pa->theta_best_rad);
                else
                    pa->theta_final_rad = _wrap_pi(pa->theta_best_rad + PI);

                pa->final_ready = true;
                pa->active = false;
                pa->state = PA_DONE;

                low_sides_all_on();

                system_state = SYSTEM_FOC_INIT;
            }
        } break;

        case PA_DONE:
            break;

        case PA_ERROR:
        default:
        {
            low_sides_all_on();
            pa->active = false;
        } break;
    }
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void pass_0_sar_0_fifo_0_buffer_0_callback()

* Interrupt when ADC finished
*******************************************************************************/
void pass_0_sar_0_fifo_0_buffer_0_callback()
{
	uint32_t intrStatus = Cy_HPPASS_FIFO_GetInterruptStatusMasked();
	
	Cy_GPIO_Inv(DEBUG_PORT, DEBUG_PIN);
	
	const uint8_t ADC_FIFO_IDX = 0U;
	static int16_t adc_data[32];
	static uint8_t adc_chan[32];
	
	static uint16_t low_prio_count = 0U;
	
	if (intrStatus & CY_HPPASS_INTR_FIFO_0_LEVEL)
    {
		
        /* reads all the voltage and current data */
        uint8_t count = Cy_HPPASS_FIFO_ReadAll(ADC_FIFO_IDX, adc_data, adc_chan);

		float32_t iu = -0.0189f * (float32_t)adc_data[0] + 38.352;
		float32_t iv = -0.0184f * (float32_t)adc_data[1] + 37.684;
		float32_t iw = -0.0172f * (float32_t)adc_data[2] + 35.205;
		float32_t offset = (iu + iv + iw) / 3.0;
		iu -= offset;iv -= offset; iw -= offset;
		adc_meas.iu = iu; adc_meas.iv = iv; adc_meas.iw = iw;
		Ia = iu, Ib = iv, Ic = iw;
		adc_meas.idc = -0.028 * (float32_t)adc_data[3] + 57.082;
		
		float32_t vu = 0.022 * (float32_t)adc_data[4] - 0.2378;
		float32_t vv = 0.0219 * (float32_t)adc_data[5] - 0.1068;
		float32_t vw = 0.0219 * (float32_t)adc_data[6] - 0.1021;
		offset = (vu + vv + vw) / 3.0;
		vu -= offset; vv -= offset; vw -= offset;
		Va = vu, Vb = vv, Vc = vw;
		adc_meas.vu = vu; adc_meas.vv = vv; adc_meas.vw = vw;
		adc_meas.vdc = 0.022 * (float32_t)adc_data[7] - 0.1133;
		
		if (low_prio_count >= 2500U)
		{
			low_prio_count = 0U;
			
			int16_t raw_value_Pot = Cy_HPPASS_SAR_Result_ChannelRead(8U);
			//PCB_Temp = (float32_t)raw_value_Pot * (-0.025974) + 79.818182;
	
			raw_value_Pot = Cy_HPPASS_SAR_Result_ChannelRead(9U);
			//BLDC_Temp = (float32_t)raw_value_Pot * 0.05087 + 8.03099;
			BLDC_Temp = 25.0;
			PCB_Temp = 26.7;
			raw_value_Pot = Cy_HPPASS_SAR_Result_ChannelRead(12U);
		    BETA = (float32_t)raw_value_Pot / 4095.0f * 40.0;
		    
		    raw_value_Pot = Cy_HPPASS_SAR_Result_ChannelRead(10U);
		    ALPHA = (float32_t)raw_value_Pot / 4095.0f * 3.0;
		}
		else low_prio_count++;

		I_Bus = adc_meas.idc;
		//V_Bus = adc_meas.vdc;
		V_Bus = 36.7;
		I_Bus = We * 3.0/628.0 + 0.4;
		controller();
		//ScopeCapture_PushSample(vu, vv, vw, iu, iv, iw);
		/*
        if (system_state == SYSTEM_STARTUP_FOC_PREALIGN && inj_collect_now)
        {
			float32_t ialpha, ibeta;
		    _clarke_ab(adc_meas.iu, adc_meas.iv, adc_meas.iw, &ialpha, &ibeta);
		
		    float32_t s = sinf(inj_theta_now);
		    float32_t c = cosf(inj_theta_now);
		
		    float32_t id = c*ialpha + s*ibeta;
		    last_imag = fabsf(id);
		
		    inj_collect_now = false;
		}
		*/
		
		if (system_state == SYSTEM_STARTUP_FOC_PREALIGN)
		{
			float32_t ialpha, ibeta;
			_clarke_ab(iu, iv, iw, &ialpha, &ibeta);
			Prealign_Step(&preAlignment, ialpha, ibeta);
		}
        Cy_HPPASS_FIFO_ClearInterrupt(CY_HPPASS_INTR_FIFO_0_LEVEL);
    }
    
	Cy_HPPASS_FIFO_ClearInterrupt(intrStatus);
}
/******************************************************************************/


/*******************************************************************************
* Function Name: void sevSw_on()
				 void sevSw_off()

* Enables/disables half bridge
*******************************************************************************/
void sevSw_on()
{
	uint32_t SevSw_PeriodVal = Cy_TCPWM_PWM_GetPeriod0(SevSw_Counter_HW, SevSw_Counter_NUM);
	Cy_TCPWM_PWM_SetCompare0Val(SevSw_Counter_HW, SevSw_Counter_NUM, SevSw_PeriodVal);
	
	Cy_TCPWM_TriggerStart_Single(SevSw_Counter_HW, SevSw_Counter_NUM);
}

void sevSw_off()
{
	Cy_TCPWM_PWM_SetCompare0Val(SevSw_Counter_HW, SevSw_Counter_NUM, 0);
	
	Cy_TCPWM_TriggerStart_Single(SevSw_Counter_HW, SevSw_Counter_NUM);
}
/******************************************************************************/

/*******************************************************************************
* Function Name: static void system_fsm_step()


*******************************************************************************/
static void system_fsm_step()
{
	switch (system_state) 
	{
		case SYSTEM_OFF:
		{
			if (system_req == ENABLE) system_state = SYSTEM_ENABLE;
		}break;
		
		case SYSTEM_INIT:
		{
			init();
			system_state = SYSTEM_OFF;
		}break;
		
		case SYSTEM_ENABLE:
		{
			enable();
			sevSw_on();
			high_sides_all_on();
			system_state = SYSTEM_READY;
			system_req = NO_REQ;
			
		}break;
		
		case SYSTEM_READY:
		{
			if (system_req == START_FOC) 
			{
			    foc_controller_type = (Torque_Controlled != 0U) ? FOC_IQ_CONTROLLED : FOC_SPEED_CONTROLLED;
			    foc_type = (Sensored != 0U) ? FOC_SENSORED : FOC_SENSORLESS;
			
			    NVIC_EnableIRQ(hall_isr12_config.intrSrc);
			    NVIC_EnableIRQ(hall_isr3_config.intrSrc);
			    _pwm_all_enable();
			    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
			    Cy_TCPWM_TriggerStart_Single(Controller_Counter_HW, Controller_Counter_NUM);
			    //_prealign_start();
			    Prealign_Init(&preAlignment,
				              CONTROLLER_INTERRUPT_TIME,     // Aufrufzeit
				              LS/RS,       // Motor-Wicklungszeitkonstante
				              0.002f,         // m coarse
				              0.003f,         // m fine
				              0.004f);        // m polarity
				Prealign_Start(&preAlignment);
			    NVIC_EnableIRQ(Controller_counter_intr_config.intrSrc);
			    system_state = SYSTEM_STARTUP_FOC_PREALIGN;
			    system_req = NO_REQ;
			}
			else if (system_req == START_BLOCK)
			{
			    Cy_TCPWM_TriggerStart_Single(Test_Counter_HW, Test_Counter_NUM);
			    //Cy_TCPWM_TriggerStart_Single(Controller_Counter_HW, Controller_Counter_NUM);
			    NVIC_EnableIRQ(hall_isr12_config.intrSrc);
			    NVIC_EnableIRQ(hall_isr3_config.intrSrc);
			    //NVIC_EnableIRQ(Controller_counter_intr_config.intrSrc);
			    system_state = SYSTEM_TURN_BLOCK;
			    system_req = NO_REQ;
			}
			
			else if (system_req == DISABLE) system_state = SYSTEM_DISABLE;
		}break;
		
		case SYSTEM_FOC_INIT:
		{}break;
		
		case SYSTEM_STARTUP_FOC_PREALIGN:
		{}break;
		
		case SYSTEM_STARTUP_FOC_OPENLOOP:
		{}break;
		
		case SYSTEM_RUN_FOC:
		{
			if (system_req == STOP_FOC)
			{
				system_state = SYSTEM_SHUTDOWN_FOC_CMD;
				system_req = NO_REQ;
			}
			else if(system_req == START_BLOCK)
			{
				system_state = SYSTEM_SHUTDOWN_FOC_CMD;
			}
			
			else if(system_req == SWITCH_CTRL_METHODE)
			{
				foc_switch_ctrl_methode();
			}
			
			else if(system_req == SWITCH_CONTROLLER_METHODE)
			{
				if (foc_controller_type == FOC_IQ_CONTROLLED) foc_controller_type = FOC_SPEED_CONTROLLED;
				else if (foc_controller_type == FOC_SPEED_CONTROLLED) foc_controller_type = FOC_IQ_CONTROLLED;				
			}
		}break;
		
		case SYSTEM_SHUTDOWN_FOC_CMD:
		{}break;
		
		case SYSTEM_SHUTDOWN_FOC:
		{}break;	
		
		case SYSTEM_TURN_BLOCK:
		{}break;
		
		case SYSTEM_STARTUP_BLOCK:
		{}break;
		
		case SYSTEM_RUN_BLOCK:
		{
			if (system_req == STOP_BLOCK)
			{
				system_state = SYSTEM_SHUTDOWN_BLOCK_CMD;
				system_req = NO_REQ;
			}
			else if(system_req == START_FOC)
			{
				system_state = SYSTEM_SHUTDOWN_BLOCK_CMD;
			}
		}break;
		
		case SYSTEM_SHUTDOWN_BLOCK_CMD:
		{}break;
		
		case SYSTEM_SHUTDOWN_BLOCK:
		{}break;
		
		case SYSTEM_DISABLE:
		{
		    _pwm_all_disable();
		    sevSw_off();
		    disable();
		    system_state = SYSTEM_OFF;
		    system_req = NO_REQ;
		}break;
		
		case SYSTEM_FAULT:
		{
			if (system_state == SYSTEM_RUN_FOC) system_state = SYSTEM_SHUTDOWN_FOC_CMD;
			else if (system_state == SYSTEM_RUN_BLOCK) system_state = SYSTEM_SHUTDOWN_BLOCK_CMD;
			else system_state = SYSTEM_DISABLE;
		}break;

	}
}
/******************************************************************************/

/*******************************************************************************
* Function Name: void enable()

* enables all parts.
* Has to be called at the beginning.
*******************************************************************************/
void enable()
{
	Cy_TCPWM_Counter_Enable(Test_Counter_HW, Test_Counter_NUM);
	Cy_TCPWM_Counter_Enable(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    NVIC_EnableIRQ(Speed_Measurment_intr_config.intrSrc);
    Cy_TCPWM_Counter_Enable(Safety_Counter_HW, Safety_Counter_NUM);
    NVIC_EnableIRQ(Safety_intr_config.intrSrc);
    Cy_TCPWM_Counter_Enable(Controller_Counter_HW, Controller_Counter_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Enable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
    Cy_TCPWM_PWM_Enable(SevSw_Counter_HW, SevSw_Counter_NUM);
    Cy_TCPWM_Counter_Enable(Message_Counter_HW, Message_Counter_NUM);
    NVIC_EnableIRQ(fifo_isr_cfg.intrSrc);
}

/******************************************************************************/

/*******************************************************************************
* Function Name: void enable()

* enables all parts.
* Has to be called at the beginning.
*******************************************************************************/
void disable()
{
	Cy_TCPWM_Counter_Disable(Test_Counter_HW, Test_Counter_NUM);
	Cy_TCPWM_Counter_Disable(Speed_Measurment_Counter_HW, Speed_Measurment_Counter_NUM);
    NVIC_DisableIRQ(Speed_Measurment_intr_config.intrSrc);
    Cy_TCPWM_Counter_Disable(Safety_Counter_HW, Safety_Counter_NUM);
    NVIC_DisableIRQ(Safety_intr_config.intrSrc);
    Cy_TCPWM_Counter_Disable(Controller_Counter_HW, Controller_Counter_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_U_HW, PWM_Counter_U_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_V_HW, PWM_Counter_V_NUM);
    Cy_TCPWM_PWM_Disable(PWM_Counter_W_HW, PWM_Counter_W_NUM);
    Cy_TCPWM_PWM_Disable(SevSw_Counter_HW, SevSw_Counter_NUM);
    Cy_TCPWM_Counter_Disable(Message_Counter_HW, Message_Counter_NUM);
    NVIC_DisableIRQ(hall_isr12_config.intrSrc);
    NVIC_DisableIRQ(hall_isr3_config.intrSrc);
    NVIC_DisableIRQ(fifo_isr_cfg.intrSrc);
}

/******************************************************************************/

static void panel_command_step(void)
{
    if (system_req != NO_REQ)
    {
        return;
    }

    foc_controller_type = (Torque_Controlled != 0U) ? FOC_IQ_CONTROLLED : FOC_SPEED_CONTROLLED;
    
    if (Torque_Controlled == 0U && foc_controller_type == FOC_IQ_CONTROLLED) foc_controller_type = FOC_SPEED_CONTROLLED;
    else if(Torque_Controlled == 1U && foc_controller_type == FOC_SPEED_CONTROLLED) foc_controller_type = FOC_IQ_CONTROLLED;
    
    if (Sensored == 1U && foc_type == FOC_SENSORLESS) foc_type = FOC_SENSORED;
    else if (Sensored == 0U && foc_type == FOC_SENSORED)
    {
		foc_type_changed_flag = true;
	}
    

    /* 1) Enable / Disable */
    if (Enable == 0U)
    {
        if (_is_foc_active(system_state))
        {
            system_req = STOP_FOC;
            return;
        }

        if (_is_block_active(system_state))
        {
            system_req = STOP_BLOCK;
            return;
        }

        if (system_state == SYSTEM_READY)
        {
            system_req = DISABLE;
            return;
        }

        return;
    }

    if ((Enable == 1U) && (system_state == SYSTEM_OFF))
    {
        system_req = ENABLE;
        return;
    }

    /* 2) Start nur aus READY */
    if (system_state == SYSTEM_READY)
    {
        if (Start == 1U)
        {
            if (FOC == 1U)
            {
                system_req = START_FOC;
            }
            else
            {
                system_req = START_BLOCK;
            }
        }
        return;
    }

    /* 3) Wenn Start zurückgenommen wird -> stoppen */
    if (Start == 0U)
    {
        if (_is_foc_active(system_state))
        {
            system_req = STOP_FOC;
            return;
        }

        if (_is_block_active(system_state))
        {
            system_req = STOP_BLOCK;
            return;
        }

        return;
    }
}

/*******************************************************************************
* Function Name: void init(void)

* that function initalizes all essential componants to run the system.
* Has to be called at the beginning.
*******************************************************************************/
void init()
{
    cy_rslt_t result;
	
    /* UART init ofr DEBUG_UART */
	result = Cy_SCB_UART_Init(DEBUG_UART_HW, &DEBUG_UART_config, &DEBUG_UART_context);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }
    Cy_SCB_UART_Enable(DEBUG_UART_HW);
    
    result = mtb_hal_uart_setup(&DEBUG_UART_hal_obj, &DEBUG_UART_hal_config, &DEBUG_UART_context, NULL);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }
    result = cy_retarget_io_init(&DEBUG_UART_hal_obj);
    if (result != CY_RSLT_SUCCESS) { CY_ASSERT(0); }

    /* HPPASS/SAR init for ADC, FIFO */
    if(CY_HPPASS_SUCCESS != Cy_HPPASS_Init(&pass_0_config)) { CY_ASSERT(0); }
    Cy_HPPASS_AC_Start(0U, 100U);

    /* Test Counter init, used to trigger PWM */
	if (result != Cy_TCPWM_Counter_Init(Test_Counter_HW, Test_Counter_NUM, &Test_Counter_config)) { CY_ASSERT(0); }

    /* Speed Counter init, used calculate speed in Blockkommuation, sensored FOC */
	if(result != Cy_TCPWM_Counter_Init(Speed_Measurment_Counter_HW,Speed_Measurment_Counter_NUM, &Speed_Measurment_Counter_config)) { CY_ASSERT(0); }
    Cy_SysInt_Init(&Speed_Measurment_intr_config, speed_measurment_intr_handler);
    
    /* Safety Counter turns off the machine if something goes wrong */
   	if(result != Cy_TCPWM_Counter_Init(Safety_Counter_HW,Safety_Counter_NUM, &Safety_Counter_config)) { CY_ASSERT(0); }
	Cy_SysInt_Init(&Safety_intr_config, safety_intr_handler);

    /* Controller Counter init, used for PI Controller */
	if(result != Cy_TCPWM_Counter_Init(Controller_Counter_HW,Controller_Counter_NUM, &Controller_Counter_config)) { CY_ASSERT(0); }
    Cy_SysInt_Init(&Controller_counter_intr_config, controller_counter_intr_handler);

    /* PWM U/V/W init */
	if (result != Cy_TCPWM_PWM_Init(PWM_Counter_U_HW, PWM_Counter_U_NUM, &PWM_Counter_U_config)) { CY_ASSERT(0); }
    // PWM Terminalcount Interrupt for rotor pre alligment
    Cy_SysInt_Init(&pwm_reload_intr_config, pwm_reload_intr_handler);
	if (result != Cy_TCPWM_PWM_Init(PWM_Counter_V_HW, PWM_Counter_V_NUM, &PWM_Counter_V_config)) { CY_ASSERT(0); }
	if (result != Cy_TCPWM_PWM_Init(PWM_Counter_W_HW, PWM_Counter_W_NUM, &PWM_Counter_W_config)) { CY_ASSERT(0); }
    
	if (result != Cy_TCPWM_PWM_Init(SevSw_Counter_HW, SevSw_Counter_NUM, &SevSw_Counter_config)) { CY_ASSERT(0); }
    
    /*for sending Messages to Motorpanel*/
    if(result != Cy_TCPWM_Counter_Init(Message_Counter_HW,Message_Counter_NUM, &Message_Counter_config)) { CY_ASSERT(0); }

    /* Halls & Button init*/
    Cy_GPIO_Pin_Init(HALL1_PORT, HALL1_PIN, &HALL1_config);
    Cy_GPIO_Pin_Init(HALL2_PORT, HALL2_PIN, &HALL2_config);
    Cy_GPIO_Pin_Init(HALL3_PORT, HALL3_PIN, &HALL3_config);
    Cy_SysInt_Init(&hall_isr12_config, hall_interrupt_handler);
    Cy_SysInt_Init(&hall_isr3_config, hall_interrupt_handler);
    
    /* Fan PWM Pin*/
    Cy_GPIO_Pin_Init(FAN_PWM_PORT, FAN_PWM_PIN, &FAN_PWM_config);
    
    /* Error Pin*/
    Cy_GPIO_Pin_Init(ERROR_PORT, ERROR_PIN, &ERROR_config);
    Cy_GPIO_Pin_Init(DEBUG_PORT, DEBUG_PIN, &DEBUG_config);
    
    Cy_GPIO_Pin_Init(SW1_PORT, SW1_NUM, &SW1_config);
    Cy_GPIO_Pin_Init(SW2_PORT, SW2_NUM, &SW2_config);
    
    ScopeCapture_Init();

    /* ADC FIFO ISR */
    Cy_HPPASS_FIFO_SetInterruptMask(CY_HPPASS_INTR_FIFO_0_LEVEL);
    Cy_SysInt_Init(&fifo_isr_cfg, pass_0_sar_0_fifo_0_buffer_0_callback);
}
/*******************************************************************************/

int main(void)
{
    cy_rslt_t result;

    /* Initialize the device and board peripherals */
    result = cybsp_init();
    /* Board init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Enable global interrupts */
    __enable_irq();
	
	uint8_t sw1_prev = 1u;
	uint8_t sw2_prev = 1u;
	
    for (;;)
    {
	    panel_command_step();
		system_fsm_step();
		//ScopeCapture_Task();
		
		uint8_t sw1 = (uint8_t)Cy_GPIO_Read(SW1_PORT, SW1_NUM);
        uint8_t sw2 = (uint8_t)Cy_GPIO_Read(SW2_PORT, SW2_NUM);

        bool sw1_press = (sw1_prev == 1u) && (sw1 == 0u);
        bool sw2_press = (sw2_prev == 1u) && (sw2 == 0u);
		
        sw1_prev = sw1;
        sw2_prev = sw2;
        
        if (sw1_press)
        {
			if (Start == 0U)Start = 1U;
			else Start = 1U;
		}
		
		if (sw2_press)
		{
		}
		
    }
}

	    /*
	    uint8_t sw1_prev = 1u;
	    uint8_t sw2_prev = 1u;
	    static uint8_t count = 0U;
	    //for(;;)
	    
	    uint8_t sw1 = (uint8_t)Cy_GPIO_Read(SW1_PORT, SW1_NUM);
        uint8_t sw2 = (uint8_t)Cy_GPIO_Read(SW2_PORT, SW2_NUM);

        bool sw1_press = (sw1_prev == 1u) && (sw1 == 0u);
        bool sw2_press = (sw2_prev == 1u) && (sw2 == 0u);

        sw1_prev = sw1;
        sw2_prev = sw2;
        
        if (sw1_press)
        {
			count++;
			if(count > 3U) count = 0U;
		}
		
		if (sw2_press) count = 0U;
	    
	    PCB_Temp = 40.0;
		BLDC_Temp = 60.0;
	    
	    char print_Array[33];
    	float32_t data_Array[8] = {(float32_t)Enable, (float32_t)Start, We_ref, Iq_ref, (float32_t)Direction_CW, (float32_t)FOC, (float32_t)Torque_Controlled, (float32_t)Sensored};
    	print_Array[0] = 0xAA;
    	memcpy(&print_Array[1], data_Array, sizeof(data_Array));
    	for (int i = 0; i < (int)sizeof(print_Array); i++) 
    	{ 
			printf("%c", print_Array[i]); 
		}
		*/

/* [] END OF FILE */
