/**
  ******************************************************************************
  * @file    Src/app_single_wheel.c
  * @brief   A-02 minimum safe single-wheel firmware: the smallest code set that
  *          first makes one wheel spin safely and under control
  *
  *  Safety behaviour (task-5 hard requirements, all mandatory):
  *    1) Disabled by default at boot: STBY=0, PWM=0, IN1=IN2=0 (high-Z coast, wheel
  *       does not turn)
  *    2) Output limiting: duty cap OMNINAV_APP_DUTY_MAX (default 50%), key step 5%
  *    3) Timeout stop: in RUNNING, if no valid command arrives within
  *       OMNINAV_CMD_TIMEOUT_MS (default 200 ms) -> revoke output immediately, return
  *       to DISABLED, and print the measured "last valid command -> revoke" delta (so
  *       A-05 can pin the threshold down)
  *    4) Single-wheel debug entry: single-character commands on USART1 (PC debug
  *       port) to select wheel / direction / duty / stop
  *       No new frozen protocol frame is added; the frozen USART2 protocol port
  *       (PA2/PA3) is not touched at all
  *    5) 20 ms control period skeleton app_tick_20ms(), aligned with the 20 ms speed
  *       loop of plan A-3
  *
  *  Relationship to bench.c stage C: bench.c is the accepted baseline (USART2
  *  11/11); this file is an independent implementation and changes not one line of
  *  bench.c / usart2_bench.c / core_selftest.c. The motor init sequence matches
  *  bench.c stage C (that sequence is proven on real hardware) and is expanded to
  *  4 PWM channels + 8 direction pins. v0.2 added the all-four-wheel target; v0.3
  *  bakes in the mirror-mount direction calibration and adds straight/spin modes,
  *  so 'f' now means "the car drives nose-first" without any manual inverting.
  *  v0.4/v0.5 added the RAW calibration toggle and the same-type pair target, which
  *  is how each channel's true polarity was measured. v0.6 bakes in the measured
  *  per-channel polarity; v0.7 replaces the textbook mecanum matrix with the measured
  *  one (this chassis has yaw on the diagonal rows, translation on the left/right
  *  rows) and adds 'j'/'n' strafing. v0.8 adds the four quadrature encoders
  *  (TIM2/TIM3/TIM4/TIM8, 20 ms poll of CNT, 16-bit wrap folded) and 'i'/'o'/'y'.
  *
  *  Minimum stop path (must hold before the first non-zero output):
  *      DISABLED (STBY=0) is the power-up default; timeout / 's' / any fault returns
  *      to DISABLED, and an explicit 'g' is required to re-enable (latched
  *      semantics, prevents "chatter re-enables it").
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "app_single_wheel.h"

#include <stdint.h>

/* firmware_core is compiled into this application (MDK-ARM group "firmware_core"),
 * so the MCU runs exactly the kinematics and odometry code the Raspberry Pi will
 * run through libomninav_core.so: one implementation, two builds. */
#include "mecanum.h"   /* forward kinematics: four wheel speeds -> body twist */
#include "odom.h"      /* arc integration: per-wheel distance -> pose */
#include "protocol.h"  /* frozen line protocol: V frames in, E frames out */

/* Private defines -----------------------------------------------------------*/
#ifndef OMNINAV_CMD_TIMEOUT_MS
#define OMNINAV_CMD_TIMEOUT_MS 200u     /* task-5 interim default 200; A-05 may tune 150-250 after measuring */
#endif
#ifndef OMNINAV_APP_DUTY_MAX
#define OMNINAV_APP_DUTY_MAX 50u        /* output limit: 50% by default (macro adjustable, A-02 starts conservative) */
#endif

#define APP_VERSION          "v0.30"  /* v0.30: channel labels/positions consistent everywhere (no behaviour change) */
#define APP_PROTO_WHEEL_MAX_MM_S 320L   /* clamp of one wheel target from a V frame (50% duty ~300 mm/s) */
#define APP_DUTY_STEP        5u         /* key duty step 5% */
#define APP_CTRL_PERIOD_MS   20u        /* 20 ms scheduling skeleton */
#define APP_STATUS_MS        500u       /* periodic status print */
#define APP_PWM_ARR          3599u      /* 72MHz/(0+1)/(3599+1) = 20.000 kHz, same as bench.c */
#define APP_DIR_SETTLE_MS    5u         /* direction dead-time: output only after 5 ms of PWM=0 */

/* Encoder readout (A-02 v0.8; regrouped in v0.9, moved off PB4/PB6/PB7 in v0.16
 * because those header holes never carried a pulse on the bench). Six of the eight
 * pins now sit on the LEFT 2xN header (PC6|PC7, PD11|PD12, PD13|PD14) and two on the
 * right header (AD/DA area: PA0/PA1, PA6/PA7). Timer choice per drive channel:
 *   ch1 front-left  PA6/PA7 = TIM3_CH1/CH2 (no remap)   ch2 front-right PC6/PC7 = TIM8_CH1/CH2 (no remap)
 *   ch3 rear-right  PA0/PA1 = TIM2_CH1/CH2 (no remap)   ch4 rear-left   PD12/PD13 = TIM4_CH1/CH2 (remap)
 * The counter is 16-bit, so it is polled every 20 ms and the signed delta is folded
 * into a 32-bit accumulator; no interrupt is used and no encoder flag is touched. */
#define APP_ENC_POLL_MS      20u        /* 20 ms poll, same cadence as the speed loop of plan A-3 */
#define APP_ENC_PRINT_MS     500u       /* periodic counter print */
#define APP_ENC_IC_FILTER    4u         /* input filter (N=4 samples at f_DTS/2): suppresses brush noise */

/* Odometry (A-02 v0.24). The pose is computed by firmware_core, the same code the
 * Pi links as a shared library, so bench numbers and the eventual /odom agree.
 * 2640 counts per wheel revolution is the encoder-line constant; 10505 counts/m
 * was measured on the floor, and the two agree to 0.2% (2640 / (pi * 80.37 mm)).
 * The two geometry numbers are CAD values and must be replaced after a tape-measure
 * calibration of the real chassis. */
#define APP_ODOM_COUNTS_PER_M  10505L   /* measured: one metre -> 10505 counts */
#define APP_ODOM_HALF_BASE_MM  100L     /* half the front/rear axle spacing (CAD 200 mm) */
#define APP_ODOM_HALF_TRACK_MM 105L     /* half the left/right wheel spacing (CAD 210 mm) */

/* Direction pins and PWM pins (06 section 5.1.1 TFT_LCD silkscreen table; always trust the silkscreen, never count holes) */
#define APP_DIR_PINS_E      ((uint16_t)(GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_10 | GPIO_PIN_12))
#define APP_DIR_PINS_D      ((uint16_t)(GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9))
#define APP_PWM_PINS_E      ((uint16_t)(GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14))
#define APP_STBY_PIN        GPIO_PIN_15

/* Private types -------------------------------------------------------------*/
typedef struct
{
  GPIO_TypeDef *port;    /* port the direction pins live on */
  uint16_t      in1;     /* AIN1 / BIN1 */
  uint16_t      in2;     /* AIN2 / BIN2 */
  uint32_t      ch;      /* TIM1 channel */
  const char   *name;    /* wheel name, see 22 section 0.1-A */
} app_wheel_t;

typedef enum
{
  APP_ST_DISABLED = 0,   /* STBY=0 / PWM=0 / IN=0: high-Z coast, power-up default */
  APP_ST_ARMED    = 1,   /* STBY=1 / PWM=0: short brake, waiting for heartbeat */
  APP_ST_RUNNING  = 2    /* STBY=1 / PWM=duty: supervised by heartbeat, revoked on timeout */
} app_state_t;

/* Chassis motion mode: what the four wheels are asked to do together */
typedef enum
{
  APP_MODE_STRAIGHT     = 0, /* all four wheels drive the car nose-first (or tail-first with 'r') */
  APP_MODE_SPIN_CCW     = 1, /* in-place turn to the left  (counter-clockwise seen from above) */
  APP_MODE_SPIN_CW      = 2, /* in-place turn to the right (clockwise seen from above) */
  APP_MODE_STRAFE_LEFT  = 3, /* slide sideways toward the car's left  (+y) */
  APP_MODE_STRAFE_RIGHT = 4  /* slide sideways toward the car's right (-y) */
} app_mode_t;

/* Private variables ---------------------------------------------------------*/
/*
 * Drive-channel order.  The four motor channels are numbered by ROTATION GROUP on
 * the delivery sheet, NOT by position:
 *   ch0 "LS_F"  ch1 "RS_F"  ch2 "LS_R"  ch3 "RS_R"
 * A mecanum X chassis puts one rotation group on a DIAGONAL, so on the real chassis
 * (checked one channel at a time on 2026-12-05, re-checked 2026-12-06) the channels
 * really drive the corners
 *   ch0 = FRONT-LEFT   ch1 = FRONT-RIGHT   ch2 = REAR-RIGHT   ch3 = REAR-LEFT.
 * Nose = the lidar/camera-bracket end, left = +y (22_circuit_connection_plan.md 0.1-A,
 * encoder delivery sheet section 1).
 *
 *   ch  position     PWM        AIN1/BIN1  AIN2/BIN2  TB6612
 *   0   front-left   PE9  (D6)  PE7  (D4)  PE8  (D5)  #1 A
 *   1   front-right  PE11 (D8)  PE10 (D7)  PE12 (D9)  #1 B
 *   2   rear-right   PE13 (D10) PD0  (D2)  PD1  (D3)  #2 A
 *   3   rear-left    PE14 (D11) PD8  (D13) PD9  (D14) #2 B
 *
 * firmware_core, the E frame and every ROS2 topic order the wheels GEOMETRICALLY
 * (FL, FR, RL, RR) = mecanum.h [0,1,2,3]; the two rear channels therefore cross that
 * order, which is what k_core_of_chan[] below is for.  Text output ('p'/'q'/'i') and
 * the bench tools keep the channel order, i.e. exactly what the board prints.
 */
static const app_wheel_t k_wheel[4] =
{
  { GPIOE, GPIO_PIN_7,  GPIO_PIN_8,  TIM_CHANNEL_1, "LS_F" }, /* ch0 = front-left  */
  { GPIOE, GPIO_PIN_10, GPIO_PIN_12, TIM_CHANNEL_2, "RS_F" }, /* ch1 = front-right */
  { GPIOD, GPIO_PIN_0,  GPIO_PIN_1,  TIM_CHANNEL_3, "LS_R" }, /* ch2 = rear-right  */
  { GPIOD, GPIO_PIN_8,  GPIO_PIN_9,  TIM_CHANNEL_4, "RS_R" }  /* ch3 = rear-left   */
};

/*
 * Direction calibration, one channel at a time with the chassis lifted, RAW mode
 * ("IN1 high, IN2 low"), 2026-12-05. Chassis nose = the lidar/camera-bracket end:
 *   ch0 front-left  -> rolls BACKWARD (toward the battery end) => needs flip
 *   ch1 front-right -> rolls FORWARD  (toward the lidar end)   => as wired
 *   ch2 rear-right  -> rolls FORWARD                           => as wired
 *   ch3 rear-left   -> rolls BACKWARD                          => needs flip
 * So "IN1 high" is not one physical direction across the four motors: the two
 * RIGHT wheels roll forward on IN1 high, the two LEFT wheels roll backward, hence
 * k_calib_inv flips exactly the two left-hand wheels (front-left and rear-left, one
 * wheel of each rotation group). The steering sign is purely a wiring/polarity
 * fact - per 22_circuit_connection_plan.md and the encoder delivery sheet, a
 * brushed DC motor only reverses (never burns) when its leads are swapped, and the
 * fix belongs in firmware, not in the loom.
 * 1 = flip this wheel when driving it in the "vehicle forward" sense.
 */
static const uint8_t k_calib_inv[4] = { 1u, 0u, 0u, 1u };

static TIM_HandleTypeDef htim1_app;

static app_state_t g_state;              /* current safety state */
static uint8_t     g_wheel;              /* 0..3 = ch0 FL, ch1 FR, ch2 RR, ch3 RL */
static uint8_t     g_fwd;                /* 1 = FWD, 0 = REV */
static uint8_t     g_duty;               /* 0..OMNINAV_APP_DUTY_MAX (%) */
static uint32_t    g_last_cmd_tick;      /* HAL tick of the last valid command */
static char        g_last_cmd;           /* last valid command character */
static uint32_t    g_dir_block_until;    /* direction dead-time: no output before this tick */
static uint32_t    g_last_revoke_ms;     /* measured latency of the last revoke: last valid cmd -> revoke */
static uint8_t     g_all;                /* 1 = target is all four wheels, 0 = only g_wheel */
static uint8_t     g_pair;               /* 0 = none, 1 = pair A (wheels 1+3), 2 = pair B (wheels 2+4) */
static uint8_t     g_inv[4];             /* per-wheel direction invert: 1 = swap that wheel's FWD/REV */
static uint8_t     g_raw;                /* 1 = bypass k_calib_inv, drive the raw IN1=high polarity */
static app_mode_t  g_mode;                /* chassis motion mode, see app_mode_t */
static TIM_HandleTypeDef htim_enc[4];     /* 0..3 = the same four channels, encoder timers */
static uint16_t    g_enc_last[4];         /* last raw 16-bit CNT sample */
static int32_t     g_enc_count[4];        /* signed counts accumulated since the last 'y' */
static uint8_t     g_enc_print;           /* 1 = print all four counters every APP_ENC_PRINT_MS */
static uint32_t    g_enc_poll_tick;       /* last 20 ms encoder poll */

/* Per-wheel encoder sign. The FRONT-LEFT (ch0) and REAR-LEFT (ch3) motors sit on
 * mirror-mounted gearboxes, so a forward command makes their A/B phase lead the
 * other way and the counter runs NEGATIVE (measured on the bench 2026-12-06:
 * ALL-4 FWD gave -2121/+2316/+2407/-2398 in channel order, i.e. negative on ch0 and
 * ch3). Multiplying by this table makes every forward motion increase all four
 * counts, which is what the odometry and the PIDs assume. */
static const int8_t k_enc_sign[4] = { -1, 1, 1, -1 };
static uint32_t    g_enc_print_tick;      /* last periodic counter print */

/* ---- odometry state (A-02 v0.24) ---- */
static mecanum_geom_t  g_odom_geom;        /* half spacings + polarity, set in app_init() */
static odom_pose_t     g_odom_pose;        /* x_mm, y_mm, theta_mrad (wrapped to +-3142) */
static odom_total_t    g_odom_total;       /* unwrapped accumulators, for debugging */
static int32_t         g_odom_cnt[4];      /* cumulative counts per wheel since the last 'z' */
static int32_t         g_odom_mm[4];       /* cumulative distance per wheel, mm (odom_update input) */
static int32_t         g_odom_mm_prev[4];  /* the same array as of the previous poll */
static mecanum_twist_t g_odom_step;        /* last 20 ms body-frame step (mm, mrad) */
static uint8_t         g_odom_ready;       /* 1 once app_odom_init() has run */

/* ---- closed-loop speed control (A-02 v0.20), implementation further down ---- */
#define APP_CL_Q8                 256   /* fixed point: 1.0 == 256 */
#define APP_CL_KP_Q8              128   /* 0.5  duty-% per count of error */
#define APP_CL_KI_Q8              20    /* 0.078 duty-% per count*20 ms of integral */
#define APP_CL_KD_Q8              0     /* derivative not used yet */
/* Feed-forward from the plant curve measured on the bench 2026-12-06 (open loop,
 * straight mode, 10..45% duty, 165 samples):  speed[mm/s] = 6.26 * duty[%] - 13.2.
 * Inverted: duty = (v + 13.2) / 6.26, i.e. a slope of 0.16 duty-% per mm/s plus a
 * 2.1 duty-% dead-band bias. */
#define APP_CL_FF_Q8_PER_MM_S     41    /* 0.16 duty-% per mm/s, Q8 */
#define APP_CL_FF_Q8_BIAS         540   /* 2.1 duty-% of break-away bias, Q8 */
#define APP_CL_TARGET_Q8_PER_MM_S 54    /* (10505/50)*256 = 53.8 counts/20 ms per mm/s */
static int32_t     g_enc_delta[4];        /* signed counts of the last 20 ms window */
static int32_t     g_cl_integ[4];         /* PI integral, in Q8 counts*20 ms */
static int8_t      g_cl_sign[4];          /* per-wheel direction the PI loop drives (protocol mode uses the target sign) */
static int32_t     g_cl_duty[4];          /* PI output in duty-% (signed) */
static uint8_t     g_cl;                  /* 1 = the PI loop owns the output */
static int32_t     g_speed_mm_s;          /* closed-loop speed target, mm/s */
static uint8_t     g_speed_entry;         /* 1 = collecting the digits after 'v' */
static uint16_t    g_speed_accum;         /* digits collected so far */

/* Frozen line protocol (v0.26): the parser runs on every received byte; V frames own
 * the output, E frames are the 50 Hz telemetry the ROS2 bridge consumes. */
static proto_parser_t   g_proto;
static proto_msg_t      g_proto_msg;
static uint8_t          g_proto_drive;      /* 1 = V frames own the wheel targets */
static uint8_t          g_proto_telem;      /* 1 = send E frames at 50 Hz */
static uint8_t          g_skip_cli;         /* 1 = this line is a protocol frame, keep it away from the CLI */
static uint8_t          g_proto_seen;       /* 1 = at least one protocol frame has arrived */

/* While the bridge talks to us a loose byte (line noise, a truncated frame) must not
 * reach the CLI: 'd' would toggle RAW mode and invert the two mirrored wheels. */
#define APP_PROTO_CLI_LOCKOUT_MS 2000u
static uint32_t         g_proto_last_v;     /* tick of the last V frame (diagnostics) */
static mecanum_geom_t   g_proto_geom;
static mecanum_wheels_t g_proto_wheels;
static mecanum_twist_t  g_proto_twist;
static int32_t          g_vel_mm_s[4];      /* signed per-wheel target from the last V frame */

/* Interrupt-fed receive ring (v0.27): the E-frame print blocks for a few ms and the
 * single-byte USART register cannot wait that long at 50 Hz telemetry. */
#define APP_RX_RING 256u
static volatile uint8_t  g_rx_buf[APP_RX_RING];
static volatile uint16_t g_rx_head;        /* written by the ISR */
static volatile uint16_t g_rx_tail;        /* written by the main loop */
static volatile uint32_t g_rx_errors;      /* overrun/error count, diagnostics only */
#define APP_SCAN_PORTS   7u             /* GPIOA..GPIOG are scanned by 'w' */
static uint8_t     g_enc_scan;            /* 1 = raw pin scan of GPIOA/B/C is on */
static uint16_t    g_scan_prev[APP_SCAN_PORTS];      /* last sampled IDR per port */
static uint32_t    g_scan_cnt[APP_SCAN_PORTS][16];   /* level changes per pin since 'w' */
static uint32_t    g_scan_shown[APP_SCAN_PORTS][16]; /* count already reported on the serial line */
static uint32_t    g_enc_scan_tick;       /* last 20 ms scan sample */
static uint32_t    g_scan_print_tick;     /* last periodic scan summary line */

/* External symbols: provided by main.c */
extern UART_HandleTypeDef huart1;
extern void uart_printf(const char *fmt, ...);

/* Private function prototypes ------------------------------------------------*/
static void app_init(void);
static void app_encoder_init(void);
static void app_encoder_poll(uint32_t now);
static void app_encoder_print(void);
static void app_encoder_zero(void);
static void app_odom_init(void);
static void app_odom_zero(void);
static void app_odom_print(void);
static int32_t app_odom_counts_to_mm(int32_t counts);
static void app_cl_reset(void);
static void app_cl_step(void);
static void app_cl_apply(void);
static void app_uart_rx_init(void);
static void app_proto_init(void);
static uint8_t app_proto_feed(uint8_t byte, uint32_t now);
static uint8_t app_proto_cli_locked(uint32_t now);
static void app_proto_handle(const proto_msg_t *msg, uint32_t now);
static void app_proto_send_telem(void);
static GPIO_TypeDef *app_scan_port(uint8_t i);
static char app_scan_port_letter(uint8_t i);
static void app_enc_scan_reset(uint32_t now);
static void app_enc_scan(uint32_t now);
static void app_enc_scan_print(void);
static void app_enc_scan_summary(void);
static void app_print_banner(void);
static void app_print_help(void);
static void app_print_status(void);
static const char *app_state_name(void);
static const char *app_target_name(void);
static const char *app_mode_name(void);
static int8_t app_wheel_effect(uint8_t i);
static void app_drive_wheel(uint8_t i);
static void app_drive_wheel_dir(uint8_t i, int8_t dir);
static void app_pwm_all(uint32_t ccr);
static void app_dir_all_off(void);
static void app_output_disabled(void);
static void app_output_armed(void);
static void app_output_running(void);
static int  app_getc(char *c);
static void app_revoke_timeout(uint32_t now);
/* v0.14: dump the live level of every motor pin. That separates "the MCU is
 * not driving" from "the TB6612 module is not switching" without a meter:
 * at duty 100% the PWM pin reads 1, at 0% it reads 0. */
static void app_print_levels(void)
{
  static const uint32_t ch[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
  uint32_t saved[4];
  uint8_t  lvl[13];
  uint8_t  i;
  volatile uint32_t d;

  /* v0.15: force every channel to 100% duty for a moment. A working PWM output
   * then sits at a constant high level, which the pin read-back can see. The
   * old dump sampled a 50% waveform and always caught it low. */
  for (i = 0u; i < 4u; i++)
  {
    saved[i] = __HAL_TIM_GET_COMPARE(&htim1_app, ch[i]);
    __HAL_TIM_SET_COMPARE(&htim1_app, ch[i], APP_PWM_ARR + 1u);
  }
  for (d = 0u; d < 2000u; d++)
  {
  }
  lvl[0] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_7);
  lvl[1] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_8);
  lvl[2] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_9);
  lvl[3] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_10);
  lvl[4] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_11);
  lvl[5] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_12);
  lvl[6] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13);
  lvl[7] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_14);
  lvl[8] = (uint8_t)HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15);
  lvl[9] = (uint8_t)HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_0);
  lvl[10] = (uint8_t)HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1);
  lvl[11] = (uint8_t)HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_8);
  lvl[12] = (uint8_t)HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_9);
  for (i = 0u; i < 4u; i++)
  {
    __HAL_TIM_SET_COMPARE(&htim1_app, ch[i], saved[i]);
  }

  uart_printf("[A02] lvl PE7=%u PE8=%u PE9=%u PE10=%u PE11=%u PE12=%u PE13=%u PE14=%u PE15=%u\r\n",
              (unsigned)lvl[0], (unsigned)lvl[1], (unsigned)lvl[2], (unsigned)lvl[3],
              (unsigned)lvl[4], (unsigned)lvl[5], (unsigned)lvl[6], (unsigned)lvl[7],
              (unsigned)lvl[8]);
  uart_printf("[A02] lvl PD0=%u PD1=%u PD8=%u PD9=%u\r\n",
              (unsigned)lvl[9], (unsigned)lvl[10], (unsigned)lvl[11], (unsigned)lvl[12]);
  uart_printf("[A02] ccr ch1=%lu ch2=%lu ch3=%lu ch4=%lu arr=%lu stby=%s\r\n",
              (unsigned long)saved[0], (unsigned long)saved[1],
              (unsigned long)saved[2], (unsigned long)saved[3],
              (unsigned long)(APP_PWM_ARR + 1u),
              (g_state == APP_ST_DISABLED) ? "0" : "1");
}

static void app_handle_cmd(char c);
static void app_tick_20ms(uint32_t now);

/* ==========================================================================
 *  Print layer (everything goes through main.c's uart_printf; no stdio, no %f)
 * ========================================================================== */

static const char *app_state_name(void)
{
  if (g_state == APP_ST_DISABLED)
  {
    return "DISABLED";
  }
  if (g_state == APP_ST_ARMED)
  {
    return "ARMED";
  }
  return "RUNNING";
}

/* Name of the wheel set currently targeted: one wheel, a diagonal pair, or all four together */
static const char *app_target_name(void)
{
  if (g_pair == 1u)
  {
    return "PAIR-A";
  }
  if (g_pair == 2u)
  {
    return "PAIR-B";
  }
  return (g_all != 0u) ? "ALL-4" : k_wheel[g_wheel].name;
}

/* Name of the chassis motion mode, as shown in the status lines */
static const char *app_mode_name(void)
{
  if (g_mode == APP_MODE_SPIN_CCW)
  {
    return "SPIN-CCW";
  }
  if (g_mode == APP_MODE_SPIN_CW)
  {
    return "SPIN-CW";
  }
  if (g_mode == APP_MODE_STRAFE_LEFT)
  {
    return "STRAFE-L";
  }
  if (g_mode == APP_MODE_STRAFE_RIGHT)
  {
    return "STRAFE-R";
  }
  return (g_fwd != 0u) ? "FWD" : "REV";
}

static void app_print_help(void)
{
  uart_printf("[A02] keys (single char, no Enter):\r\n");
  uart_printf("[A02]   a = target ALL FOUR wheels together  1..4 = target one wheel\r\n");
  uart_printf("[A02]   e = target wheels 1+3 together   t = target wheels 2+4 together\r\n");
  uart_printf("[A02]          (per-wheel polarity check: drive a same-type pair as a unit)\r\n");
  uart_printf("[A02]   f / r = straight: car nose-first / tail-first (mounting already\r\n");
  uart_printf("[A02]           calibrated in code)   l / c = spin in place left / right\r\n");
  uart_printf("[A02]   j / n = slide sideways left / right (measured wheel-mix tables)\r\n");
  uart_printf("[A02]   z = zero odometry (pose + counters)   q = print odometry x/y/theta\r\n");
  uart_printf("[A02]   5..8 = emergency invert of wheel 1..4 (only if that one wheel is\r\n");
  uart_printf("[A02]          wired backwards; normal straight/spin driving needs none)\r\n");
  uart_printf("[A02]   d = toggle calibration RAW/ON ('RAW' = 'f' is really IN1 high,\r\n");
  uart_printf("[A02]          used to read each wheel's true polarity one by one)\r\n");
  uart_printf("[A02]   + / - = duty step 5%%   range 0..%lu%%\r\n",
              (unsigned long)OMNINAV_APP_DUTY_MAX);
  uart_printf("[A02]   g = arm (STBY=1, PWM=0 brake)   k = heartbeat\r\n");
  uart_printf("[A02]   b = brake (STBY=1, PWM=0)   s = stop -> DISABLED (STBY=0)\r\n");
  uart_printf("[A02]   p = status   ? = this help\r\n");
  uart_printf("[A02] enc : i = print the four encoder counters now   y = zero them\r\n");
  uart_printf("[A02]       o = toggle a %lu ms periodic counter print\r\n",
              (unsigned long)APP_ENC_PRINT_MS);
  uart_printf("[A02]       TIM3=LS_F front-left(PA6/PA7)   TIM8=RS_F front-right(PC6/PC7)\r\n");
  uart_printf("[A02]       TIM2=LS_R rear-right(PA0/PA1)    TIM4=RS_R rear-left(PD12/PD13)\r\n");
  uart_printf("[A02]       20 ms poll, 16-bit wrap folded\r\n");
  uart_printf("[A02]       w = scan every GPIOA..GPIOG pin: lists the pins that toggle, so\r\n");
  uart_printf("[A02]           you can see whether (and where) an encoder's A/B arrive\r\n");
  uart_printf("[A02] cl : 'v' + digits + Enter = closed-loop speed target in mm/s\r\n");
  uart_printf("[A02]       'v0' stops, 'u' = back to open loop   PI kp=%ld/256 ki=%ld/256\r\n",
              (long)APP_CL_KP_Q8, (long)APP_CL_KI_Q8);
  uart_printf("[A02] run : '+' to 10..20%% -> 'g' -> send 'k' every <=100 ms\r\n");
  uart_printf("[A02] stop: stop sending 'k' -> output revoked within %lu ms\r\n",
              (unsigned long)OMNINAV_CMD_TIMEOUT_MS);
}

static void app_print_banner(void)
{
  uart_printf("\r\n");
  uart_printf("[A02] ==================================================\r\n");
  uart_printf("[A02] app=single_wheel %s   (A-02 minimum safe single-wheel)\r\n", APP_VERSION);
  uart_printf("[A02] build : %s %s\r\n", __DATE__, __TIME__);
  uart_printf("[A02] safety: boot STBY=0/PWM=0/IN=0 (coast); timeout=%lu ms; duty_max=%lu%%\r\n",
              (unsigned long)OMNINAV_CMD_TIMEOUT_MS, (unsigned long)OMNINAV_APP_DUTY_MAX);
  uart_printf("[A02] wheel : 1=LS_F front-left(PE9/PE7,PE8)  2=RS_F front-right(PE11/PE10,PE12)\r\n");
  uart_printf("[A02]         3=LS_R rear-right(PE13/PD0,PD1) 4=RS_R rear-left(PE14/PD8,PD9)  a=ALL\r\n");
  uart_printf("[A02]         channels are numbered by rotation group; protocol/ROS2 order is\r\n");
  uart_printf("[A02]         FL,FR,RL,RR = ch 1,2,4,3 (see k_core_of_chan in the source)\r\n");
  uart_printf("[A02] calib : per-wheel polarity from the lifted-chassis run (2026-12-05)\r\n");
  uart_printf("[A02]         'd' = RAW/ON calibration toggle; RAW drives IN1 high directly\r\n");
  uart_printf("[A02] enc   : LS_F(FL)=TIM3 PA6/PA7   RS_F(FR)=TIM8 PC6/PC7\r\n");
  uart_printf("[A02]         LS_R(RR)=TIM2 PA0/PA1   RS_R(RL)=TIM4 PD12/PD13\r\n");
  uart_printf("[A02]         'i' print  'y' zero  'o' periodic print every %lu ms\r\n",
              (unsigned long)APP_ENC_PRINT_MS);
  uart_printf("[A02]         'w' GPIOA..GPIOG pin scan (shows where the encoder wires really land)\r\n");
  uart_printf("[A02] port  : USART1 debug (single-char); frozen USART2 NOT touched\r\n");
  uart_printf("[A02] pre   : STBY(PE15) must be wired to TB6612, NOT tied to 3.3V\r\n");
  uart_printf("[A02] ==================================================\r\n");
  app_print_help();
}

static void app_print_status(void)
{
  uint32_t age;
  char     inv[5];
  uint8_t  i;

  for (i = 0u; i < 4u; i++)
  {
    inv[i] = (g_inv[i] != 0u) ? (char)('1' + i) : '-';
  }
  inv[4] = '\0';

  age = HAL_GetTick() - g_last_cmd_tick;
  uart_printf("[A02] st=%s target=%s dir=%s duty=%u%% inv=%s cal=%s age=%lu ms last='%c' last_stop=%lu ms\r\n",
              app_state_name(),
              app_target_name(),
              app_mode_name(),
              (unsigned)g_duty,
              inv,
              (g_raw != 0u) ? "RAW" : "ON",
              (unsigned long)age,
              (g_last_cmd != 0) ? g_last_cmd : '-',
              (unsigned long)g_last_revoke_ms);

  if (g_cl != 0u)
  {
    uart_printf("[A02] cl target=%ld mm/s (%ld counts/20 ms) duty=%ld%%/%ld%%/%ld%%/%ld%%\r\n",
                (long)g_speed_mm_s,
                (long)((g_speed_mm_s * APP_CL_TARGET_Q8_PER_MM_S) / APP_CL_Q8),
                (long)g_cl_duty[0], (long)g_cl_duty[1],
                (long)g_cl_duty[2], (long)g_cl_duty[3]);
  }
}

/* ==========================================================================
 *  Output layer: the only allowed order is "PWM=0 first, then change direction, then apply duty"
 * ========================================================================== */

static void app_pwm_all(uint32_t ccr)
{
  __HAL_TIM_SET_COMPARE(&htim1_app, TIM_CHANNEL_1, ccr);
  __HAL_TIM_SET_COMPARE(&htim1_app, TIM_CHANNEL_2, ccr);
  __HAL_TIM_SET_COMPARE(&htim1_app, TIM_CHANNEL_3, ccr);
  __HAL_TIM_SET_COMPARE(&htim1_app, TIM_CHANNEL_4, ccr);
}

static void app_dir_all_off(void)
{
  HAL_GPIO_WritePin(GPIOE, APP_DIR_PINS_E, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, APP_DIR_PINS_D, GPIO_PIN_RESET);
}

/*
 * What this wheel should physically do: +1 = roll the car forward, -1 = roll it backward.
 *
 * The chassis is a plain mecanum X-configuration.  These four tables are in
 * firmware_core's GEOMETRIC order (FL, FR, RL, RR) - the same order mecanum.c uses -
 * and app_wheel_effect() maps the drive channel through k_core_of_chan[] before it
 * indexes them:
 *   { +1, +1, +1, +1 } -> drive straight (all four roll forward)
 *   { -1, +1, +1, -1 } -> slide toward the car's LEFT (+y), no yaw
 *   { -1, +1, -1, +1 } -> turn counter-clockwise in place, no translation
 * plus their negations for the opposite directions.  The v0.28 regression on the real
 * chassis confirms the sign convention: forward x>0, left strafe y>0, CCW yaw th>0.
 *
 * HISTORY: v0.24 read these tables in channel order, so 'l'/'c' really slid the car
 * sideways while 'j'/'n' really rotated it; the v0.24 odometry test exposed that the
 * two rows looked swapped.  The real cause was found on 2026-12-06: the channels are
 * numbered by rotation group (ch2 = rear-RIGHT, ch3 = rear-LEFT), so a channel table
 * and a position table differ by one crossing of the rear pair.  v0.29 added
 * k_core_of_chan[] and made these tables geometric again.  Re-measure on the floor
 * before changing any number here.
 */
static const int8_t k_effect_spin_ccw[4]     = { -1, 1, -1, 1 };
static const int8_t k_effect_spin_cw[4]      = { 1, -1, 1, -1 };
static const int8_t k_effect_strafe_left[4]  = { -1, 1, 1, -1 };
static const int8_t k_effect_strafe_right[4] = { 1, -1, -1, 1 };

/*
 * Drive channel -> firmware_core wheel index (v0.29).
 *
 * The four channels are labelled by ROTATION GROUP on the real chassis:
 *   channel 0 = LS_F, 1 = RS_F, 2 = LS_R, 3 = RS_R
 * and a mecanum X build puts the two wheels of one group on a DIAGONAL, so in
 * side terms the channels really are
 *   channel 0 = front-left, 1 = front-right, 2 = REAR-RIGHT, 3 = REAR-LEFT.
 * firmware_core and the E-frame contract order the wheels geometrically
 * (FL, FR, RL, RR), hence the two rear entries are crossed here. Every place
 * that talks to the protocol (inverse kinematics, odometry, E-frame) goes
 * through this table; the text lines ('p'/'q') and the bench tools keep
 * printing in channel order (LS_F, RS_F, LS_R, RS_R), which is what the user
 * sees on the board silk screen.
 */
static const uint8_t k_core_of_chan[4] = { MECANUM_FL, MECANUM_FR, MECANUM_RR, MECANUM_RL };

static int8_t app_wheel_effect(uint8_t i)
{
  const uint8_t core = k_core_of_chan[i];

  if (g_all == 0u)
  {
    return (g_fwd != 0u) ? 1 : -1;   /* single-wheel debug: plain FWD/REV, no chassis semantics */
  }
  if (g_mode == APP_MODE_SPIN_CCW)
  {
    return k_effect_spin_ccw[core];
  }
  if (g_mode == APP_MODE_SPIN_CW)
  {
    return k_effect_spin_cw[core];
  }
  if (g_mode == APP_MODE_STRAFE_LEFT)
  {
    return k_effect_strafe_left[core];
  }
  if (g_mode == APP_MODE_STRAFE_RIGHT)
  {
    return k_effect_strafe_right[core];
  }
  return (g_fwd != 0u) ? 1 : -1;     /* straight */
}

/*
 * Drive one wheel's direction pins: chassis effect, then the mirror-mount calibration
 * (k_calib_inv), then the operator's runtime invert ('5'..'8').
 * IN1 high is "forward" only on the RIGHT wheels of this chassis (the two LEFT wheels
 * run backward on IN1 high), hence the two XORs below.
 */
static void app_drive_wheel_dir(uint8_t i, int8_t dir)
{
  const app_wheel_t *w   = &k_wheel[i];
  uint8_t            in1 = (uint8_t)((dir > 0) ? 1u : 0u);

  if (k_calib_inv[i] != 0u)
  {
    if (g_raw == 0u)
    {
      in1 = (uint8_t)(1u - in1);
    }
  }
  /* While the protocol drives, the debug inversions ('d' RAW mode, '5'..'8') are
   * ignored: the bridge kinematics trust the calibrated wheel directions. */
  if ((g_proto_drive == 0u) && (g_inv[i] != 0u))
  {
    in1 = (uint8_t)(1u - in1);
  }
  if (in1 != 0u)
  {
    HAL_GPIO_WritePin(w->port, w->in1, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(w->port, w->in2, GPIO_PIN_SET);
  }
}

/* Open-loop call sites: the direction comes from the chassis mode alone */
static void app_drive_wheel(uint8_t i)
{
  app_drive_wheel_dir(i, app_wheel_effect(i));
}

/* Safe state: STBY=0 -> TB6612 full bridge high-Z (coast, not brake), PWM=0, IN=0 */
static void app_output_disabled(void)
{
  app_pwm_all(0u);
  app_dir_all_off();
  HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_RESET);
}

/* Armed state: STBY=1 + PWM=0 -> short-circuit brake (braking), the wheel cannot be pushed into turning */
static void app_output_armed(void)
{
  app_pwm_all(0u);
  app_dir_all_off();
  HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_SET);
}

/* Running state: the targeted wheel set gets direction + duty, everything else is 0 */
static void app_output_running(void)
{
  uint32_t ccr;
  uint8_t  i;

  if (g_cl != 0u)
  {
    app_cl_apply();      /* closed loop: the PI duties own direction and PWM */
    return;
  }

  ccr = ((uint32_t)g_duty * (APP_PWM_ARR + 1u)) / 100u;

  app_pwm_all(0u);        /* direction/start dead-time: drop PWM first */
  app_dir_all_off();

  if (g_pair != 0u)
  {
    uint8_t idx = (g_pair == 1u) ? 0u : 1u;   /* pair A starts at wheel 1, pair B at wheel 2 */

    app_drive_wheel(idx);
    app_drive_wheel((uint8_t)(idx + 2u));
    HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1_app, k_wheel[idx].ch, ccr);
    __HAL_TIM_SET_COMPARE(&htim1_app, k_wheel[(uint8_t)(idx + 2u)].ch, ccr);
    return;
  }

  if (g_all != 0u)
  {
    for (i = 0u; i < 4u; i++)
    {
      app_drive_wheel(i);
    }
    HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_SET);
    app_pwm_all(ccr);
    return;
  }

  app_drive_wheel(g_wheel);
  HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1_app, k_wheel[g_wheel].ch, ccr);
}

/* ==========================================================================
 *  Closed-loop speed control (A-02 v0.20)
 *
 *  'v<mm/s>' + Enter sets the wheel speed target. The same magnitude goes to every
 *  wheel of the current target set; the chassis mode (f/r/l/c/j/n) supplies each
 *  wheel's sign through app_wheel_effect(), so straight/spin/strafe all work.
 *  The PI loop runs on the 20 ms encoder window: measured = counts of that window,
 *  target = mm/s * (10505 counts/m / 50 windows per s), both in Q8. The output is a
 *  duty in percent (Q8) clamped to OMNINAV_APP_DUTY_MAX, so the existing safety
 *  limits (STBY, heartbeat timeout, direction dead-time) still apply unchanged.
 *
 *  Bench plant gain measured 2026-12-06: at 15% duty a wheel turns ~69 mm/s, i.e.
 *  ~4.6 mm/s per 1% duty. A pure PI loop was too slow to walk the duty up from 0, so
 *  the loop also runs a feed-forward term of 0.219 duty-% per mm/s (the inverse of
 *  that gain); the PI then only trims the residual. Integral clamped, no D term yet.
 * ========================================================================== */

static void app_cl_reset(void)
{
  uint8_t i;

  for (i = 0u; i < 4u; i++)
  {
    g_cl_integ[i]  = 0;
    g_cl_duty[i]   = 0;
    g_cl_sign[i]   = 0;
    g_enc_delta[i] = 0;
  }
}

static void app_cl_step(void)
{
  int32_t out_max_q8;
  int32_t integ_max;
  uint8_t i;

  out_max_q8 = (int32_t)OMNINAV_APP_DUTY_MAX * APP_CL_Q8;
  integ_max  = (out_max_q8 * APP_CL_Q8) / APP_CL_KI_Q8;

  for (i = 0u; i < 4u; i++)
  {
    int32_t amp_mm_s;
    int8_t  sign;
    int32_t target_q8;
    int32_t ff_q8;
    int32_t err;
    int32_t integ;
    int32_t out_q8;
    int32_t meas_q8;

    /* Protocol mode: every wheel has its own signed target and the sign is the
     * direction to drive. CLI mode keeps the old behaviour: one magnitude for the
     * whole target set and the chassis mode supplies each wheel's sign. */
    if (g_proto_drive != 0u)
    {
      sign     = (g_vel_mm_s[i] < 0) ? (int8_t)-1 : (int8_t)1;
      amp_mm_s = (g_vel_mm_s[i] < 0) ? -g_vel_mm_s[i] : g_vel_mm_s[i];
      if (amp_mm_s == 0)
      {
        g_cl_duty[i]  = 0;
        g_cl_integ[i] = 0;
        g_cl_sign[i]  = 0;
        continue;
      }
    }
    else
    {
      amp_mm_s = g_speed_mm_s;
      sign     = app_wheel_effect(i);
    }

    target_q8 = amp_mm_s * APP_CL_TARGET_Q8_PER_MM_S;
    ff_q8     = (amp_mm_s > 0) ? ((amp_mm_s * APP_CL_FF_Q8_PER_MM_S) + APP_CL_FF_Q8_BIAS) : 0;

    /* Work on the MAGNITUDE: fold the direction into the measurement instead of
     * letting the error change sign when the wheel turns the other way. */
    meas_q8 = (int32_t)sign * g_enc_delta[i] * APP_CL_Q8;

    err    = target_q8 - meas_q8;
    integ  = g_cl_integ[i] + err;

    if (integ > integ_max)
    {
      integ = integ_max;
    }
    if (integ < -integ_max)
    {
      integ = -integ_max;             /* symmetric: the loop may trim the feed-forward down */
    }
    g_cl_integ[i] = integ;

    out_q8 = ff_q8 + (((APP_CL_KP_Q8 * err) + (APP_CL_KI_Q8 * integ)) / APP_CL_Q8);

    if (out_q8 > out_max_q8)
    {
      out_q8 = out_max_q8;
    }
    if (out_q8 < 0)
    {
      out_q8 = 0;
    }
    g_cl_duty[i] = out_q8 / APP_CL_Q8;
    g_cl_sign[i] = sign;
  }
}

/* Only the selected target set is driven; the others are braked (PWM=0, dir=0). */
static void app_cl_apply(void)
{
  uint8_t i;
  uint8_t pair_idx;

  app_pwm_all(0u);
  app_dir_all_off();

  /* dead-time between a direction change and the next PWM edge is handled by the
   * state machine: it re-issues this block 20 ms after the output was dropped */
  pair_idx = (g_pair == 1u) ? 0u : ((g_pair == 2u) ? 1u : 0xFFu);

  for (i = 0u; i < 4u; i++)
  {
    int32_t duty = g_cl_duty[i];

    if (g_proto_drive == 0u)
    {
      if ((g_pair != 0u) && (i != pair_idx) && (i != (uint8_t)(pair_idx + 2u)))
      {
        continue;
      }
      if ((g_pair == 0u) && (g_all == 0u) && (i != g_wheel))
      {
        continue;
      }
    }

    HAL_GPIO_WritePin(GPIOE, APP_STBY_PIN, GPIO_PIN_SET);
    app_drive_wheel_dir(i, g_cl_sign[i]);   /* direction decided by the PI step */
    __HAL_TIM_SET_COMPARE(&htim1_app, k_wheel[i].ch,
                          ((uint32_t)duty * (APP_PWM_ARR + 1u)) / 100u);
  }
}

/* ==========================================================================
 *  Init (same order as bench.c stage C; that order is proven on real hardware)
 * ========================================================================== */

static void app_init(void)
{
  GPIO_InitTypeDef        g  = {0};
  TIM_OC_InitTypeDef      oc = {0};
  TIM_MasterConfigTypeDef mc = {0};
  uint8_t                 i;

  g_state           = APP_ST_DISABLED;
  g_wheel           = 0u;
  g_fwd             = 1u;
  g_duty            = 0u;
  g_last_cmd        = 0;
  g_last_cmd_tick   = HAL_GetTick();
  g_dir_block_until = 0u;
  g_last_revoke_ms  = 0u;
  g_all             = 0u;
  g_pair            = 0u;
  g_raw             = 0u;
  g_mode            = APP_MODE_STRAIGHT;
  for (i = 0u; i < 4u; i++)
  {
    g_inv[i] = 0u;
  }

  /* The AFIO clock must be enabled first, or the remap register cannot be written */
  __HAL_RCC_AFIO_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();

  /* TIM1 full remap: CH1=PE9 CH2=PE11 CH3=PE13 CH4=PE14 */
  __HAL_AFIO_REMAP_TIM1_ENABLE();

  /* Write the direction pins + STBY low first, then configure them as outputs: avoids a glitch at power-up */
  HAL_GPIO_WritePin(GPIOE, (uint16_t)(APP_DIR_PINS_E | APP_STBY_PIN), GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, APP_DIR_PINS_D, GPIO_PIN_RESET);

  /* Four PWM pins: alternate-function push-pull */
  g.Pin   = APP_PWM_PINS_E;
  g.Mode  = GPIO_MODE_AF_PP;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOE, &g);

  /* Eight direction pins + STBY(PE15): plain push-pull outputs */
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin   = (uint16_t)(APP_DIR_PINS_E | APP_STBY_PIN);
  HAL_GPIO_Init(GPIOE, &g);
  g.Pin   = APP_DIR_PINS_D;
  HAL_GPIO_Init(GPIOD, &g);

  htim1_app.Instance               = TIM1;
  htim1_app.Init.Prescaler         = 0u;
  htim1_app.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim1_app.Init.Period            = APP_PWM_ARR;   /* 20 kHz */
  htim1_app.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim1_app.Init.RepetitionCounter = 0u;
  htim1_app.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  (void)HAL_TIM_PWM_Init(&htim1_app);

  oc.OCMode       = TIM_OCMODE_PWM1;
  oc.Pulse        = 0u;
  oc.OCPolarity   = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
  oc.OCFastMode   = TIM_OCFAST_DISABLE;
  oc.OCIdleState  = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  (void)HAL_TIM_PWM_ConfigChannel(&htim1_app, &oc, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_ConfigChannel(&htim1_app, &oc, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_ConfigChannel(&htim1_app, &oc, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_ConfigChannel(&htim1_app, &oc, TIM_CHANNEL_4);

  mc.MasterOutputTrigger = TIM_TRGO_RESET;
  mc.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
  (void)HAL_TIMEx_MasterConfigSynchronization(&htim1_app, &mc);

  /* Must be started explicitly after configuration, otherwise there is never a
   * waveform on the GPIO (pitfall from 06 section 10-15) */
  (void)HAL_TIM_PWM_Start(&htim1_app, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim1_app, TIM_CHANNEL_2);
  (void)HAL_TIM_PWM_Start(&htim1_app, TIM_CHANNEL_3);
  (void)HAL_TIM_PWM_Start(&htim1_app, TIM_CHANNEL_4);

  /* Explicitly return to the safe state: STBY=0 / PWM=0 / IN=0 */
  app_output_disabled();

  /* Interrupt-driven receive: the protocol needs it, the CLI does not care */
  app_uart_rx_init();

  /* Encoders last: they only read pins, so they cannot disturb the motor config */
  app_encoder_init();
  app_odom_init();
  app_proto_init();
}

/* ==========================================================================
 *  Quadrature encoders (A-02 v0.8): read-only, 20 ms poll, 16-bit wrap folded.
 *  Pin/timer map: encoder delivery sheet (circuit docs) section 2.  The wheels are
 *  indexed exactly like k_wheel[], i.e. in drive-channel order, so one index serves
 *  the PWM, the direction pins and the counter of the same motor.
 * ========================================================================== */

static void app_encoder_init(void)
{
  GPIO_InitTypeDef        gpio = {0};
  TIM_Encoder_InitTypeDef enc  = {0};
  TIM_TypeDef            *inst[4] = { TIM3, TIM8, TIM2, TIM4 };
  uint8_t                 i;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();

  /* SWD (ST-Link) is the only debug path we need; release the JTAG-only pins so
   * they stay free (no encoder uses them any more since v0.16) */
  __HAL_AFIO_REMAP_SWJ_NOJTAG();

  gpio.Mode  = GPIO_MODE_INPUT;
  gpio.Pull  = GPIO_NOPULL;          /* the encoder already carries its own shaping pull-ups */
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;

  /* ch0 front-left (LS_F): PA6/PA7 = TIM3_CH1/CH2, no remap (right header, AD/DA area). PA6/PA7 are
   * shared with the on-board W25Q128 SPI flash, which this app never addresses: the
   * flash stays deselected (CS high) and leaves the two lines alone */
  __HAL_AFIO_REMAP_TIM3_DISABLE();
  gpio.Pin = (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7);
  HAL_GPIO_Init(GPIOA, &gpio);

  /* ch1 front-right (RS_F): PC6/PC7 = TIM8_CH1/CH2, no remap (left header, row 11) */
  gpio.Pin = (uint16_t)(GPIO_PIN_6 | GPIO_PIN_7);
  HAL_GPIO_Init(GPIOC, &gpio);

  /* ch2 rear-right (LS_R): PA0/PA1 = TIM2_CH1/CH2, no remap. PA0 is also KEY_UP (10k pull-down):
   * do not press KEY_UP while the encoder is wired, it would drive 3.3 V into PA0 */
  gpio.Pin = (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1);
  HAL_GPIO_Init(GPIOA, &gpio);

  /* ch3 rear-left (RS_R): PD12/PD13 = TIM4_CH1/CH2, remapped (left header, rows PD11|PD12 and
   * PD13|PD14). Both pins are free on this board: no LCD, no FSMC, no SDIO use */
  __HAL_AFIO_REMAP_TIM4_ENABLE();
  gpio.Pin = (uint16_t)(GPIO_PIN_12 | GPIO_PIN_13);
  HAL_GPIO_Init(GPIOD, &gpio);

  enc.EncoderMode  = TIM_ENCODERMODE_TI12;
  enc.IC1Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Prescaler = TIM_ICPSC_DIV1;
  enc.IC1Filter    = APP_ENC_IC_FILTER;
  enc.IC2Polarity  = TIM_ICPOLARITY_RISING;
  enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Prescaler = TIM_ICPSC_DIV1;
  enc.IC2Filter    = APP_ENC_IC_FILTER;

  for (i = 0u; i < 4u; i++)
  {
    htim_enc[i].Instance               = inst[i];
    htim_enc[i].Init.Prescaler         = 0u;
    htim_enc[i].Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim_enc[i].Init.Period            = 0xFFFFu;   /* full 16-bit range: never overflows before the poll */
    htim_enc[i].Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim_enc[i].Init.RepetitionCounter = 0u;
    htim_enc[i].Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    (void)HAL_TIM_Encoder_Init(&htim_enc[i], &enc);
    (void)HAL_TIM_Encoder_Start(&htim_enc[i], TIM_CHANNEL_ALL);

    g_enc_last[i]  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
    g_enc_count[i] = 0;
  }

  g_enc_print      = 0u;
  g_enc_poll_tick  = HAL_GetTick();
  g_enc_print_tick = g_enc_poll_tick;
}

static void app_encoder_poll(uint32_t now)
{
  uint8_t  i;
  uint16_t raw;
  int16_t  delta;

  if ((uint32_t)(now - g_enc_poll_tick) < APP_ENC_POLL_MS)
  {
    return;
  }
  g_enc_poll_tick = now;

  for (i = 0u; i < 4u; i++)
  {
    raw            = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
    /* unsigned 16-bit subtraction then a signed cast: correct across the wrap */
    delta          = (int16_t)(uint16_t)(raw - g_enc_last[i]);
    g_enc_last[i]  = raw;
    g_enc_delta[i] = (int32_t)k_enc_sign[i] * (int32_t)delta;   /* this 20 ms window */
    g_enc_count[i] = g_enc_count[i] + g_enc_delta[i];
    g_odom_cnt[i]  = g_odom_cnt[i] + g_enc_delta[i];            /* odometry accumulator */
    /* Distances live in firmware_core order (FL, FR, RL, RR) although the counters are
     * per channel: odom_update() and the E frame both speak the geometric order. */
    g_odom_mm[k_core_of_chan[i]] = app_odom_counts_to_mm(g_odom_cnt[i]);
  }

  if (g_odom_ready != 0u)
  {
    /* firmware_core takes cumulative distances, so hand it this poll and the previous one */
    (void)odom_update(&g_odom_pose, &g_odom_total, &g_odom_geom,
                      g_odom_mm, g_odom_mm_prev, &g_odom_step);
    for (i = 0u; i < 4u; i++)
    {
      g_odom_mm_prev[i] = g_odom_mm[i];
    }
  }

  app_proto_send_telem();   /* 50 Hz uplink, same 20 ms cadence as the encoder poll */
}

/* counts -> millimetres with symmetric rounding; int64 keeps long runs exact */
static int32_t app_odom_counts_to_mm(int32_t counts)
{
  return (int32_t)(((int64_t)counts * 1000 + (APP_ODOM_COUNTS_PER_M / 2)) / APP_ODOM_COUNTS_PER_M);
}

static void app_odom_init(void)
{
  uint8_t i;

  g_odom_geom.half_wheelbase_mm = APP_ODOM_HALF_BASE_MM;
  g_odom_geom.half_track_mm     = APP_ODOM_HALF_TRACK_MM;
  g_odom_geom.vy_polarity       = 1;
  g_odom_geom.omega_polarity    = 1;
  for (i = 0u; i < 4u; i++)
  {
    g_odom_cnt[i]     = 0;
    g_odom_mm[i]      = 0;
    g_odom_mm_prev[i] = 0;
  }
  odom_reset(&g_odom_pose, &g_odom_total);
  g_odom_step  = mecanum_zero_twist();
  g_odom_ready = 1u;
}

static void app_odom_zero(void)
{
  uint8_t i;

  for (i = 0u; i < 4u; i++)
  {
    g_odom_cnt[i]     = 0;
    g_odom_mm[i]      = 0;
    g_odom_mm_prev[i] = 0;
  }
  odom_reset(&g_odom_pose, &g_odom_total);
  g_odom_step = mecanum_zero_twist();
}

/* Prints the pose and the last body-frame step. theta is wrapped to +-3142 mrad, so it
 * can be used as yaw directly; the step is per 20 ms poll, not a rate. */
static void app_odom_print(void)
{
  long deg10   = ((long)g_odom_pose.theta_mrad * 1800L) / 3142L;   /* tenths of a degree */
  long deg_abs = (deg10 < 0L) ? -deg10 : deg10;

  uart_printf("[A02] odom x=%ld y=%ld mm  th=%ld mrad (%s%ld.%ld deg)  step vx=%ld vy=%ld om=%ld\r\n",
              (long)g_odom_pose.x_mm,
              (long)g_odom_pose.y_mm,
              (long)g_odom_pose.theta_mrad,
              (deg10 < 0L) ? "-" : "",
              deg_abs / 10L,
              deg_abs % 10L,
              (long)g_odom_step.vx_mm_s,
              (long)g_odom_step.vy_mm_s,
              (long)g_odom_step.omega_mrad_s);
}

static void app_encoder_print(void)
{
  uart_printf("[A02] enc LS_F=%ld RS_F=%ld LS_R=%ld RS_R=%ld (since 'y')\r\n",
              (long)g_enc_count[0],
              (long)g_enc_count[1],
              (long)g_enc_count[2],
              (long)g_enc_count[3]);
}

static void app_encoder_zero(void)
{
  uint8_t i;

  for (i = 0u; i < 4u; i++)
  {
    /* Re-read before clearing so the counts of the last poll are not lost or double counted */
    g_enc_last[i]  = (uint16_t)__HAL_TIM_GET_COUNTER(&htim_enc[i]);
    g_enc_count[i] = 0;
  }
}

/* ==========================================================================
 *  Encoder pin scan (A-02 v0.11, extended to every port in v0.12)
 *
 *  The four counters are the only evidence that an encoder is wired, and a
 *  counter stuck at zero cannot tell whether the signal never arrives (wrong
 *  hole, loose dupont, missing 3.3 V/GND) or the timer fails to decode it.
 *  Reading the GPIO input data register works next to a running input-capture
 *  timer, so 'w' samples every pin of GPIOA/B/C every 20 ms, counts level
 *  changes per pin and prints a 500 ms line with the pins that toggled.
 *  Driving a wheel (or turning it by hand) must toggle that wheel's A/B pins.
 *  If the expected pins stay silent while other pins count, the wire sits on the
 *  wrong hole -- the scan names the pin that really receives the signal.
 *  PA9/PA10 (USART1 debug) are skipped: the console traffic itself toggles them.
 * ========================================================================== */

static GPIO_TypeDef *app_scan_port(uint8_t i)
{
  switch (i)
  {
    case 0u:  return GPIOA;
    case 1u:  return GPIOB;
    case 2u:  return GPIOC;
    case 3u:  return GPIOD;
    case 4u:  return GPIOE;
    case 5u:  return GPIOF;
    default:  return GPIOG;
  }
}

/* Pins the scan must ignore: the console is on PA9/PA10 and the motor outputs
 * (direction, PWM, STBY) toggle or sit at logic levels of their own, so their
 * edges say nothing about the encoders */
static uint16_t app_scan_skip(uint8_t i)
{
  switch (i)
  {
    case 0u:  return (uint16_t)(GPIO_PIN_9 | GPIO_PIN_10);           /* USART1 TX/RX */
    case 3u:  return (uint16_t)(GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_8 | GPIO_PIN_9);
    case 4u:  return 0u;   /* v0.13: motor PWM pins are visible too, which shows */
                           /* whether the MCU really drives channel 1/2 */
    default:  return 0u;
  }
}

static char app_scan_port_letter(uint8_t i)
{
  switch (i)
  {
    case 0u:  return 'A';
    case 1u:  return 'B';
    case 2u:  return 'C';
    case 3u:  return 'D';
    case 4u:  return 'E';
    case 5u:  return 'F';
    default:  return 'G';
  }
}

static void app_enc_scan_reset(uint32_t now)
{
  uint8_t p;
  uint8_t pin;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  for (p = 0u; p < APP_SCAN_PORTS; p++)
  {
    g_scan_prev[p] = (uint16_t)app_scan_port(p)->IDR;
    for (pin = 0u; pin < 16u; pin++)
    {
      g_scan_cnt[p][pin]   = 0u;
      g_scan_shown[p][pin] = 0u;
    }
  }
  g_enc_scan_tick   = now;
  g_scan_print_tick = now;
}

static void app_enc_scan(uint32_t now)
{
  uint8_t  p;
  uint8_t  pin;
  uint16_t idr;
  uint16_t diff;

  if (g_enc_scan == 0u)
  {
    return;
  }
  if ((uint32_t)(now - g_enc_scan_tick) < APP_ENC_POLL_MS)
  {
    return;
  }
  g_enc_scan_tick = now;

  for (p = 0u; p < APP_SCAN_PORTS; p++)
  {
    idr  = (uint16_t)app_scan_port(p)->IDR;
    diff = (uint16_t)(idr ^ g_scan_prev[p]);
    if (diff != 0u)
    {
      for (pin = 0u; pin < 16u; pin++)
      {
        if ((diff & (uint16_t)(1u << pin)) != 0u)
        {
          g_scan_cnt[p][pin] = g_scan_cnt[p][pin] + 1u;
        }
      }
      g_scan_prev[p] = idr;
    }
  }

  if ((uint32_t)(now - g_scan_print_tick) >= APP_ENC_PRINT_MS)
  {
    g_scan_print_tick = now;
    app_enc_scan_print();
  }
}

/* Print only the pins whose change counter moved since the previous line */
static void app_enc_scan_print(void)
{
  uint8_t  p;
  uint8_t  pin;
  uint8_t  any;
  uint16_t skip;

  for (p = 0u; p < APP_SCAN_PORTS; p++)
  {
    skip = app_scan_skip(p);
    any  = 0u;
    for (pin = 0u; pin < 16u; pin++)
    {
      if ((skip & (uint16_t)(1u << pin)) != 0u)
      {
        continue;
      }
      if (g_scan_cnt[p][pin] != g_scan_shown[p][pin])
      {
        any = 1u;
      }
    }
    if (any == 0u)
    {
      continue;
    }
    uart_printf("[A02] scan %c:", (int)app_scan_port_letter(p));
    for (pin = 0u; pin < 16u; pin++)
    {
      if ((skip & (uint16_t)(1u << pin)) != 0u)
      {
        continue;
      }
      if (g_scan_cnt[p][pin] != g_scan_shown[p][pin])
      {
        g_scan_shown[p][pin] = g_scan_cnt[p][pin];
        uart_printf(" %u=%lu", (unsigned)pin, (unsigned long)g_scan_cnt[p][pin]);
      }
    }
    uart_printf("\r\n");
  }
}

/* Every pin that ever toggled since 'w' was pressed, with its change count */
static void app_enc_scan_summary(void)
{
  uint8_t  p;
  uint8_t  pin;
  uint8_t  any;
  uint16_t skip;

  for (p = 0u; p < APP_SCAN_PORTS; p++)
  {
    skip = app_scan_skip(p);
    any  = 0u;
    for (pin = 0u; pin < 16u; pin++)
    {
      if ((skip & (uint16_t)(1u << pin)) != 0u)
      {
        continue;
      }
      if (g_scan_cnt[p][pin] != 0u)
      {
        any = 1u;
      }
    }
    if (any == 0u)
    {
      continue;
    }
    uart_printf("[A02] scan-total %c:", (int)app_scan_port_letter(p));
    for (pin = 0u; pin < 16u; pin++)
    {
      if ((skip & (uint16_t)(1u << pin)) != 0u)
      {
        continue;
      }
      if (g_scan_cnt[p][pin] != 0u)
      {
        uart_printf(" %u=%lu", (unsigned)pin, (unsigned long)g_scan_cnt[p][pin]);
      }
    }
    uart_printf("\r\n");
  }
}

/* ==========================================================================
 *  Frozen line protocol (A-02 v0.26)
 *
 *  Downlink frames (contract section 3, parsed by firmware_core/protocol.c):
 *    V,<vx>,<vy>,<w>\n   chassis velocity: mm/s, mm/s, mrad/s
 *    S\n                 soft stop
 *    reset\n             re-zero the odometry (same as the CLI 'z')
 *  Every received byte goes through the parser. A V frame is fed to
 *  mecanum_inverse() and becomes the four signed wheel targets of the PI loop;
 *  the frame also refreshes the 200 ms command watchdog, so the bridge's 50 Hz
 *  stream is the heartbeat in protocol mode.
 *
 *  Uplink: E,<v1>,<v2>,<v3>,<v4>,<d1>,<d2>,<d3>,<d4>\n at 50 Hz - per-wheel speed
 *  in mm/s and cumulative distance in mm, in the GEOMETRIC wheel order
 *  FL, FR, RL, RR that firmware_core and the bridge contract use (see
 *  k_core_of_chan: the channels themselves are labelled by rotation group, so
 *  the two rear slots are crossed). The bridge runs odom_update() itself, so
 *  the board only reports wheel travel here.
 * ========================================================================== */

static void app_proto_init(void)
{
  uint8_t i;

  proto_init(&g_proto);
  proto_msg_init(&g_proto_msg);
  g_proto_drive  = 0u;
  g_proto_telem  = 0u;
  g_skip_cli     = 0u;
  g_proto_seen   = 0u;
  g_proto_last_v = HAL_GetTick();
  g_proto_geom.half_wheelbase_mm = APP_ODOM_HALF_BASE_MM;
  g_proto_geom.half_track_mm     = APP_ODOM_HALF_TRACK_MM;
  g_proto_geom.vy_polarity       = 1;
  g_proto_geom.omega_polarity    = 1;
  g_proto_twist = mecanum_zero_twist();
  for (i = 0u; i < 4u; i++)
  {
    g_proto_wheels.wheel_mm_s[i] = 0;
    g_vel_mm_s[i]                = 0;
  }
}

/* One V frame -> four signed wheel targets. Zero velocity is legal: it keeps the
 * mode armed but commands 0 mm/s, which brakes the wheels (STBY=1, PWM=0). */
static void app_proto_velocity(int32_t vx, int32_t vy, int32_t w, uint32_t now)
{
  int32_t peak = 0;
  uint8_t i;

  g_proto_twist.vx_mm_s      = vx;
  g_proto_twist.vy_mm_s      = vy;
  g_proto_twist.omega_mrad_s = w;
  mecanum_inverse(&g_proto_geom, &g_proto_twist, &g_proto_wheels);

  for (i = 0u; i < 4u; i++)
  {
    g_vel_mm_s[i] = g_proto_wheels.wheel_mm_s[k_core_of_chan[i]];
    if (g_vel_mm_s[i] > peak)
    {
      peak = g_vel_mm_s[i];
    }
    if (-g_vel_mm_s[i] > peak)
    {
      peak = -g_vel_mm_s[i];
    }
  }

  /* Keep the demanded wheel speed inside what 50% duty can actually deliver */
  if (peak > APP_PROTO_WHEEL_MAX_MM_S)
  {
    for (i = 0u; i < 4u; i++)
    {
      g_vel_mm_s[i] = (g_vel_mm_s[i] * APP_PROTO_WHEEL_MAX_MM_S) / peak;
    }
  }

  if (g_state == APP_ST_DISABLED)
  {
    app_cl_reset();
    g_state = APP_ST_ARMED;
  }

  g_proto_drive   = 1u;
  g_proto_telem   = 1u;
  g_cl            = 1u;
  g_speed_mm_s    = 0;
  g_speed_entry   = 0u;
  g_last_cmd      = 'V';
  g_last_cmd_tick = now;
  g_proto_last_v  = now;
}

static void app_proto_stop(void)
{
  uint8_t i;

  g_proto_drive = 0u;
  g_cl          = 0u;
  g_duty        = 0u;
  g_speed_mm_s  = 0;
  for (i = 0u; i < 4u; i++)
  {
    g_vel_mm_s[i] = 0;
  }
  app_cl_reset();
  g_state = APP_ST_DISABLED;
  app_output_disabled();
}

/* 1 while the protocol owns the link: every CLI byte would be line noise. */
static uint8_t app_proto_cli_locked(uint32_t now)
{
  if (g_proto_seen == 0u)
  {
    return 0u;
  }
  return ((uint32_t)(now - g_proto_last_v) < APP_PROTO_CLI_LOCKOUT_MS) ? 1u : 0u;
}

static void app_proto_handle(const proto_msg_t *msg, uint32_t now)
{
  g_proto_seen = 1u;
  switch (msg->cmd)
  {
    case PROTO_CMD_V:
      if ((msg->argc == 3u) && (msg->error == PROTO_ERR_NONE))
      {
        app_proto_velocity(msg->arg[0], msg->arg[1], msg->arg[2], now);
      }
      else
      {
        uart_printf("A,bad V frame: argc=%u err=0x%04X\r\n",
                    (unsigned)msg->argc, (unsigned)msg->error);
      }
      break;

    case PROTO_CMD_S:
      app_proto_stop();
      uart_printf("A,stopped\r\n");
      break;

    case PROTO_CMD_RESET:
      app_encoder_zero();
      app_odom_zero();
      uart_printf("A,reset\r\n");
      break;

    default:
      break;   /* M / P / unknown: not used by this app, ignore silently */
  }
}

static uint8_t app_proto_feed(uint8_t byte, uint32_t now)
{
  if (proto_feed(&g_proto, byte, &g_proto_msg) != 0)
  {
    app_proto_handle(&g_proto_msg, now);
    return 1u;
  }
  return 0u;
}

/* 50 Hz telemetry: wheel speed mm/s then cumulative wheel distance mm.
 * counts per 20 ms -> mm/s is  delta * 50 * (1000 / 10505)  =  delta * 50000 / 10505. */
static void app_proto_send_telem(void)
{
  int32_t v[4];
  uint8_t i;

  if (g_proto_telem == 0u)
  {
    return;
  }

  for (i = 0u; i < 4u; i++)
  {
    /* E frame travels in firmware_core order (FL, FR, RL, RR), see k_core_of_chan */
    v[k_core_of_chan[i]] = (int32_t)(((int64_t)g_enc_delta[i] * 50000) / APP_ODOM_COUNTS_PER_M);
  }

  uart_printf("E,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
              (long)v[0], (long)v[1], (long)v[2], (long)v[3],
              (long)g_odom_mm[0], (long)g_odom_mm[1],
              (long)g_odom_mm[2], (long)g_odom_mm[3]);
}

/* ==========================================================================
 *  USART1 non-blocking byte receive (polled, no interrupt vector; same approach
 *  as uart_getc in bench.c)
 * ========================================================================== */

static int app_getc(char *c)
{
  if (g_rx_tail == g_rx_head)
  {
    return 0;
  }

  *c = (char)g_rx_buf[g_rx_tail];
  g_rx_tail = (uint16_t)((g_rx_tail + 1u) % APP_RX_RING);
  return 1;
}

/* USART1 interrupt: fetch the byte first (that also clears ORE), then queue it. */
void USART1_IRQHandler(void)
{
  uint32_t sr = huart1.Instance->SR;

  if ((sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0u)
  {
    uint8_t byte = (uint8_t)(huart1.Instance->DR & 0xFFu);
    uint16_t next = (uint16_t)((g_rx_head + 1u) % APP_RX_RING);

    if ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0u)
    {
      g_rx_errors++;
    }
    if (next != g_rx_tail)
    {
      g_rx_buf[g_rx_head] = byte;
      g_rx_head           = next;
    }
  }
}

/* Enable the interrupt after the UART is initialised (main.c owns the peripheral). */
static void app_uart_rx_init(void)
{
  g_rx_head   = 0u;
  g_rx_tail   = 0u;
  g_rx_errors = 0u;
  huart1.Instance->CR1 |= USART_CR1_RXNEIE;
  NVIC_SetPriority(USART1_IRQn, 5u);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
}

/* ==========================================================================
 *  State machine
 * ========================================================================== */

static void app_revoke_timeout(uint32_t now)
{
  uint32_t dt;

  dt = now - g_last_cmd_tick;
  g_last_revoke_ms = dt;
  g_duty           = 0u;
  g_speed_mm_s     = 0;
  g_cl             = 0u;
  g_speed_entry    = 0u;
  g_proto_drive    = 0u;
  app_cl_reset();
  g_state          = APP_ST_DISABLED;
  app_output_disabled();

  uart_printf("[A02] STOP timeout: cmd '%c' @%lu ms -> revoked @%lu ms, dt=%lu ms (limit=%lu ms)\r\n",
              (g_last_cmd != 0) ? g_last_cmd : '-',
              (unsigned long)g_last_cmd_tick,
              (unsigned long)now,
              (unsigned long)dt,
              (unsigned long)OMNINAV_CMD_TIMEOUT_MS);
  uart_printf("[A02] state -> DISABLED (STBY=0/PWM=0/IN=0); press 'g' to re-arm\r\n");
}

static void app_tick_20ms(uint32_t now)
{
  uint32_t age;

  age = now - g_last_cmd_tick;

  switch (g_state)
  {
    case APP_ST_DISABLED:
      /* Force the safe state every 20 ms so no stray output can survive */
      app_output_disabled();
      break;

    case APP_ST_ARMED:
      app_output_armed();
      if ((g_duty == 0u) && (g_speed_mm_s == 0u) && (g_proto_drive == 0u))
      {
        break;                                  /* no duty and no speed target: do not start */
      }
      if (age >= OMNINAV_CMD_TIMEOUT_MS)
      {
        break;                                  /* heartbeat stale: do not start */
      }
      if ((int32_t)(now - g_dir_block_until) < 0)
      {
        break;                                  /* direction dead-time not elapsed: do not start */
      }
      g_state = APP_ST_RUNNING;
      app_output_running();
      uart_printf("[A02] state -> RUNNING (%s %s duty=%u%%), keep 'k' every <=%lu ms\r\n",
                  app_target_name(),
                  app_mode_name(),
                  (unsigned)g_duty,
                  (unsigned long)OMNINAV_CMD_TIMEOUT_MS);
      break;

    case APP_ST_RUNNING:
    default:
      if (age >= OMNINAV_CMD_TIMEOUT_MS)
      {
        app_revoke_timeout(now);
      }
      else if ((g_duty == 0u) && (g_speed_mm_s == 0u) && (g_proto_drive == 0u))
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
        uart_printf("[A02] duty=0 -> ARMED (STBY=1, PWM=0)\r\n");
      }
      else
      {
        if (g_cl != 0u)
        {
          app_cl_step();
        }
        app_output_running();
      }
      break;
  }
}

/* ==========================================================================
 *  Command handling (single characters on USART1; no protocol frame is added)
 * ========================================================================== */

static void app_handle_cmd(char c)
{
  uint32_t now;

  /* 'v' starts a decimal speed entry; the digits are committed by Enter (or by any
   * non-digit). The value is the closed-loop target in mm/s; 0 stops and hands the
   * chassis back to the open-loop duty commands. */
  if (g_speed_entry != 0u)
  {
    if ((c >= '0') && (c <= '9'))
    {
      if (g_speed_accum < 10000u)
      {
        g_speed_accum = (uint16_t)((g_speed_accum * 10u) + (uint16_t)(c - '0'));
      }
      return;
    }

    g_speed_entry = 0u;
    g_speed_mm_s  = (int32_t)g_speed_accum;
    g_cl          = (g_speed_mm_s > 0) ? 1u : 0u;
    app_cl_reset();
    uart_printf("[A02] cl: target %ld mm/s %s, %ld counts per 20 ms window\r\n",
                (long)g_speed_mm_s,
                (g_cl != 0u) ? "ON" : "OFF (open loop)",
                (long)((g_speed_mm_s * APP_CL_TARGET_Q8_PER_MM_S) / APP_CL_Q8));
    return;
  }

  if ((c == '\r') || (c == '\n'))
  {
    return;
  }

  if ((c >= 'A') && (c <= 'Z'))
  {
    c = (char)(c + ('a' - 'A'));
  }

  now             = HAL_GetTick();
  g_last_cmd      = c;
  g_last_cmd_tick = now;

  switch (c)
  {
    case '1':
    case '2':
    case '3':
    case '4':
      g_all   = 0u;
      g_pair  = 0u;
      g_wheel = (uint8_t)(c - '1');
      g_duty  = 0u;
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] target -> %s (single wheel), duty=0%%, PWM forced 0\r\n",
                  app_target_name());
      break;

    case 'a':
      g_all  = 1u;
      g_pair = 0u;
      g_duty = 0u;
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] target -> ALL FOUR wheels, duty=0%%, PWM forced 0\r\n");
      break;

    case 'e':
      g_all  = 0u;
      g_pair = 1u;
      g_duty = 0u;
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] target -> %s = ch 1+3 (front-left + rear-right), duty=0%%\r\n",
                  app_target_name());
      break;

    case 't':
      g_all  = 0u;
      g_pair = 2u;
      g_duty = 0u;
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] target -> %s = ch 2+4 (front-right + rear-left), duty=0%%\r\n",
                  app_target_name());
      break;

    case '5':
    case '6':
    case '7':
    case '8':
      {
        uint8_t idx = (uint8_t)(c - '5');

        g_inv[idx] = (g_inv[idx] != 0u) ? 0u : 1u;
        g_duty     = 0u;
        if (g_state == APP_ST_RUNNING)
        {
          g_state = APP_ST_ARMED;
          app_output_armed();
        }
        g_dir_block_until = now + APP_DIR_SETTLE_MS;
        uart_printf("[A02] invert[%s] -> %s (1=normal, 0=flipped), duty=0%%\r\n",
                    k_wheel[idx].name,
                    (g_inv[idx] != 0u) ? "flipped" : "normal");
      }
      break;

    case 'd':
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_raw             = (g_raw != 0u) ? 0u : 1u;
      g_duty            = 0u;
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] calibration -> %s, duty=0%%\r\n",
                  (g_raw != 0u) ? "RAW (k_calib_inv bypassed: 'f' really is IN1 high)"
                                : "ON (chassis calibration applied)");
      break;

    case 'f':
    case 'r':
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_mode            = APP_MODE_STRAIGHT;
      g_fwd             = (c == 'f') ? 1u : 0u;
      g_duty            = 0u;   /* changing direction must zero PWM; duty is zeroed too so it cannot jump */
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] mode -> %s, duty=0%%, %lu ms dead-time after PWM=0\r\n",
                  app_mode_name(),
                  (unsigned long)APP_DIR_SETTLE_MS);
      break;

    case 'l':
    case 'c':
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_mode            = (c == 'l') ? APP_MODE_SPIN_CCW : APP_MODE_SPIN_CW;
      g_fwd             = 1u;
      g_duty            = 0u;
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] mode -> %s (in-place), duty=0%%, %lu ms dead-time after PWM=0\r\n",
                  app_mode_name(),
                  (unsigned long)APP_DIR_SETTLE_MS);
      break;

    case 'j':
    case 'n':
      if (g_state == APP_ST_RUNNING)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
      }
      g_mode            = (c == 'j') ? APP_MODE_STRAFE_LEFT : APP_MODE_STRAFE_RIGHT;
      g_fwd             = 1u;
      g_duty            = 0u;
      g_dir_block_until = now + APP_DIR_SETTLE_MS;
      uart_printf("[A02] mode -> %s (sideways), duty=0%%, %lu ms dead-time after PWM=0\r\n",
                  app_mode_name(),
                  (unsigned long)APP_DIR_SETTLE_MS);
      break;

    case '+':
      if (g_duty <= (uint8_t)(OMNINAV_APP_DUTY_MAX - APP_DUTY_STEP))
      {
        g_duty = (uint8_t)(g_duty + APP_DUTY_STEP);
      }
      else
      {
        g_duty = (uint8_t)OMNINAV_APP_DUTY_MAX;
      }
      uart_printf("[A02] duty -> %u%% (max %lu%%)\r\n",
                  (unsigned)g_duty, (unsigned long)OMNINAV_APP_DUTY_MAX);
      break;

    case '-':
      if (g_duty >= APP_DUTY_STEP)
      {
        g_duty = (uint8_t)(g_duty - APP_DUTY_STEP);
      }
      else
      {
        g_duty = 0u;
      }
      uart_printf("[A02] duty -> %u%%\r\n", (unsigned)g_duty);
      break;

    case 'g':
      if (g_state == APP_ST_DISABLED)
      {
        g_state = APP_ST_ARMED;
        app_output_armed();
        uart_printf("[A02] state -> ARMED (STBY=1, PWM=0, brake)\r\n");
      }
      else
      {
        uart_printf("[A02] already %s; heartbeat refreshed\r\n", app_state_name());
      }
      break;

    case 'k':
      /* Heartbeat: only refreshes the timestamp; the 20 ms tick decides whether RUNNING survives */
      break;

    case 'b':
      g_duty       = 0u;
      g_speed_mm_s = 0;
      app_cl_reset();
      if (g_state == APP_ST_DISABLED)
      {
        g_state = APP_ST_ARMED;
      }
      app_output_armed();
      uart_printf("[A02] BRAKE (STBY=1, PWM=0, short brake)\r\n");
      break;

    case 's':
      g_duty       = 0u;
      g_speed_mm_s = 0;
      g_cl         = 0u;
      app_cl_reset();
      g_state      = APP_ST_DISABLED;
      app_output_disabled();
      uart_printf("[A02] STOP by user -> DISABLED (STBY=0, PWM=0, coast)\r\n");
      break;

    case 'v':
      g_speed_entry = 1u;
      g_speed_accum = 0u;
      uart_printf("[A02] cl: type the speed in mm/s then Enter (example: v200)\r\n");
      break;

    case 'u':
      g_cl          = 0u;
      g_speed_mm_s  = 0;
      g_speed_entry = 0u;
      g_proto_drive = 0u;
      app_cl_reset();
      uart_printf("[A02] cl: OFF -> open loop, duty=%u%%\r\n", (unsigned)g_duty);
      break;

    case 'p':
      app_print_status();
      break;

    case 'i':
      app_encoder_print();
      break;

    case 'z':
      app_encoder_zero();
      app_odom_zero();
      uart_printf("[A02] odom zeroed: pose x/y/theta and all four counters\r\n");
      break;

    case 'q':
      app_odom_print();
      break;

    case 'y':
      app_encoder_zero();
      uart_printf("[A02] enc counters zeroed (all four)\r\n");
      break;

    case 'o':
      g_enc_print      = (g_enc_print != 0u) ? 0u : 1u;
      g_enc_print_tick = now;
      uart_printf("[A02] enc periodic print -> %s (every %lu ms)\r\n",
                  (g_enc_print != 0u) ? "ON" : "OFF",
                  (unsigned long)APP_ENC_PRINT_MS);
      break;

    case 'w':
      g_enc_scan = (g_enc_scan != 0u) ? 0u : 1u;
      if (g_enc_scan != 0u)
      {
        app_enc_scan_reset(now);
        uart_printf("[A02] enc pin scan ON: GPIOA..GPIOG, 20 ms sample, every pin that\r\n");
        uart_printf("[A02] toggles is listed with its change count (turn a wheel to test)\r\n");
      }
      else
      {
        app_enc_scan_summary();
        uart_printf("[A02] enc pin scan OFF\r\n");
      }
      break;

    case 'x':
      app_print_levels();
      break;

    case '?':
      app_print_help();
      break;

    default:
      uart_printf("[A02] unknown '%c' (try '?')\r\n", (int)c);
      break;
  }
}

/* ==========================================================================
 *  Entry: init -> banner -> main loop (commands + 20 ms tick + periodic status)
 * ========================================================================== */

void app_single_wheel_run(void)
{
  char     c;
  uint32_t now;
  uint32_t t_ctrl;
  uint32_t t_status;

  app_init();
  app_print_banner();

  t_ctrl   = HAL_GetTick();
  t_status = t_ctrl;

  while (1)
  {
    while (app_getc(&c) != 0)
    {
      uint8_t byte = (uint8_t)c;

      /* A protocol frame always starts with an uppercase letter, while every CLI
       * command is lowercase: keep the frame away from the CLI byte handler. */
      if ((byte == 'V') || (byte == 'S') || (byte == 'M') || (byte == 'P'))
      {
        g_skip_cli = 1u;
      }
      if ((g_skip_cli == 0u) && (app_proto_cli_locked(HAL_GetTick()) == 0u))
      {
        app_handle_cmd(c);
      }
      (void)app_proto_feed(byte, HAL_GetTick());
      if (byte == '\n')
      {
        g_skip_cli = 0u;
      }
    }

    now = HAL_GetTick();

    app_encoder_poll(now);
    app_enc_scan(now);
    if ((g_enc_print != 0u) && ((uint32_t)(now - g_enc_print_tick) >= APP_ENC_PRINT_MS))
    {
      g_enc_print_tick = now;
      app_encoder_print();
    }

    if ((now - t_ctrl) >= APP_CTRL_PERIOD_MS)
    {
      t_ctrl += APP_CTRL_PERIOD_MS;
      if ((now - t_ctrl) > (APP_CTRL_PERIOD_MS * 10u))
      {
        t_ctrl = now;   /* avoid a "catch-up tick storm" after a long block */
      }
      app_tick_20ms(now);
    }

    if ((g_state != APP_ST_DISABLED) && (g_proto_telem == 0u) &&
        ((HAL_GetTick() - t_status) >= APP_STATUS_MS))
    {
      t_status = HAL_GetTick();
      app_print_status();
    }
  }
}

/* ==========================================================================
 *  Appendix: command/state overview (keep in sync with the implementation)
 *
 *  command      action
 *  1..4        select a drive channel: 1=LS_F front-left, 2=RS_F front-right,
 *              3=LS_R rear-right, 4=RS_R rear-left (duty reset to 0; RUNNING -> ARMED first)
 *  a           target all four wheels together (chassis modes below; per-wheel invert still applies)
 *  e / t       target a same rotation-group pair: e = ch 1+3 (front-left + rear-right),
 *              t = ch 2+4 (front-right + rear-left), i.e. the two diagonals
 *  f / r       straight mode: car nose-first / tail-first (per-wheel polarity is calibrated in code)
 *  l / c       spin in place: left (counter-clockwise) / right (clockwise), at the current duty
 *  j / n       slide sideways: left (+y) / right (-y), at the current duty
 *  5..8        emergency per-wheel direction invert of wheel 1..4 (only for a mis-wired wheel)
 *  d           toggle calibration RAW/ON; RAW bypasses k_calib_inv so 'f' drives IN1 high
 *              directly, which is how each wheel's true polarity is measured by hand
 *  + / -       duty +/-5%, range 0..OMNINAV_APP_DUTY_MAX
 *  g           arm (STBY=1, PWM=0 brake, standing by)
 *  k           heartbeat; while RUNNING at least one valid command every <= 200 ms
 *  b           brake (STBY=1, PWM=0, short-circuit brake)
 *  s           stop -> DISABLED (STBY=0, PWM=0, high-Z coast)
 *  p / ?       print status / help
 *  i           print the four encoder counters (counts since the last 'y')
 *  y           zero the four encoder counters
 *  v<mm/s>     closed-loop speed target (digits then Enter, e.g. "v200"); v0 stops
 *  u           back to open loop (duty commands)
 *  o           toggle the 500 ms periodic encoder counter print
 *  w           toggle the raw pin scan of GPIOA..GPIOG: every pin is sampled every 20 ms
 *              and a 500 ms line lists the pins whose level changed, with a per-pin
 *              change counter (PA9/PA10 skipped, they carry the console). Driving or
 *              hand-turning a wheel must toggle that wheel's A/B pins; if the expected
 *              pins stay silent while other pins count, the wire is on the wrong hole
 *              and the scan names the pin that actually receives it. Pressing 'w' again
 *              prints the totals seen since the scan started.
 *
 *  Encoders: ch1 LS_F front-left  = TIM3(PA6/PA7, no remap)   ch2 RS_F front-right = TIM8(PC6/PC7, no remap)
 *            ch3 LS_R rear-right  = TIM2(PA0/PA1, no remap)   ch4 RS_R rear-left  = TIM4(PD12/PD13, remap)
 *            quadrature TI12, 20 ms poll, 16-bit wrap folded into int32.
 *            PA6/PA7 also carry the on-board SPI flash, which is never addressed;
 *            PA0 is shared with KEY_UP (do not press it while the encoder is wired);
 *            PD12/PD13 are plain free pins (no LCD/FSMC use in this app).
 *
 *  State machine: DISABLED --g--> ARMED --duty>0 and heartbeat fresh--> RUNNING
 *                 RUNNING --timeout--> DISABLED (latched, needs 'g' to re-enable)
 * ========================================================================== */
