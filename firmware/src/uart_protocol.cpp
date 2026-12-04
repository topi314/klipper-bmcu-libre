/*
 * uart_protocol.c — 8N1 ASCII command/response protocol on USART1 (PA9/PA10 → CH340 USB-C)
 *
 * Motor control goes through the upstream motion state machine, which runs
 * every main-loop pass and owns the PWM of every channel that has filament:
 *
 *   RUN <ch>   make <ch> the channel in use: the firmware's own pressure-
 *              controlled feed assist (on_use) feeds as fast as the toolhead
 *              pulls on the buffer. One channel per unit at a time.
 *   STOP <ch>  leave assist/raw mode on <ch>.
 *   RAW <ch>   fixed PWM from SPEED/DIR, bypassing the state machine (for
 *              bench tests: direction, wiring). STOP ends it.
 *   CALIBRATE  interactive buffer-slider sweep (LED-guided), stored in flash.
 *   PWMRAW <ch> <a> <b> | PWMRAW <ch> off
 *              diagnostic: hold the channel's two H-bridge compare registers
 *              at a/b (0-1000; 1000 = always high), bypassing everything.
 *   PINS       diagnostic: compare values, measured duty at each H-bridge
 *              input pin, pin modes, remap and timer registers.
 *              ENABLE only loads a stored calibration and reports cal=0/1.
 *
 * Writing the PWM directly, as earlier versions did, is overwritten by the
 * state machine within one loop pass as soon as filament is present.
 *
 * PWM range: 0-999 (timer period=999). 1% speed = 9.99 ≈ 10 PWM counts.
 * Positive PWM = forward, negative PWM = reverse, 0 = coast/stop.
 */

#include "uart_protocol.h"
#include "ws2812.h"
#include "ch32v20x_usart.h"
#include "ch32v20x_gpio.h"
#include "ch32v20x_rcc.h"
#include "ch32v20x_iwdg.h"
#include "ch32v20x_tim.h"
#include "ch32v20x_misc.h"
#include "Motion_control.h"
#include "many_soft_AS5600.h"
#include "ADC_DMA.h"
#include "MC_PULL_calibration.h"
#include "hal/time_hw.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* Upstream AS5600 instance defined in Motion_control.cpp */
extern AS5600_soft_IIC_many MC_AS5600;

/* LED instances defined in main.cpp */
extern WS2812_class SYS_RGB;
extern WS2812_class RGBOUT[4];

/* ---------- feed distance calibration constant ---------- */

#ifndef GEAR_CIRCUMFERENCE_MM
#define GEAR_CIRCUMFERENCE_MM 22.36f  /* calibrated from 347mm actual vs 365.6mm reported */
#endif

/* ---------- hardware enable state ---------- */

static bool hw_enabled = false;
static bool cal_loaded = false;

/* ---------- LED status helpers ---------- */

static void led_set_ch(int ch, uint8_t r, uint8_t g, uint8_t b) {
    RGBOUT[ch].set_RGB(r, g, b, 0);
    RGBOUT[ch].set_RGB(r, g, b, 1);
    RGBOUT[ch].updata();
}

/* LED state tracking for flash/blink effects */
static uint32_t led_last_update = 0;
static bool     led_flash_on[4] = {false, false, false, false};

/* ---------- module-level motor state ---------- */

static int  motor_speed[4]   = {0, 0, 0, 0};
static int  motor_dir[4]     = {1, 1, 1, 1};  /* +1=FWD, -1=REV */

/* ---------- feed distance tracking state ---------- */

static int32_t  feed_counts[4]        = {0, 0, 0, 0};
static uint16_t prev_angle[4]         = {0, 0, 0, 0};
static bool     angle_initialized[4]  = {false, false, false, false};

/* ---------- AS5600 boot health state ---------- */

static int as5600_boot_status[4] = {0, 0, 0, 0};  /* cached at boot */

/* ---------- Interrupt-driven RX ring buffer ---------- */

#define IRQ_RX_BUF_SIZE 128
static volatile char    irq_rx_buf[IRQ_RX_BUF_SIZE];
static volatile uint8_t irq_rx_head = 0;  /* written by ISR */
static volatile uint8_t irq_rx_tail = 0;  /* read by main loop */

/* USART1 RX interrupt handler — buffers incoming bytes so they aren't
   lost during slow I2C operations in the main loop. */
extern "C" void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
extern "C" void USART1_IRQHandler(void) {
    if (USART1->STATR & USART_FLAG_RXNE) {
        char c = (char)(USART1->DATAR & 0xFF);
        uint8_t next = (irq_rx_head + 1) % IRQ_RX_BUF_SIZE;
        if (next != irq_rx_tail) {  /* drop on overflow */
            irq_rx_buf[irq_rx_head] = c;
            irq_rx_head = next;
        }
    }
    if (USART1->STATR & USART_FLAG_ORE) {
        (void)USART1->DATAR;  /* clear overrun */
    }
}

/* ---------- RX line buffer ---------- */

static char    rx_buf[UART_RX_BUF_SIZE];
static uint8_t rx_pos = 0;

/* ---------- low-level I/O ---------- */

static void usart2_send_char(char c) {
    while (!(USART1->STATR & USART_FLAG_TXE));
    USART1->DATAR = (uint8_t)c;
}

static void usart2_send_string(const char *s) {
    while (*s) {
        usart2_send_char(*s++);
    }
}

static int usart2_rx_available(void) {
    return (irq_rx_head != irq_rx_tail) ? 1 : 0;
}

static uint8_t usart2_rx_byte(void) {
    uint8_t c = (uint8_t)irq_rx_buf[irq_rx_tail];
    irq_rx_tail = (irq_rx_tail + 1) % IRQ_RX_BUF_SIZE;
    return c;
}

/* ---------- feed distance functions ---------- */

static void update_feed_distance(int ch) {
    if (MC_AS5600.magnet_stu[ch] == -1) return;
    uint16_t now = MC_AS5600.raw_angle[ch];
    if (!angle_initialized[ch]) {
        prev_angle[ch] = now;
        angle_initialized[ch] = true;
        return;
    }
    int32_t delta = (int32_t)now - (int32_t)prev_angle[ch];
    if (delta > 2048)  delta -= 4096;
    if (delta < -2048) delta += 4096;
    feed_counts[ch] -= delta;  /* negate: encoder direction is inverted */
    prev_angle[ch] = now;
}

/* Returns feed distance as integer tenths of mm (e.g. 1425 = 142.5mm) */
static int32_t get_feed_mm_x10(int ch) {
    return (int32_t)((feed_counts[ch] * (int32_t)(GEAR_CIRCUMFERENCE_MM * 10.0f)) / 4096);
}

/* ---------- AS5600 magnet status helpers ---------- */

static const char* mag_status_str(int stu) {
    switch (stu) {
        case 0:  return "ok";
        case 1:  return "low";
        case 2:  return "high";
        case -1: return "offline";
        default: return "unknown";
    }
}

static void send_boot_message(void) {
    char buf[80];
    for (int ch = 0; ch < 4; ch++) {
        as5600_boot_status[ch] = (int)MC_AS5600.magnet_stu[ch];
    }
    snprintf(buf, sizeof(buf), "BOOT mag0=%s mag1=%s mag2=%s mag3=%s\n",
        mag_status_str(as5600_boot_status[0]),
        mag_status_str(as5600_boot_status[1]),
        mag_status_str(as5600_boot_status[2]),
        mag_status_str(as5600_boot_status[3]));
    usart2_send_string(buf);
}

/* ---------- helpers ---------- */

/*
 * parse_channel: parse a single-digit channel number '0'-'3' from *s.
 * Returns 0-3 on success, -1 if *s is out of range.
 */
static int parse_channel(const char *s) {
    if (*s >= '0' && *s <= '3') return *s - '0';
    return -1;
}

/*
 * pct_to_pwm: convert 0-100 speed percentage to PWM counts (timer period=999).
 */
static int pct_to_pwm(int pct) {
    if (pct <= 0)   return 0;
    if (pct >= 100) return 999;
    return pct * 10;  /* 10 counts per percent; 100% = 1000 capped to 999 above */
}

/* ---------- STATUS response ---------- */

static bool motor_is_active(int ch);

/* Klipper-commanded feeding: assist (in use) or raw drive. */
static bool channel_commanded(int ch) {
    return (MC_libre_get_assist() == (uint8_t)ch) || MC_libre_get_raw((uint8_t)ch);
}

static void send_status_response(void) {
    /* Sensors are updated by Motion_control_run() in the main loop.
       Feed distance is accumulated every tick in uart_protocol_tick(). */
    char buf[384];
    int  pos = 0;

    pos += snprintf(buf + pos, (int)sizeof(buf) - pos, "STATUS ok");

    for (int ch = 0; ch < 4; ch++) {
        /* live magnet status (not cached boot status — may change while running) */
        const char *mag = mag_status_str((int)MC_AS5600.magnet_stu[ch]);

        /* direction string */
        const char *dir_s = (motor_dir[ch] >= 0) ? "FWD" : "REV";

        int32_t mm10 = get_feed_mm_x10(ch);
        int32_t mm_whole = mm10 / 10;
        int32_t mm_frac  = (mm10 < 0 ? -mm10 : mm10) % 10;

        pos += snprintf(buf + pos, (int)sizeof(buf) - pos,
            " ch=%d ins=%d fil=%d mot=%d spd=%d dir=%s mm=%ld.%ld mag=%s buf=%d drv=%d lat=%d",
            ch,
            filament_channel_inserted[ch] ? 1 : 0,
            (int)MC_ONLINE_key_stu[ch],
            channel_commanded(ch) ? 1 : 0,
            motor_speed[ch],
            dir_s,
            (long)mm_whole, (long)mm_frac,
            mag,
            (int)(MC_libre_pull_pct((uint8_t)ch) + 0.5f),
            motor_is_active(ch) ? 1 : 0,
            MC_libre_latched((uint8_t)ch) ? 1 : 0
        );
    }

    pos += snprintf(buf + pos, (int)sizeof(buf) - pos, "\n");
    usart2_send_string(buf);
}

/* ---------- RUN command ---------- */

static void cmd_run(const char *args) {
    int ch = parse_channel(args);
    if (ch < 0) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    /* Feed assist: the motion state machine drives this channel from the
       buffer position. Replaces any raw drive on it. */
    MC_libre_set_raw((uint8_t)ch, false, 0);
    MC_libre_set_assist((uint8_t)ch);

    char resp[32];
    snprintf(resp, sizeof(resp), "RUN ok ch=%d\n", ch);
    usart2_send_string(resp);
}

/* ---------- STOP command ---------- */

static void cmd_stop(const char *args) {
    int ch = parse_channel(args);
    if (ch < 0) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    MC_libre_set_raw((uint8_t)ch, false, 0);
    MC_libre_set_direct((uint8_t)ch, false, 0, 0);
    if (MC_libre_get_assist() == (uint8_t)ch)
        MC_libre_set_assist(0xFF);

    char resp[32];
    snprintf(resp, sizeof(resp), "STOP ok ch=%d\n", ch);
    usart2_send_string(resp);
}

/* ---------- RAW command ---------- */

static void cmd_raw(const char *args) {
    int ch = parse_channel(args);
    if (ch < 0) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    if (motor_speed[ch] == 0) motor_speed[ch] = 50;
    if (MC_libre_get_assist() == (uint8_t)ch)
        MC_libre_set_assist(0xFF);
    MC_libre_set_raw((uint8_t)ch, true, pct_to_pwm(motor_speed[ch]) * motor_dir[ch]);

    char resp[32];
    snprintf(resp, sizeof(resp), "RAW ok ch=%d\n", ch);
    usart2_send_string(resp);
}

/* ---------- SPEED command ---------- */

static void cmd_speed(const char *args) {
    /* args: "<ch> <pct>" e.g. "0 75" */
    int ch = parse_channel(args);
    if (ch < 0) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    /* skip past channel digit and expect a space */
    if (args[1] != ' ') {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    int pct = atoi(args + 2);
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;

    motor_speed[ch] = pct;

    /* SPEED/DIR only affect RAW drive; assist sets its own PWM. */
    if (MC_libre_get_raw((uint8_t)ch))
        MC_libre_set_raw((uint8_t)ch, true, pct_to_pwm(pct) * motor_dir[ch]);

    char resp[48];
    snprintf(resp, sizeof(resp), "SPEED ok ch=%d spd=%d\n", ch, pct);
    usart2_send_string(resp);
}

/* ---------- DIR command ---------- */

static void cmd_dir(const char *args) {
    /* args: "<ch> FWD" or "<ch> REV" */
    int ch = parse_channel(args);
    if (ch < 0) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    if (args[1] != ' ') {
        usart2_send_string("ERR invalid channel\n");
        return;
    }

    const char *dir_str = args + 2;
    int new_dir;
    const char *dir_name;

    if (strncmp(dir_str, "FWD", 3) == 0) {
        new_dir  =  1;
        dir_name = "FWD";
    } else if (strncmp(dir_str, "REV", 3) == 0) {
        new_dir  = -1;
        dir_name = "REV";
    } else {
        usart2_send_string("ERR invalid direction\n");
        return;
    }

    motor_dir[ch] = new_dir;

    if (MC_libre_get_raw((uint8_t)ch))
        MC_libre_set_raw((uint8_t)ch, true, pct_to_pwm(motor_speed[ch]) * motor_dir[ch]);

    char resp[48];
    snprintf(resp, sizeof(resp), "DIR ok ch=%d dir=%s\n", ch, dir_name);
    usart2_send_string(resp);
}

/* ---------- LED command ---------- */

/*
 * LED <target> <R> <G> <B>
 *   target: "sys" for SYS_RGB, or "0"-"3" for channel RGBOUT
 *   R, G, B: 0-255
 *
 * LED off           — turn all LEDs off
 * LED sys 255 0 0   — system LED red
 * LED 0 0 255 0     — channel 0 LED green
 */
static void cmd_led(const char *args) {
    /* LED off — clear everything */
    if (strncmp(args, "off", 3) == 0) {
        SYS_RGB.set_RGB(0, 0, 0, 0);
        SYS_RGB.updata();
        for (int i = 0; i < 4; i++) {
            RGBOUT[i].set_RGB(0, 0, 0, 0);
            RGBOUT[i].set_RGB(0, 0, 0, 1);
            RGBOUT[i].updata();
        }
        usart2_send_string("LED ok all off\n");
        return;
    }

    /* parse target */
    int ch = -1;
    const char *rest = args;
    if (strncmp(args, "sys", 3) == 0) {
        ch = -1; /* sentinel for SYS_RGB */
        rest = args + 3;
    } else if (args[0] >= '0' && args[0] <= '3') {
        ch = args[0] - '0';
        rest = args + 1;
    } else {
        usart2_send_string("ERR invalid LED target\n");
        return;
    }

    if (*rest != ' ') {
        usart2_send_string("ERR expected R G B\n");
        return;
    }
    rest++;

    /* parse R G B */
    int r = atoi(rest);
    while (*rest && *rest != ' ') rest++;
    if (*rest == ' ') rest++;
    int g = atoi(rest);
    while (*rest && *rest != ' ') rest++;
    if (*rest == ' ') rest++;
    int b = atoi(rest);

    if (r < 0) r = 0; if (r > 255) r = 255;
    if (g < 0) g = 0; if (g > 255) g = 255;
    if (b < 0) b = 0; if (b > 255) b = 255;

    if (ch < 0) {
        /* SYS_RGB — single LED */
        SYS_RGB.set_RGB((uint8_t)r, (uint8_t)g, (uint8_t)b, 0);
        SYS_RGB.updata();
    } else {
        /* Channel RGBOUT — 2 LEDs per channel, set both */
        RGBOUT[ch].set_RGB((uint8_t)r, (uint8_t)g, (uint8_t)b, 0);
        RGBOUT[ch].set_RGB((uint8_t)r, (uint8_t)g, (uint8_t)b, 1);
        RGBOUT[ch].updata();
    }

    char resp[48];
    if (ch < 0)
        snprintf(resp, sizeof(resp), "LED ok sys r=%d g=%d b=%d\n", r, g, b);
    else
        snprintf(resp, sizeof(resp), "LED ok ch=%d r=%d g=%d b=%d\n", ch, r, g, b);
    usart2_send_string(resp);
}

/* ---------- ENABLE command ---------- */

static void cmd_enable(const char *args) {
    (void)args;
    if (hw_enabled) {
        usart2_send_string("ENABLE ok already\n");
        return;
    }

    /* Init ADC (filament switches, buffer sensors) */
    ADC_DMA_init();
    ADC_DMA_wait_full();
    IWDG->CTLR = 0xAAAA;

    /* Buffer slider calibration: load it from flash if stored. The stock
       boot routine would otherwise start the interactive sweep, which waits
       for the user for minutes and blocks this handshake; that runs only on
       an explicit CALIBRATE. */
    cal_loaded = MC_PULL_calibration_load();
    IWDG->CTLR = 0xAAAA;

    /* Init motors and AS5600 sensors. Learns each motor's direction on
       first run (spins it for up to 2 s with 24V present). */
    Motion_control_init();
    IWDG->CTLR = 0xAAAA;

    /* Nothing in use until Klipper says so. */
    MC_libre_set_assist(0xFF);

    /* Snapshot AS5600 angles for feed distance tracking */
    for (int ch = 0; ch < 4; ch++) {
        prev_angle[ch] = MC_AS5600.raw_angle[ch];
        angle_initialized[ch] = true;
        feed_counts[ch] = 0;
    }

    hw_enabled = true;

    /* Set channel LEDs based on filament state: green=loaded, red=empty */
    for (int ch = 0; ch < 4; ch++)
        led_set_ch(ch, MC_ONLINE_key_stu[ch] ? 0 : 255,
                       MC_ONLINE_key_stu[ch] ? 255 : 0, 0);

    /* Report sensor status */
    char buf[128];
    snprintf(buf, sizeof(buf),
        "ENABLE ok fil=%d%d%d%d mag=%s/%s/%s/%s cal=%d\n",
        filament_channel_inserted[0] ? 1 : 0,
        filament_channel_inserted[1] ? 1 : 0,
        filament_channel_inserted[2] ? 1 : 0,
        filament_channel_inserted[3] ? 1 : 0,
        mag_status_str((int)MC_AS5600.magnet_stu[0]),
        mag_status_str((int)MC_AS5600.magnet_stu[1]),
        mag_status_str((int)MC_AS5600.magnet_stu[2]),
        mag_status_str((int)MC_AS5600.magnet_stu[3]),
        cal_loaded ? 1 : 0);
    usart2_send_string(buf);
}

/* ---------- CALIBRATE command ---------- */

/* Upstream's interactive slider calibration. Per channel with a buffer
   board: the LED blinks blue -> push the slider to one end and let it
   spring back; it blinks red -> push it to the other end and release.
   Untouched channels time out after 30 s each. Blocks the UART meanwhile.
   Wipes the NVM page first (the motor direction is relearned on the next
   ENABLE). */
static void cmd_calibrate(void) {
    MC_libre_set_assist(0xFF);
    for (int ch = 0; ch < 4; ch++) {
        MC_libre_set_raw((uint8_t)ch, false, 0);
        Motion_control_set_PWM((uint8_t)ch, 0);
        motor_speed[ch] = 0;
    }
    IWDG->CTLR = 0xAAAA;
    MC_PULL_calibration_clear();
    MC_PULL_calibration_boot();
    IWDG->CTLR = 0xAAAA;
    cal_loaded = MC_PULL_calibration_load();
    usart2_send_string(cal_loaded ? "CALIBRATE ok\n" : "CALIBRATE failed\n");
}

/* ---------- PWMRAW / PINS diagnostics ---------- */

static void cmd_pwmraw(const char *args) {
    int ch = parse_channel(args);
    if (ch < 0 || args[1] != ' ') {
        usart2_send_string("ERR usage: PWMRAW <ch> <a> <b> | PWMRAW <ch> off\n");
        return;
    }
    const char *p = args + 2;
    char resp[48];
    if (strncmp(p, "off", 3) == 0) {
        MC_libre_set_direct((uint8_t)ch, false, 0, 0);
        snprintf(resp, sizeof(resp), "PWMRAW ok ch=%d off\n", ch);
        usart2_send_string(resp);
        return;
    }
    char *end;
    long a = strtol(p, &end, 10);
    if (end == p) { usart2_send_string("ERR usage: PWMRAW <ch> <a> <b>\n"); return; }
    long b = strtol(end, &end, 10);
    if (a < 0) a = 0;
    if (a > 1000) a = 1000;
    if (b < 0) b = 0;
    if (b > 1000) b = 1000;
    if (MC_libre_get_assist() == (uint8_t)ch)
        MC_libre_set_assist(0xFF);
    MC_libre_set_direct((uint8_t)ch, true, (uint16_t)a, (uint16_t)b);
    snprintf(resp, sizeof(resp), "PWMRAW ok ch=%d a=%ld b=%ld\n", ch, a, b);
    usart2_send_string(resp);
}

/* H-bridge input pins per channel: side a (positive PWM), side b. */
static GPIO_TypeDef *const pin_port_a[4] = { GPIOB, GPIOB, GPIOB, GPIOA };
static const uint8_t       pin_num_a[4]  = { 8, 6, 4, 15 };
static GPIO_TypeDef *const pin_port_b[4] = { GPIOB, GPIOB, GPIOB, GPIOB };
static const uint8_t       pin_num_b[4]  = { 9, 7, 5, 3 };

static uint32_t pin_cfg(GPIO_TypeDef *port, uint8_t pin) {
    uint32_t r = (pin < 8) ? port->CFGLR : port->CFGHR;
    return (r >> ((pin & 7u) * 4u)) & 0xFu;
}

static void cmd_pins(void) {
    /* Sample both input registers many times; the share of samples with the
       pin high is the duty actually present on the pin. */
    uint32_t hi_a[4] = {0, 0, 0, 0}, hi_b[4] = {0, 0, 0, 0};
    const uint32_t N = 20000;
    for (uint32_t k = 0; k < N; k++) {
        const uint32_t ia = GPIOA->INDR, ib = GPIOB->INDR;
        for (int ch = 0; ch < 4; ch++) {
            const uint32_t va = (pin_port_a[ch] == GPIOA) ? ia : ib;
            const uint32_t vb = (pin_port_b[ch] == GPIOA) ? ia : ib;
            hi_a[ch] += (va >> pin_num_a[ch]) & 1u;
            hi_b[ch] += (vb >> pin_num_b[ch]) & 1u;
        }
        if ((k & 1023u) == 0u) IWDG->CTLR = 0xAAAA;
        for (volatile uint32_t d = 0; d < (k % 7u); d++) { }
    }

    const uint16_t cva[4] = { TIM4->CH3CVR, TIM4->CH1CVR, TIM3->CH1CVR, TIM2->CH1CVR };
    const uint16_t cvb[4] = { TIM4->CH4CVR, TIM4->CH2CVR, TIM3->CH2CVR, TIM2->CH2CVR };

    char buf[384];
    int pos = snprintf(buf, sizeof(buf), "PINS ok");
    for (int ch = 0; ch < 4; ch++) {
        pos += snprintf(buf + pos, sizeof(buf) - pos,
            " ch=%d cv=%u/%u duty=%lu/%lu cfg=%lX/%lX",
            ch, cva[ch], cvb[ch],
            (unsigned long)(hi_a[ch] * 1000u / N), (unsigned long)(hi_b[ch] * 1000u / N),
            (unsigned long)pin_cfg(pin_port_a[ch], pin_num_a[ch]),
            (unsigned long)pin_cfg(pin_port_b[ch], pin_num_b[ch]));
    }
    pos += snprintf(buf + pos, sizeof(buf) - pos,
        " pcfr1=%08lX t2=%04X/%04X/%04X/%u/%u t3=%04X/%04X/%04X/%u/%u t4=%04X/%04X/%04X/%04X/%u/%u\n",
        (unsigned long)AFIO->PCFR1,
        TIM2->CTLR1, TIM2->CCER, TIM2->CHCTLR1, TIM2->ATRLR, TIM2->PSC,
        TIM3->CTLR1, TIM3->CCER, TIM3->CHCTLR1, TIM3->ATRLR, TIM3->PSC,
        TIM4->CTLR1, TIM4->CCER, TIM4->CHCTLR1, TIM4->CHCTLR2, TIM4->ATRLR, TIM4->PSC);
    usart2_send_string(buf);
}

/* ---------- DISABLE command ---------- */

static void cmd_disable(const char *args) {
    (void)args;
    if (!hw_enabled) {
        usart2_send_string("DISABLE ok already\n");
        return;
    }

    /* Stop all motors */
    MC_libre_set_assist(0xFF);
    for (int ch = 0; ch < 4; ch++) {
        MC_libre_set_raw((uint8_t)ch, false, 0);
        MC_libre_set_direct((uint8_t)ch, false, 0, 0);
        Motion_control_set_PWM((uint8_t)ch, 0);
        motor_speed[ch] = 0;
    }

    hw_enabled = false;
    led_last_update = time_ticks32();

    usart2_send_string("DISABLE ok\n");
}

/* ---------- command dispatch ---------- */

static void dispatch_command(const char *line) {
    if (strncmp(line, "ENABLE", 6) == 0) {
        cmd_enable(line + 6);
    } else if (strncmp(line, "DISABLE", 7) == 0) {
        cmd_disable(line + 7);
    } else if (strncmp(line, "STATUS", 6) == 0) {
        send_status_response();
    } else if (strncmp(line, "PWMRAW ", 7) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_pwmraw(line + 7);
    } else if (strncmp(line, "PINS", 4) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_pins();
    } else if (strncmp(line, "CALIBRATE", 9) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_calibrate();
    } else if (strncmp(line, "RUN ", 4) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_run(line + 4);
    } else if (strncmp(line, "STOP ", 5) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_stop(line + 5);
    } else if (strncmp(line, "RAW ", 4) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_raw(line + 4);
    } else if (strncmp(line, "SPEED ", 6) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_speed(line + 6);
    } else if (strncmp(line, "DIR ", 4) == 0) {
        if (!hw_enabled) { usart2_send_string("ERR not enabled\n"); return; }
        cmd_dir(line + 4);
    } else if (strncmp(line, "LED ", 4) == 0) {
        cmd_led(line + 4);
    } else if (strncmp(line, "LED", 3) == 0 && line[3] == '\0') {
        usart2_send_string("ERR usage: LED <sys|0-3> <R> <G> <B> | LED off\n");
    } else {
        usart2_send_string("ERR unknown command\n");
    }
}

/* ---------- public API ---------- */

void uart_protocol_init(void) {
    GPIO_InitTypeDef  g = {0};
    USART_InitTypeDef u = {0};

    /* Brake the motors right away. Until ENABLE runs Motion_control_init()
       the H-bridge inputs would otherwise float, and a floating input can
       spin a motor after every reboot (opening the serial port reboots the
       MCU). Both inputs high = brake, the same state STOP leaves behind. */
    MC_PWM_init();
    for (uint8_t ch = 0; ch < 4; ch++) Motion_control_set_PWM(ch, 0);

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    /* PA9 = USART1_TX (alt function push-pull) */
    g.GPIO_Pin   = GPIO_Pin_9;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &g);

    /* PA10 = USART1_RX (input pull-up) */
    g.GPIO_Pin  = GPIO_Pin_10;
    g.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &g);

    /* PA12 = RS-485 DE — keep HIGH (TX mode) for now */
    g.GPIO_Pin   = GPIO_Pin_12;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &g);
    GPIOA->BSHR = GPIO_Pin_12;  /* DE HIGH = always transmit */

    /* 8N1 at UART_BAUD (default 115200) */
    u.USART_BaudRate            = UART_BAUD;
    u.USART_WordLength          = USART_WordLength_8b;
    u.USART_StopBits            = USART_StopBits_1;
    u.USART_Parity              = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &u);

    /* Enable USART1 RX interrupt for non-blocking receive */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    NVIC_InitTypeDef nvic = {0};
    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);

    rx_pos = 0;
    irq_rx_head = 0;
    irq_rx_tail = 0;

    /* Init feed distance tracking from AS5600 (already init'd by Motion_control_init) */
    for (int ch = 0; ch < 4; ch++) {
        prev_angle[ch] = MC_AS5600.raw_angle[ch];
        angle_initialized[ch] = true;
        feed_counts[ch] = 0;
    }

    send_boot_message();
}

/* Check if a motor channel is actually being driven (PWM != brake/stop).
   When PWM=0 (stop), both compare registers are set to 1000 (brake).
   When driving, one side has PWM < 1000 and other has 0. */
static bool motor_is_active(int ch) {
    uint16_t c1, c2;
    switch (ch) {
    case 3: c1 = TIM2->CH1CVR; c2 = TIM2->CH2CVR; break;
    case 2: c1 = TIM3->CH1CVR; c2 = TIM3->CH2CVR; break;
    case 1: c1 = TIM4->CH1CVR; c2 = TIM4->CH2CVR; break;
    case 0: c1 = TIM4->CH3CVR; c2 = TIM4->CH4CVR; break;
    default: return false;
    }
    /* Brake = both 1000, coast = both 0. Active = one side has PWM */
    return !((c1 >= 1000 && c2 >= 1000) || (c1 == 0 && c2 == 0));
}

void uart_protocol_tick(void) {
    IWDG->CTLR = 0xAAAA; /* Feed watchdog */

    /* Update LEDs:
     *   Not enabled: blink dim white once every 5 seconds
     *   Enabled, motor feeding: flash white (100ms on/off)
     *   Enabled, filament present: solid green
     *   Enabled, filament absent: solid red
     */
    const uint32_t now = time_ticks32();

    if (!hw_enabled) {
        /* Blink dim white once every 5 seconds (100ms pulse) */
        const uint32_t period = ms_to_ticks32(5000u);
        const uint32_t pulse  = ms_to_ticks32(100u);
        uint32_t elapsed = (uint32_t)(now - led_last_update);
        if (elapsed >= period) {
            led_last_update = now;
            elapsed = 0;
        }
        bool on = (elapsed < pulse);
        for (int ch = 0; ch < 4; ch++)
            led_set_ch(ch, on ? 32 : 0, on ? 32 : 0, on ? 32 : 0);
    } else {
        for (int ch = 0; ch < 4; ch++) {
            bool active = motor_is_active(ch);

            if (active) {
                /* Flash white while feeding (100ms toggle) */
                const uint32_t toggle = ms_to_ticks32(100u);
                uint32_t elapsed = (uint32_t)(now - led_last_update);
                if (elapsed >= toggle) {
                    led_last_update = now;
                    led_flash_on[ch] = !led_flash_on[ch];
                }
                led_set_ch(ch, led_flash_on[ch] ? 255 : 0,
                               led_flash_on[ch] ? 255 : 0,
                               led_flash_on[ch] ? 255 : 0);
            } else {
                /* Green = filament present, Red = empty */
                bool fil = (MC_ONLINE_key_stu[ch] != 0);
                led_set_ch(ch, fil ? 0 : 255, fil ? 255 : 0, 0);
            }

            update_feed_distance(ch);
        }
    }

    while (usart2_rx_available()) {
        char c = (char)usart2_rx_byte();

        if (c == '\n' || c == '\r') {
            if (rx_pos > 0) {
                rx_buf[rx_pos] = '\0';
                dispatch_command(rx_buf);
                rx_pos = 0;
            }
            continue;
        }

        if (rx_pos < UART_RX_BUF_SIZE - 1) {
            rx_buf[rx_pos++] = c;
        }
        /* else: overflow -- silently drop until newline */
    }
}
