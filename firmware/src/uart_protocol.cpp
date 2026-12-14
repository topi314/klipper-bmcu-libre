/*
 * uart_protocol.c — 8N1 ASCII command/response protocol on USART1 (PA9/PA10 → CH340 USB-C)
 *
 * Motor control goes through the upstream motion state machine, which runs
 * every main-loop pass and owns the PWM of every channel that has filament:
 *
 *   RUN <ch>   make <ch> the channel in use: the firmware's own pressure-
 *              controlled feed assist (on_use) feeds as fast as the toolhead
 *              pulls on the buffer. One channel per unit at a time.
 *   STOP <ch>  end feed assist or raw drive on <ch> (motor brakes).
 *   RAW <ch> [pct] [FEED|RETRACT] [FORCE]
 *              fixed speed (0-100 %, default 50) and direction (default
 *              FEED), bypassing the state machine; works on empty slots.
 *              FEED uses the learned motor direction. STOP ends it.
 *              FORCE also drives while the lane's encoder is offline.
 *   CALIBRATE  interactive buffer-slider sweep (LED-guided), stored in flash.
 *              ENABLE only loads a stored calibration and reports cal=0/1.
 *   CAL        read the stored calibration; CAL <ch> ... + CAL save restore
 *              one taken earlier (the Klipper plugin keeps a copy).
 *
 * Writing the PWM directly, as earlier versions did, is overwritten by the
 * state machine within one loop pass as soon as filament is present.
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
#include "Flash_saves.h"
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

/* ---------- STATUS response ---------- */

static bool motor_is_active(int ch);

/* Klipper-commanded drive: feed assist (in use) or raw. */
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

        int32_t mm10 = get_feed_mm_x10(ch);
        int32_t mm_whole = mm10 / 10;
        int32_t mm_frac  = (mm10 < 0 ? -mm10 : mm10) % 10;

        pos += snprintf(buf + pos, (int)sizeof(buf) - pos,
            " ch=%d ins=%d fil=%d mot=%d mm=%ld.%ld mag=%s buf=%d drv=%d lat=%d",
            ch,
            filament_channel_inserted[ch] ? 1 : 0,
            (int)MC_ONLINE_key_stu[ch],
            channel_commanded(ch) ? 1 : 0,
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
    if (MC_libre_get_assist() == (uint8_t)ch)
        MC_libre_set_assist(0xFF);

    char resp[32];
    snprintf(resp, sizeof(resp), "STOP ok ch=%d\n", ch);
    usart2_send_string(resp);
}

/* ---------- RAW command ---------- */

/* RAW <ch> [pct] [FEED|RETRACT] [FORCE] -- fixed-speed drive until STOP.
   FORCE drives even while the encoder is offline (module open). */
static void cmd_raw(const char *args) {
    int ch = parse_channel(args);
    if (ch < 0 || (args[1] != '\0' && args[1] != ' ')) {
        usart2_send_string("ERR invalid channel\n");
        return;
    }
    const char *p = args + 1;
    while (*p == ' ') p++;

    int pct = 50;
    if (*p >= '0' && *p <= '9') {
        pct = atoi(p);
        while (*p >= '0' && *p <= '9') p++;
        while (*p == ' ') p++;
    }
    if (pct > 100) pct = 100;

    int sign = 1;
    const char *dir_name = "FEED";
    if (strncmp(p, "RETRACT", 7) == 0) {
        sign = -1;
        dir_name = "RETRACT";
        p += 7;
    } else if (strncmp(p, "FEED", 4) == 0) {
        p += 4;
    }
    while (*p == ' ') p++;

    bool force = false;
    if (strncmp(p, "FORCE", 5) == 0) {
        force = true;
        p += 5;
        while (*p == ' ') p++;
    }
    if (*p != '\0') {
        usart2_send_string("ERR invalid direction\n");
        return;
    }

    if (MC_libre_get_assist() == (uint8_t)ch)
        MC_libre_set_assist(0xFF);
    MC_libre_set_raw((uint8_t)ch, true, sign * pct * 10, force);

    char resp[56];
    snprintf(resp, sizeof(resp), "RAW ok ch=%d spd=%d dir=%s%s\n", ch, pct, dir_name,
             force ? " force=1" : "");
    usart2_send_string(resp);
}

/* ---------- TUNE command ---------- */

/* TUNE                          -- report the feed-assist tuning
   TUNE <min> <max> <kick> <jam> -- set it: PWM 0-1000 just below the band,
   PWM at/below 50 % buffer (and cap), stall kick PWM, and the ms the buffer
   may stay below 40 % before the jam latch (0-60000). RAM only. */
static void cmd_tune(const char *args) {
    const char *p = args;
    while (*p == ' ') p++;
    if (*p != '\0') {
        long v[4];
        for (int i = 0; i < 4; i++) {
            char *end;
            v[i] = strtol(p, &end, 10);
            if (end == p) { usart2_send_string("ERR usage: TUNE <min> <max> <kick> <jam_ms>\n"); return; }
            p = end;
            while (*p == ' ') p++;
        }
        if (*p != '\0' || v[0] < 0 || v[0] > 1000 || v[1] < v[0] || v[1] > 1000 ||
            v[2] < 0 || v[2] > 1000 || v[3] < 0 || v[3] > 60000) {
            usart2_send_string("ERR TUNE out of range\n");
            return;
        }
        MC_libre_set_tune((int)v[0], (int)v[1], (int)v[2], (uint32_t)v[3]);
    }
    int mn, mx, kick;
    uint32_t jam;
    MC_libre_get_tune(&mn, &mx, &kick, &jam);
    char resp[64];
    snprintf(resp, sizeof(resp), "TUNE ok min=%d max=%d kick=%d jam=%lu\n",
             mn, mx, kick, (unsigned long)jam);
    usart2_send_string(resp);
}

/* ---------- FILL command ---------- */

/* FILL                       -- report the overpush levels
   FILL <fill_pct> <band_hi>  -- set them: once feed assist starts pushing
   it keeps pushing until the buffer reaches fill_pct (0-100; <= 52 turns
   overpush off), and it pulls filament back only above band_hi (60-100,
   >= fill_pct). RAM only. */
static void cmd_fill(const char *args) {
    const char *p = args;
    while (*p == ' ') p++;
    if (*p != '\0') {
        long v[2];
        for (int i = 0; i < 2; i++) {
            char *end;
            v[i] = strtol(p, &end, 10);
            if (end == p) { usart2_send_string("ERR usage: FILL <fill_pct> <band_hi_pct>\n"); return; }
            p = end;
            while (*p == ' ') p++;
        }
        if (*p != '\0' || v[0] < 0 || v[0] > 100 || v[1] < 60 || v[1] > 100 || v[1] < v[0]) {
            usart2_send_string("ERR FILL out of range\n");
            return;
        }
        MC_libre_set_fill((float)v[0], (float)v[1]);
    }
    float fill, band_hi;
    MC_libre_get_fill(&fill, &band_hi);
    char resp[48];
    snprintf(resp, sizeof(resp), "FILL ok fill=%d band_hi=%d\n",
             (int)(fill + 0.5f), (int)(band_hi + 0.5f));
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
    for (int ch = 0; ch < 4; ch++) MC_libre_set_raw((uint8_t)ch, false, 0);
    IWDG->CTLR = 0xAAAA;
    MC_PULL_calibration_clear();
    MC_PULL_calibration_boot();
    IWDG->CTLR = 0xAAAA;
    cal_loaded = MC_PULL_calibration_load();
    usart2_send_string(cal_loaded ? "CALIBRATE ok\n" : "CALIBRATE failed\n");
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
    for (int ch = 0; ch < 4; ch++) MC_libre_set_raw((uint8_t)ch, false, 0);

    hw_enabled = false;
    led_last_update = time_ticks32();

    usart2_send_string("DISABLE ok\n");
}

/* ---------- CAL command ---------- */

/* Copy of the slider calibration, so a host can keep it and put it back
   after a flash or a full erase wiped the NVM page. Floats travel as their
   IEEE-754 bit patterns in hex, so the round trip is exact.

   CAL                              -- 4x "CAL ch=N pol=P off=X min=X max=X",
                                       then "CAL end"; "CAL none" if nothing
                                       is stored
   CAL <ch> <pol> <off> <min> <max> -- stage one channel (pol 1 or -1)
   CAL save                         -- write all four staged channels to
                                       flash and apply them; "CAL saved" */
static float    cal_st_off[4], cal_st_min[4], cal_st_max[4];
static int8_t   cal_st_pol[4];
static uint8_t  cal_st_mask = 0;

static uint32_t f2u(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static float    u2f(uint32_t u) { float f; memcpy(&f, &u, 4); return f; }
static bool     f_ok(float f) { return (f == f) && f > -100.0f && f < 100.0f; }

/* "<ch> <pol> <off> <min> <max>": ch and pol decimal, the floats as hex bits. */
static bool cal_parse(const char *p, long *ch, long *pol, uint32_t u[3]) {
    char *end;
    *ch = strtol(p, &end, 10);
    if (end == p) return false;
    p = end;
    *pol = strtol(p, &end, 10);
    if (end == p) return false;
    p = end;
    for (int i = 0; i < 3; i++) {
        u[i] = (uint32_t)strtoul(p, &end, 16);
        if (end == p) return false;
        p = end;
    }
    while (*p == ' ') p++;
    return *p == '\0';
}

static void cmd_cal(const char *args) {
    const char *p = args;
    while (*p == ' ') p++;
    char resp[64];

    if (*p == '\0') {
        float offs[4], vmin[4], vmax[4];
        int8_t pol[4];
        if (!Flash_MC_PULL_cal_read(offs, vmin, vmax, pol)) {
            usart2_send_string("CAL none\n");
            return;
        }
        for (int ch = 0; ch < 4; ch++) {
            snprintf(resp, sizeof(resp), "CAL ch=%d pol=%d off=%08lx min=%08lx max=%08lx\n",
                     ch, (int)pol[ch], (unsigned long)f2u(offs[ch]),
                     (unsigned long)f2u(vmin[ch]), (unsigned long)f2u(vmax[ch]));
            usart2_send_string(resp);
        }
        usart2_send_string("CAL end\n");
        return;
    }

    if (strcmp(p, "save") == 0) {
        if (cal_st_mask != 0x0F) { usart2_send_string("ERR CAL stage all 4 channels first\n"); return; }
        IWDG->CTLR = 0xAAAA;
        if (!Flash_MC_PULL_cal_write_all(cal_st_off, cal_st_min, cal_st_max, cal_st_pol)) {
            usart2_send_string("ERR CAL flash write failed\n");
            return;
        }
        cal_st_mask = 0;
        if (hw_enabled) cal_loaded = MC_PULL_calibration_load();
        IWDG->CTLR = 0xAAAA;
        usart2_send_string("CAL saved\n");
        return;
    }

    long ch, pol;
    uint32_t u[3];
    if (!cal_parse(p, &ch, &pol, u)) {
        usart2_send_string("ERR usage: CAL | CAL <ch> <pol> <off> <min> <max> | CAL save\n");
        return;
    }
    const float off = u2f(u[0]), vmin = u2f(u[1]), vmax = u2f(u[2]);
    if (ch < 0 || ch > 3 || (pol != 1 && pol != -1) ||
        !f_ok(off) || !f_ok(vmin) || !f_ok(vmax) || !(vmax > vmin)) {
        usart2_send_string("ERR CAL out of range\n");
        return;
    }
    cal_st_off[ch] = off;
    cal_st_min[ch] = vmin;
    cal_st_max[ch] = vmax;
    cal_st_pol[ch] = (int8_t)pol;
    cal_st_mask |= (uint8_t)(1u << ch);
    snprintf(resp, sizeof(resp), "CAL staged ch=%ld\n", ch);
    usart2_send_string(resp);
}

/* ---------- command dispatch ---------- */

static void dispatch_command(const char *line) {
    if (strncmp(line, "ENABLE", 6) == 0) {
        cmd_enable(line + 6);
    } else if (strncmp(line, "DISABLE", 7) == 0) {
        cmd_disable(line + 7);
    } else if (strncmp(line, "STATUS", 6) == 0) {
        send_status_response();
    } else if (strncmp(line, "CAL", 3) == 0 && (line[3] == '\0' || line[3] == ' ')) {
        cmd_cal(line + 3);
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
    } else if (strncmp(line, "TUNE", 4) == 0 && (line[4] == '\0' || line[4] == ' ')) {
        cmd_tune(line + 4);
    } else if (strncmp(line, "FILL", 4) == 0 && (line[4] == '\0' || line[4] == ' ')) {
        cmd_fill(line + 4);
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
