/*
 * ld3320.h - LD3320 SPI version driver
 * Wiring: SCK→PG7 MISO→PB15 MOSI→PB14 CS→PA8 RST→PA0 IRQ→PG6
 */
#ifndef LD3320_H__
#define LD3320_H__
#include <rtthread.h>
#include <board.h>

int  ld3320_init(void);
int  ld3320_poll(void);
void ld3320_restart(void);

/* ── Speed commands (Smart / Voice modes) ── */
#define VOICE_ON      0  /* "kai ji"        */
#define VOICE_OFF     1  /* "guan ji"       */
#define VOICE_UP      2  /* "sheng dang" */
#define VOICE_DOWN    3  /* "jiang dang" */
#define VOICE_STOP    4  /* "ting zhi"      */
#define VOICE_GEAR1   5  /* "yi dang"   */
#define VOICE_GEAR2   6  /* "er dang"   */
#define VOICE_GEAR3   7  /* "san dang"  */

/* ── Mode entry (Global mode only) ── */
#define VOICE_TO_TEMP   8  /* "jin ru wen kong mo shi"  → Temp  */
#define VOICE_TO_MANUAL 9  /* "jin ru shou dong mo shi" → Manual */
#define VOICE_TO_SMART  10 /* "jin ru zhi neng mo shi"  → Smart  */
#define VOICE_TO_VOICE  11 /* "jin ru yu yin mo shi"    → Voice  */

/* ── Mode exit (sub-mode → Global) ── */
#define VOICE_EXIT_TEMP   12 /* "tui chu wen kong mo shi"  */
#define VOICE_EXIT_MANUAL 13 /* "tui chu shou dong mo shi" */
#define VOICE_EXIT_SMART  14 /* "tui chu zhi neng mo shi"  */
#define VOICE_EXIT_VOICE  15 /* "tui chu yu yin mo shi"    */

#define VOICE_CMD_COUNT 16
#define VOICE_CMD_NONE  0xFF
#endif
