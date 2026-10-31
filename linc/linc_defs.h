/* linc_defs.h: LINC simulator definitions

   Copyright (c) 2025, Lars Brinkhoff

   Permission is hereby granted, free of charge, to any person obtaining a
   copy of this software and associated documentation files (the "Software"),
   to deal in the Software without restriction, including without limitation
   the rights to use, copy, modify, merge, publish, distribute, sublicense,
   and/or sell copies of the Software, and to permit persons to whom the
   Software is furnished to do so, subject to the following conditions:

   The above copyright notice and this permission notice shall be included in
   all copies or substantial portions of the Software.

   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
   LARS BRINKHOFF BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER
   IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN
   CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

   Except as contained in this notice, the name of Lars Brinkhoff shall not be
   used in advertising or otherwise to promote the sale, use or other dealings
   in this Software without prior written authorization from Lars Brinkhoff.

   17-Sept-25    LB      New simulator.
*/

#ifndef LINC_DEFS_H_
#define LINC_DEFS_H_  0

#include "sim_defs.h"
#include "sim_video.h"

#ifdef HAVE_LIBSDL
#define LINC_USE_AUDIO  1
#endif

#define STOP_STOP       1
#define STOP_HALT       2
#define STOP_STEP       3
#define STOP_EXAM       4
#define STOP_IBKPT      5
#define STOP_RBKPT      6
#define STOP_WBKPT      7

#define WMASK  07777  /* Full word. */
#define HMASK  04000  /* H bit; half word select. */
#define AMASK  03777  /* Full memory address. */
#define XMASK  01777  /* X part; low memory address. */
#define DMASK  00777  /* Display coordinate. */
#define TMASK  00777  /* Tape block. */
#define LMASK  07700  /* Left half word. */
#define RMASK  00077  /* Right half word; character. */
#define IMASK  00020  /* Index bit. */
#define UMASK  00010  /* Tape unit bit. */
#define BMASK  00017  /* Beta; index register. */

extern t_stat stop_reason;

#define MAXMEM  32768
extern uint16 memsize;

#define CPU_DEV_V_MODEL     (DEV_V_UF + 0)
#define CPU_DEV_MODEL       (1 << CPU_DEV_V_MODEL)
#define CPU_DEV_CLASSIC     (0 << CPU_DEV_V_MODEL)
#define CPU_DEV_MICRO_LINC  (1 << CPU_DEV_V_MODEL)

#define CLASSIC_LINC  ((cpu_dev.flags & CPU_DEV_MODEL) == CPU_DEV_CLASSIC)
#define MICRO_LINC    ((cpu_dev.flags & CPU_DEV_MODEL) == CPU_DEV_MICRO_LINC)

/* The CRT device refresh rate in milliseconds.  The MUS device has to
   know this to throttle the CPU cycle rate in a way that doesn't
   impede the CRT refresh. */
#define CRT_REFRESH_MS  50

extern REG cpu_reg[];
extern uint16 M[];

extern t_stat crt_svc_stat;

extern DEVICE cpu_dev;
extern DEVICE crt_dev;
extern DEVICE dpy_dev;
extern DEVICE gong_dev;
extern DEVICE kbd_dev;
#ifdef LINC_USE_AUDIO
extern DEVICE mus_dev;
#endif
extern DEVICE panel_dev;
extern DEVICE sam_dev;
extern DEVICE tape_dev;
extern DEVICE tty_dev;

extern t_bool build_dev_tab(void);
extern t_stat cpu_do(void);
extern void dpy_dis(uint16 h, uint16 x, uint16 y);
extern void dpy_dsc(uint16 x, uint16 y, uint16 z);
extern void crt_point(uint16 u, uint16 x, uint16 y);
extern void crt_toggle_fullscreen(VID_DISPLAY *vptr);
extern void kbd_event(SIM_KEY_EVENT *ev);
extern uint16 kbd_key(uint16 wait);
extern int kbd_struck(void);
extern void tape_op(void);
extern t_stat tape_metadata(FILE *, uint16 *, int16 *, int16 *);
extern void gong_chime(void);
extern void tty_output(UNIT *uptr);
extern void panel_send(uint8 item, uint16 value);
extern void panel_flush(void);
extern void cpu_update_panel(void);
extern void cpu_reset_panel(void);

#ifdef LINC_USE_AUDIO
extern void mus_sample(uint16 A, uint16 S, uint16 Z, int32 cycles);
extern void mus_chime(void);
#endif

#endif /* LINC_DEFS_H_ */
