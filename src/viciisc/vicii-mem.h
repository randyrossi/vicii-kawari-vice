/*
 * vicii-mem.h - Memory interface for the MOS6569 (VIC-II) emulation.
 *
 * Written by
 *  Ettore Perazzoli <ettore@comm2000.it>
 *  Andreas Boose <viceteam@t-online.de>
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA
 *  02111-1307  USA.
 *
 */

#ifndef VICE_VICII_MEM_H
#define VICE_VICII_MEM_H

#include "types.h"

extern unsigned char extraRegs[64];
extern unsigned char extraMem[65536];
extern unsigned char overlayMem[256];

/* Kawari capability registers and bits. These must match
   EXT_REG_CAP_* and CAP_*_BIT in the Kawari hdl/common.vh. */
#define EXT_REG_CAP_LO          0x87
#define EXT_REG_CAP_HI          0x88

/* CAP_LO */
#define CAP_RGB_BIT             0
#define CAP_DVI_BIT             1
#define CAP_COMP_BIT            2
#define CAP_CONFIG_RGB_BIT      3
#define CAP_CONFIG_LUMA_BIT     4
#define CAP_RESERVED            5 /* unused */
#define CAP_PERSIST_BIT         6
#define CAP_HIRES_BIT           7

/* CAP_HI */
#define CAP_COPROC_BIT          0
#define CAP_ENH_SPRITES_BIT     1

/* Set the capability registers according to the selected
   color mode (RGB or YUV) */
extern void vicii_kawari_set_capabilities(void);

/* Select Kawari color mode: 0 = RGB, 1 = YUV (luma/chroma) */
extern void vicii_kawari_set_color_mode(int yuv);

/* Nonzero while a DMA, fill, copy or blitter owns video RAM port A. */
extern int vicii_legacy_busy(void);
extern int vicii_enhanced_mc_char(void);
extern uint8_t vicii_extended_palette(int palette, int entry);
extern uint8_t vicii_sprite_enh(void);
extern void vicii_sprite_enh_reset(void);
extern void vicii_autoinc_reset(void);
extern uint8_t vicii_sprite_plane_fetch(int sprite, int plane, uint8_t pointer,
                                        uint8_t mc);

extern void vicii_store(uint16_t addr, uint8_t value);
extern void vicii_poke(uint16_t addr, uint8_t value);
extern uint8_t vicii_read(uint16_t addr);
extern uint8_t vicii_peek(uint16_t addr);
extern void vicii_mem_vbank_store(uint16_t addr, uint8_t value);
extern void vicii_mem_vbank_39xx_store(uint16_t addr, uint8_t value);
extern void vicii_mem_vbank_3fxx_store(uint16_t addr, uint8_t value);
extern void vicii_palette_store(uint16_t addr, uint8_t value);
extern uint8_t vicii_palette_read(uint16_t addr);
extern int vicii_extended_regs(void);
extern void viciidtv_update_colorram(void);


extern void set_flash_file_name(char* fname);
extern void set_fpga_flash_file_name(char* fname);
extern void handle_color_change(uint8_t reg, uint8_t value);
extern void do_copy(void);
extern void do_fill(void);
extern void do_flash(void);
extern void do_dma_xfer(void);
extern void do_blit(void);
#endif
