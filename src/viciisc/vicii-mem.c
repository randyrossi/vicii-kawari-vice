/*
 * vicii-mem.c - Memory interface for the MOS6569 (VIC-II) emulation.
 *
 * Written by
 *  Ettore Perazzoli <ettore@comm2000.it>
 *  Andreas Boose <viceteam@t-online.de>
 *  Daniel Kahlin <daniel@kahlin.net>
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

#include "vice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "debug.h"
#include "types.h"
#include "mem.h"
#include "vicii-chip-model.h"
#include "vicii-color.h"
#include "vicii-draw-cycle.h"
#include "vicii-fetch.h"
#include "vicii-irq.h"
#include "vicii-resources.h"
#include "vicii-coproc.h"
#include "vicii-mem.h"
#include "vicii.h"
#include "viciitypes.h"

static char* flash_file_name = NULL;
static char* fpga_flash_file_name = NULL;
static int extra_regs_activated = 0;
static int extra_regs_activation_counter = 0;
static int flash_reg_activated = 0;
static int flash_reg_activated_counter = 0;
static int flash_tick_count = 0;
static int flash_byte_count = 0;
static int flash_busy = 0;
static int flash_op = 0;
static int flash_verify_error = 0;
static uint8_t flash_page[4096];
uint8_t extraRegs[64];
uint8_t extraMem[65536];
uint8_t overlayMem[256];
static unsigned char u_op_1_hi;
static unsigned char u_op_1_lo;
static unsigned char u_op_2_hi;
static unsigned char u_op_2_lo;
static unsigned char divzero;
static unsigned short u1;
static unsigned short u2;
static signed short s1;
static signed short s2;
static unsigned short uquotient;
static unsigned short uremain;
static signed short squotient;
static signed short sremain;
static unsigned long uresult;
static signed long sresult;
static uint8_t pixels_per_byte = 2;

static uint8_t blit_flags;
static uint8_t blit_done = 1;
static uint16_t blit_width;
static uint16_t blit_height;
static uint16_t blit_src_ptr;
static uint8_t blit_src_x;
static uint8_t blit_src_stride;
static uint16_t blit_dst_ptr;
static uint8_t blit_dst_x;
static uint8_t blit_dst_stride;
static uint8_t blit_state;
static uint8_t blit_init;

static uint16_t blit_src_cur;
static uint16_t blit_dst_cur;
static uint8_t blit_d;
static uint8_t blit_s;
static uint8_t blit_o;
static uint16_t blit_dst_pos;
static uint16_t blit_src_pos;
static uint16_t blit_line;
static uint8_t blit_dst_align;
static uint8_t blit_src_align;
static uint8_t blit_src_avail;
static uint8_t blit_dst_avail;
static uint8_t blit_out_avail;
static uint16_t blit_pixels_written;
static uint16_t blit_tmp_addr;

static uint8_t dma_op = 0;

/* Nonzero while any legacy video RAM port A engine is running. Mirrors
   legacy_busy in hdl/videoram_cpu.v: the four done flags there are the
   equivalents of dma_op and blit_done here. */
int vicii_legacy_busy(void)
{
    return (dma_op != 0) || !blit_done;
}

/* Defined further down; needed by the overlay routing below. */
static void handle_eeprom_save(int reg, int value);
void handle_color_change(uint8_t reg, uint8_t value);

/* The co-processor control registers live in the overlay address range but
   are real registers, not overlay RAM, so they are routed here instead of
   into overlayMem. Matches the EXT_REG_CPU_* cases in registers_ram.vi. */
#define VICII_COPROC_REG_LO 0x20
#define VICII_COPROC_REG_HI 0x2b

static int coproc_is_reg(int idx)
{
    return idx >= VICII_COPROC_REG_LO && idx <= VICII_COPROC_REG_HI;
}

/* Extended palette indices (EXT_REG_EXTENDED_PALETTE_START..END, since
   1.20). Like the co-processor registers these live in the overlay address
   range but are real registers: they reset to 0 and are never persisted.
   Byte n holds bits [n*8 +: 8] of the 128 bit extended_palettes reg in
   registers_ram.vi, so palette p (0-7) entry e (0-3) is the nibble at bit
   offset p*16 + e*4. */
#define VICII_EXT_PALETTE_REG_LO 0xd0
#define VICII_EXT_PALETTE_REG_HI 0xdf

static uint8_t extended_palettes[16];

static int ext_palette_is_reg(int idx)
{
    return idx >= VICII_EXT_PALETTE_REG_LO && idx <= VICII_EXT_PALETTE_REG_HI;
}

/* Nonzero when the enhanced legacy multicolor char mode is selected: extra
   regs activated, hires disabled and the hires mode bits == 111 (which are
   the legacy enhanced mode bits when hires is disabled). See
   pixel_sequencer.v. */
int vicii_enhanced_mc_char(void)
{
    return extra_regs_activated && !vicii.hires_enabled &&
           vicii.hires_mode == 0b111;
}

/* Color index for palette (0-7), entry (0-3) */
uint8_t vicii_extended_palette(int palette, int entry)
{
    return (extended_palettes[(palette & 7) * 2 + ((entry >> 1) & 1)]
            >> ((entry & 1) * 4)) & 0xf;
}

/* Enhanced sprite enable (EXT_REG_SPRITE_ENH, since 1.21). One bit per
   sprite. Like the registers above this lives in the overlay address range
   but is a real register: it resets to 0, is never persisted and can only
   be written while the extra regs are activated. Matches registers_ram.vi
   and registers_common.vi. */
#define VICII_SPRITE_ENH_REG 0xe0

/* Per sprite base for the extra bitplanes (EXT_REG_SPRITE_ENH_BASE0-7 and
   EXT_REG_SPRITE_ENH_BASE_MSB). 9 bits per sprite: the low 8 bits in one
   register per sprite and bit 8 of all sprites in the MSB register. Same
   rules as the enable register. */
#define VICII_SPRITE_ENH_BASE_MSB_REG 0xe1
#define VICII_SPRITE_ENH_BASE0_REG 0xe8
#define VICII_SPRITE_ENH_BASE7_REG 0xef

static uint8_t sprite_enh_en;
static uint16_t sprite_enh_base[8];

/* Mask of sprites that are enhanced. The enable bits have no effect unless
   the extra regs are activated (sprite_enh in vicii.v). */
uint8_t vicii_sprite_enh(void)
{
    return extra_regs_activated ? sprite_enh_en : 0;
}

/* CPU reset */
void vicii_sprite_enh_reset(void)
{
    sprite_enh_en = 0;
    memset(sprite_enh_base, 0, sizeof(sprite_enh_base));
}

/* One byte of plane 1 or 2 for an enhanced sprite. The sprite's 9 bit base
   plus its legacy sprite pointer (9 bit sum, carry dropped) selects a 128
   byte block of video memory: plane 1 is the first 64 bytes and plane 2
   the last 64. Matches hires_addressgen.v. */
uint8_t vicii_sprite_plane_fetch(int sprite, int plane, uint8_t pointer,
                                 uint8_t mc)
{
    unsigned int blk = (sprite_enh_base[sprite & 7] + pointer) & 0x1ff;

    return extraMem[(blk << 7) + (plane == 2 ? 0x40 : 0) + (mc & 0x3f)];
}

static void overlay_write(int idx, uint8_t value)
{
    if (idx == VICII_SPRITE_ENH_REG) {
        if (extra_regs_activated) {
            sprite_enh_en = value;
        }
        return;
    }
    if (idx >= VICII_SPRITE_ENH_BASE0_REG
        && idx <= VICII_SPRITE_ENH_BASE7_REG) {
        if (extra_regs_activated) {
            int n = idx - VICII_SPRITE_ENH_BASE0_REG;
            sprite_enh_base[n] = (sprite_enh_base[n] & 0x100) | value;
        }
        return;
    }
    if (idx == VICII_SPRITE_ENH_BASE_MSB_REG) {
        if (extra_regs_activated) {
            int n;
            for (n = 0; n < 8; n++) {
                sprite_enh_base[n] = (sprite_enh_base[n] & 0xff)
                                     | (((value >> n) & 1) << 8);
            }
        }
        return;
    }
    if (coproc_is_reg(idx)) {
        vicii_coproc_write_reg(idx, value);
        return;
    }
    if (ext_palette_is_reg(idx)) {
        extended_palettes[idx - VICII_EXT_PALETTE_REG_LO] = value;
        return;
    }
    overlayMem[idx] = value;
    handle_color_change(idx, value);
    handle_eeprom_save(idx, value);
}

static uint8_t overlay_read(int idx)
{
    if (idx == VICII_SPRITE_ENH_REG) {
        return sprite_enh_en;
    }
    if (idx >= VICII_SPRITE_ENH_BASE0_REG
        && idx <= VICII_SPRITE_ENH_BASE7_REG) {
        return sprite_enh_base[idx - VICII_SPRITE_ENH_BASE0_REG] & 0xff;
    }
    if (idx == VICII_SPRITE_ENH_BASE_MSB_REG) {
        uint8_t v = 0;
        int n;
        for (n = 0; n < 8; n++) {
            v |= ((sprite_enh_base[n] >> 8) & 1) << n;
        }
        return v;
    }
    if (coproc_is_reg(idx)) {
        return vicii_coproc_read_reg(idx);
    }
    if (ext_palette_is_reg(idx)) {
        return extended_palettes[idx - VICII_EXT_PALETTE_REG_LO];
    }
    return overlayMem[idx];
}

static int copy_idx;
static uint16_t copy_num;
static uint16_t copy_dest;
static uint16_t copy_src;
static uint16_t fill_start;
static uint16_t fill_num;
static uint8_t fill_b;
static uint16_t fill_idx;

static uint16_t flash_bulk_vmem_addr;
static uint32_t flash_bulk_flash_addr;

static void handle_eeprom_save(int reg, int value);
static uint8_t read_vram(uint16_t addr) { return extraMem[addr]; }
static void write_vram(uint16_t addr, uint8_t value) { extraMem[addr] = value; }

#define FLASH_BULK_OP 128
#define FLASH_BULK_WRITE 1
#define FLASH_BULK_READ  2

/* ---- BEGIN SPI FLASH EMULATION ---- */

// Emulation of the two SPI devices the 6510 can talk to when it bit
// bangs SPI_REG (bit 8 low):
//
//    W25Q16JV (2MB) flash that holds the FPGA bitstreams. The backing
//    store is the same file the bulk flash operations use
//    (fpga_flash_file_name).
//
//    M95160-D (2KB) EEPROM that holds the saved settings. See the
//    EEPROM section further down for its backing store.
//
// SPI_REG write bits when bit 8 is low:
//    bit 1 (1) : flash select (active low)
//    bit 2 (2) : clock
//    bit 3 (4) : data out (to device DI)
//    bit 4 (8) : eeprom select (active low)
//
// Clock and data lines are shared. Bits 1 and 4 pick the device. A
// device samples DI on the rising edge of the clock and shifts the
// next bit onto DO on the falling edge (works for SPI modes 0 and 3).

#define SPI_FLASH_SIZE        0x200000
#define SPI_FLASH_ADDR_MASK   (SPI_FLASH_SIZE - 1)
#define SPI_FLASH_PAGE_SIZE   256
#define SPI_FLASH_SECTOR_SIZE 4096
#define SPI_FLASH_MID         0xef  // Winbond
#define SPI_FLASH_DID         0x14  // W25Q16
#define SPI_FLASH_JEDEC_TYPE  0x40
#define SPI_FLASH_JEDEC_CAP   0x15

#define SPI_FLASH_SEL  1
#define SPI_CLK        2
#define SPI_DATA       4
#define SPI_EEPROM_SEL 8

// What SPI_REG bit 1 reads back when no device is driving its output.
#define SPI_DO_IDLE 0

// Line level state of one device on the SPI bus. The device specific
// code only sees whole bytes (byte_in) and the end of a transaction
// (deselect), and queues bytes to send with spi_dev_set_out().
typedef struct spi_dev_s {
   int sel;                         // select line, high = not selected
   uint8_t in_shift;                // bits clocked in so far
   int in_bits;                     // num bits in in_shift
   uint8_t out_shift;               // byte being clocked out
   int out_active;                  // device is driving DO
   int out;                         // DO line of the device
   void (*byte_in)(uint8_t value);  // a complete byte was clocked in
   void (*deselect)(void);          // select line went high
} spi_dev_t;

static void spi_flash_byte_in(uint8_t value);
static void spi_flash_deselect(void);
static void spi_eeprom_byte_in(uint8_t value);
static void spi_eeprom_deselect(void);

static spi_dev_t spi_flash_dev =
   { 1, 0, 0, 0, 0, SPI_DO_IDLE, spi_flash_byte_in, spi_flash_deselect };
static spi_dev_t spi_eeprom_dev =
   { 1, 0, 0, 0, 0, SPI_DO_IDLE, spi_eeprom_byte_in, spi_eeprom_deselect };
static int spi_clk = 1;             // shared clock line

static void spi_dev_set_out(spi_dev_t *dev, uint8_t value) {
   dev->out_shift = value;
   dev->out_active = 1;
}

#define SPI_CMD_WRITE          0x02
#define SPI_CMD_READ           0x03
#define SPI_CMD_WRITE_DISABLE  0x04
#define SPI_CMD_READ_STATUS    0x05
#define SPI_CMD_WRITE_ENABLE   0x06
#define SPI_CMD_BLOCK_ERASE_4K 0x20
#define SPI_CMD_ENABLE_RESET   0x66
#define SPI_CMD_DEVICE_ID      0x90
#define SPI_CMD_RESET          0x99
#define SPI_CMD_JEDEC_ID       0x9f
#define SPI_CMD_NONE           -1
#define SPI_CMD_IGNORED        -2

#define SPI_STATUS_BUSY 1
#define SPI_STATUS_WEL  2

// How long the device reports BUSY after a program/erase, in do_flash()
// ticks (4 per cpu cycle). Typical datasheet times : 0.4ms page program,
// 45ms sector erase.
#define SPI_PROGRAM_BUSY_TICKS 1600
#define SPI_ERASE_BUSY_TICKS   180000

static int spi_cmd = SPI_CMD_NONE;  // instruction for this transaction
static int spi_arg_count;           // num bytes received after instruction
static uint32_t spi_addr;
static uint8_t spi_page_buf[SPI_FLASH_PAGE_SIZE];
static int spi_page_count;          // num data bytes received for WRITE
static int spi_wel;                 // write enable latch
static int spi_reset_enabled;       // previous instruction was ENABLE_RESET
static int spi_busy_ticks;          // > 0 while program/erase in progress

// Open the fpga flash image for read/write, creating an erased image
// if there isn't one yet. Returns NULL if we have nothing to work with.
static FILE* fpga_flash_open(void) {
   static int warned = 0;
   FILE *fp = NULL;
   if (fpga_flash_file_name) {
      fp = fopen(fpga_flash_file_name, "r+b");
      if (fp == NULL) {
         fp = fopen(fpga_flash_file_name, "w+b");
         if (fp != NULL) {
            for (int i = 0; i < SPI_FLASH_SIZE; i++) {
               fputc(0xff, fp);
            }
            fflush(fp);
         }
      }
   }
   if (fp == NULL && !warned) {
      printf ("WARNING: Can't open kawari fpga flash file\n");
      warned = 1;
   }
   return fp;
}

// Read len bytes at addr. Anything we can't get reads as erased.
static void spi_flash_file_read(uint32_t addr, uint8_t *buf, int len) {
   FILE *fp = fpga_flash_open();
   memset(buf, 0xff, len);
   if (fp != NULL) {
      if (fseek(fp, addr, SEEK_SET) == 0) {
         size_t got = fread(buf, 1, len, fp);
         if (got < (size_t)len) {
            memset(buf + got, 0xff, len - got);
         }
      }
      fclose(fp);
   }
}

static void spi_flash_file_write(uint32_t addr, uint8_t *buf, int len) {
   FILE *fp = fpga_flash_open();
   if (fp != NULL) {
      if (fseek(fp, addr, SEEK_SET) == 0) {
         fwrite(buf, 1, len, fp);
      }
      fclose(fp);
   }
}

static uint8_t spi_flash_status(void) {
   return (spi_busy_ticks > 0 ? SPI_STATUS_BUSY : 0) |
          (spi_wel ? SPI_STATUS_WEL : 0);
}

static void spi_flash_set_out(uint8_t value) {
   spi_dev_set_out(&spi_flash_dev, value);
}

static uint8_t spi_flash_read_byte(void) {
   uint8_t value;
   spi_flash_file_read(spi_addr, &value, 1);
   spi_addr = (spi_addr + 1) & SPI_FLASH_ADDR_MASK;
   return value;
}

// Called for every complete byte clocked into the device.
static void spi_flash_byte_in(uint8_t value) {
   if (spi_cmd == SPI_CMD_NONE) {
      // First byte is the instruction
      spi_cmd = value;
      spi_arg_count = 0;
      spi_addr = 0;
      spi_page_count = 0;

      // While a program/erase is in progress the device only responds
      // to read status and reset.
      if (spi_busy_ticks > 0 && value != SPI_CMD_READ_STATUS &&
             value != SPI_CMD_ENABLE_RESET && value != SPI_CMD_RESET) {
         spi_cmd = SPI_CMD_IGNORED;
         return;
      }

      switch (value) {
         case SPI_CMD_READ_STATUS:
            spi_flash_set_out(spi_flash_status());
            break;
         case SPI_CMD_JEDEC_ID:
            spi_flash_set_out(SPI_FLASH_MID);
            break;
         case SPI_CMD_WRITE:
            memset(spi_page_buf, 0xff, SPI_FLASH_PAGE_SIZE);
            break;
         case SPI_CMD_READ:
         case SPI_CMD_WRITE_DISABLE:
         case SPI_CMD_WRITE_ENABLE:
         case SPI_CMD_BLOCK_ERASE_4K:
         case SPI_CMD_ENABLE_RESET:
         case SPI_CMD_DEVICE_ID:
         case SPI_CMD_RESET:
            break;
         default:
            printf ("WARNING: SPI flash instruction 0x%02x not emulated!\n",
               value);
            spi_cmd = SPI_CMD_IGNORED;
            break;
      }
      return;
   }

   spi_arg_count++;

   switch (spi_cmd) {
      case SPI_CMD_READ:
         if (spi_arg_count <= 3) {
            spi_addr = ((spi_addr << 8) | value) & SPI_FLASH_ADDR_MASK;
         }
         // Once we have the address, every 8 clocks gets the next byte
         if (spi_arg_count >= 3) {
            spi_flash_set_out(spi_flash_read_byte());
         }
         break;
      case SPI_CMD_READ_STATUS:
         // Status repeats (and is live) for as long as it is clocked
         spi_flash_set_out(spi_flash_status());
         break;
      case SPI_CMD_WRITE:
         if (spi_arg_count <= 3) {
            spi_addr = ((spi_addr << 8) | value) & SPI_FLASH_ADDR_MASK;
         } else {
            // Data wraps around within the 256 byte page
            spi_page_buf[(spi_addr + spi_page_count) &
               (SPI_FLASH_PAGE_SIZE - 1)] = value;
            spi_page_count++;
         }
         break;
      case SPI_CMD_BLOCK_ERASE_4K:
         if (spi_arg_count <= 3) {
            spi_addr = ((spi_addr << 8) | value) & SPI_FLASH_ADDR_MASK;
         }
         break;
      case SPI_CMD_DEVICE_ID:
         if (spi_arg_count <= 3) {
            spi_addr = ((spi_addr << 8) | value) & SPI_FLASH_ADDR_MASK;
         }
         // Address 0 gives MID then DID, address 1 gives DID then MID
         if (spi_arg_count >= 3) {
            spi_flash_set_out(((spi_arg_count - 3 + spi_addr) & 1) ?
               SPI_FLASH_DID : SPI_FLASH_MID);
         }
         break;
      case SPI_CMD_JEDEC_ID:
         spi_flash_set_out(spi_arg_count == 1 ? SPI_FLASH_JEDEC_TYPE :
            spi_arg_count == 2 ? SPI_FLASH_JEDEC_CAP : 0);
         break;
      default:
         break;
   }
}

// Select line went high. Instructions that change the device are
// executed now, and only if select was raised on a byte boundary.
static void spi_flash_deselect(void) {
   int cmd = spi_flash_dev.in_bits == 0 ? spi_cmd : SPI_CMD_IGNORED;
   int reset_was_enabled = spi_reset_enabled;

   spi_reset_enabled = 0;

   switch (cmd) {
      case SPI_CMD_WRITE_ENABLE:
         if (spi_arg_count == 0) spi_wel = 1;
         break;
      case SPI_CMD_WRITE_DISABLE:
         if (spi_arg_count == 0) spi_wel = 0;
         break;
      case SPI_CMD_WRITE:
         if (spi_arg_count > 3) {
            if (!spi_wel) {
               printf ("WARNING: SPI flash WRITE without WRITE_ENABLE ignored\n");
            } else {
               // Programming can only change bits from 1 to 0
               uint8_t page[SPI_FLASH_PAGE_SIZE];
               uint32_t page_addr = spi_addr & ~(SPI_FLASH_PAGE_SIZE - 1);
               spi_flash_file_read(page_addr, page, SPI_FLASH_PAGE_SIZE);
               for (int i = 0; i < SPI_FLASH_PAGE_SIZE; i++) {
                  page[i] &= spi_page_buf[i];
               }
               spi_flash_file_write(page_addr, page, SPI_FLASH_PAGE_SIZE);
               spi_busy_ticks = SPI_PROGRAM_BUSY_TICKS;
            }
         }
         break;
      case SPI_CMD_BLOCK_ERASE_4K:
         if (spi_arg_count == 3) {
            if (!spi_wel) {
               printf ("WARNING: SPI flash ERASE without WRITE_ENABLE ignored\n");
            } else {
               uint8_t sector[SPI_FLASH_SECTOR_SIZE];
               memset(sector, 0xff, SPI_FLASH_SECTOR_SIZE);
               spi_flash_file_write(spi_addr & ~(SPI_FLASH_SECTOR_SIZE - 1),
                  sector, SPI_FLASH_SECTOR_SIZE);
               spi_busy_ticks = SPI_ERASE_BUSY_TICKS;
            }
         }
         break;
      case SPI_CMD_ENABLE_RESET:
         if (spi_arg_count == 0) spi_reset_enabled = 1;
         break;
      case SPI_CMD_RESET:
         // Only valid immediately after ENABLE_RESET
         if (spi_arg_count == 0 && reset_was_enabled) {
            spi_wel = 0;
            spi_busy_ticks = 0;
         }
         break;
      default:
         break;
   }

   spi_cmd = SPI_CMD_NONE;
}

/* ---- EEPROM ---- */

// M95160-D : 2048 bytes, 32 byte pages, 16 bit address, plus a lockable
// 32 byte identification page.
//
// The HDL keeps saved settings at EEPROM address {bank[1:0], reg[7:0]}.
// The emulator only has one bank and keeps it in the 256 byte config
// flash file (flash_file_name, kawari_flash.bin), indexed by register.
// So EEPROM addresses 0x000-0x0ff are read from / written to that file
// and a setting saved through the registers is the same byte the 6510
// sees when it bit bangs the EEPROM (and the other way around, after
// the next start). The rest of the device (0x100-0x7ff, identification
// page, lock and status register bits) only lives in memory and comes
// up erased every time the emulator starts.

#define SPI_EEPROM_SIZE        2048
#define SPI_EEPROM_ADDR_MASK   (SPI_EEPROM_SIZE - 1)
#define SPI_EEPROM_PAGE_SIZE   32
#define SPI_EEPROM_FILE_SIZE   256    // part backed by flash_file_name
#define SPI_EEPROM_ID_A10      0x400  // address bit that selects lock status
#define SPI_EEPROM_MF          0x20   // ST
#define SPI_EEPROM_FAMILY      0x00   // SPI
#define SPI_EEPROM_DENSITY     0x0b   // 16 Kbit

#define SPI_EEPROM_CMD_WRITE_STATUS  0x01
#define SPI_EEPROM_CMD_WRITE         0x02
#define SPI_EEPROM_CMD_READ          0x03
#define SPI_EEPROM_CMD_WRITE_DISABLE 0x04
#define SPI_EEPROM_CMD_READ_STATUS   0x05
#define SPI_EEPROM_CMD_WRITE_ENABLE  0x06
#define SPI_EEPROM_CMD_WRITE_ID      0x82  // lock id when a10 = 1
#define SPI_EEPROM_CMD_READ_ID       0x83  // read lock status when a10 = 1

// Status register bits kept by WRITE_STATUS : SRWD, BP1, BP0
#define SPI_EEPROM_STATUS_MASK 0x8c
#define SPI_EEPROM_STATUS_BP   0x0c

// Write cycle time in do_flash() ticks (4 per cpu cycle), about 4ms.
#define SPI_EEPROM_WRITE_BUSY_TICKS 16000

static int eeprom_initialized;
static uint8_t eeprom_mem[SPI_EEPROM_SIZE];  // only 0x100 and up is used
static uint8_t eeprom_id_page[SPI_EEPROM_PAGE_SIZE];
static int eeprom_id_locked;
static uint8_t eeprom_status;         // SRWD, BP1, BP0
static int eeprom_wel;                // write enable latch
static int eeprom_busy_ticks;         // > 0 while write in progress
static int eeprom_cmd = SPI_CMD_NONE; // instruction for this transaction
static int eeprom_arg_count;          // num bytes received after instruction
static uint32_t eeprom_addr;
static uint8_t eeprom_page_buf[SPI_EEPROM_PAGE_SIZE];
static uint32_t eeprom_page_mask;     // which page_buf bytes were received
static int eeprom_page_count;         // num data bytes received

static void spi_eeprom_init(void) {
   if (!eeprom_initialized) {
      memset(eeprom_mem, 0xff, SPI_EEPROM_SIZE);
      memset(eeprom_id_page, 0xff, SPI_EEPROM_PAGE_SIZE);
      eeprom_id_page[0] = SPI_EEPROM_MF;
      eeprom_id_page[1] = SPI_EEPROM_FAMILY;
      eeprom_id_page[2] = SPI_EEPROM_DENSITY;
      eeprom_initialized = 1;
   }
}

static uint8_t spi_eeprom_mem_read(uint32_t addr) {
   uint8_t value = 0xff;
   addr &= SPI_EEPROM_ADDR_MASK;
   if (addr >= SPI_EEPROM_FILE_SIZE) {
      return eeprom_mem[addr];
   }
   if (flash_file_name) {
      FILE *fp = fopen(flash_file_name, "rb");
      if (fp != NULL) {
         if (fseek(fp, addr, SEEK_SET) == 0) {
            int c = fgetc(fp);
            if (c != EOF) value = c;
         }
         fclose(fp);
      }
   }
   return value;
}

static void spi_eeprom_mem_write(uint32_t addr, uint8_t value) {
   addr &= SPI_EEPROM_ADDR_MASK;
   if (addr >= SPI_EEPROM_FILE_SIZE) {
      eeprom_mem[addr] = value;
   } else if (flash_file_name) {
      FILE *fp = fopen(flash_file_name, "r+b");
      if (fp != NULL) {
         if (fseek(fp, addr, SEEK_SET) == 0) {
            fputc(value, fp);
         }
         fclose(fp);
      }
   }
}

// Is addr write protected by the BP bits of the status register?
static int spi_eeprom_protected(uint32_t addr) {
   switch (eeprom_status & SPI_EEPROM_STATUS_BP) {
      case 0x04: // upper quarter
         return addr >= SPI_EEPROM_SIZE - SPI_EEPROM_SIZE / 4;
      case 0x08: // upper half
         return addr >= SPI_EEPROM_SIZE / 2;
      case 0x0c: // everything
         return 1;
      default:
         return 0;
   }
}

static uint8_t spi_eeprom_read_status(void) {
   return eeprom_status | (eeprom_busy_ticks > 0 ? SPI_STATUS_BUSY : 0) |
          (eeprom_wel ? SPI_STATUS_WEL : 0);
}

// Called for every complete byte clocked into the device.
static void spi_eeprom_byte_in(uint8_t value) {
   spi_eeprom_init();

   if (eeprom_cmd == SPI_CMD_NONE) {
      // First byte is the instruction
      eeprom_cmd = value;
      eeprom_arg_count = 0;
      eeprom_addr = 0;
      eeprom_page_count = 0;
      eeprom_page_mask = 0;

      // While a write is in progress the device only responds to
      // read status.
      if (eeprom_busy_ticks > 0 && value != SPI_EEPROM_CMD_READ_STATUS) {
         eeprom_cmd = SPI_CMD_IGNORED;
         return;
      }

      switch (value) {
         case SPI_EEPROM_CMD_READ_STATUS:
            spi_dev_set_out(&spi_eeprom_dev, spi_eeprom_read_status());
            break;
         case SPI_EEPROM_CMD_WRITE_STATUS:
         case SPI_EEPROM_CMD_WRITE:
         case SPI_EEPROM_CMD_READ:
         case SPI_EEPROM_CMD_WRITE_DISABLE:
         case SPI_EEPROM_CMD_WRITE_ENABLE:
         case SPI_EEPROM_CMD_WRITE_ID:
         case SPI_EEPROM_CMD_READ_ID:
            break;
         default:
            printf ("WARNING: SPI eeprom instruction 0x%02x not emulated!\n",
               value);
            eeprom_cmd = SPI_CMD_IGNORED;
            break;
      }
      return;
   }

   eeprom_arg_count++;

   switch (eeprom_cmd) {
      case SPI_EEPROM_CMD_READ_STATUS:
         // Status repeats (and is live) for as long as it is clocked
         spi_dev_set_out(&spi_eeprom_dev, spi_eeprom_read_status());
         break;
      case SPI_EEPROM_CMD_WRITE_STATUS:
         if (eeprom_arg_count == 1) {
            eeprom_page_buf[0] = value;
         }
         break;
      case SPI_EEPROM_CMD_READ:
         if (eeprom_arg_count <= 2) {
            eeprom_addr = (eeprom_addr << 8) | value;
         }
         // Once we have the address, every 8 clocks gets the next byte
         if (eeprom_arg_count >= 2) {
            spi_dev_set_out(&spi_eeprom_dev,
               spi_eeprom_mem_read(eeprom_addr));
            eeprom_addr = (eeprom_addr + 1) & SPI_EEPROM_ADDR_MASK;
         }
         break;
      case SPI_EEPROM_CMD_READ_ID:
         if (eeprom_arg_count <= 2) {
            eeprom_addr = (eeprom_addr << 8) | value;
         }
         if (eeprom_arg_count >= 2) {
            if (eeprom_addr & SPI_EEPROM_ID_A10) {
               // Lock status
               spi_dev_set_out(&spi_eeprom_dev, eeprom_id_locked ? 1 : 0);
            } else {
               int offset = (eeprom_addr + eeprom_arg_count - 2) &
                  (SPI_EEPROM_PAGE_SIZE - 1);
               spi_dev_set_out(&spi_eeprom_dev, eeprom_id_page[offset]);
            }
         }
         break;
      case SPI_EEPROM_CMD_WRITE:
      case SPI_EEPROM_CMD_WRITE_ID:
         if (eeprom_arg_count <= 2) {
            eeprom_addr = (eeprom_addr << 8) | value;
         } else {
            // Data wraps around within the 32 byte page
            int offset = (eeprom_addr + eeprom_page_count) &
               (SPI_EEPROM_PAGE_SIZE - 1);
            eeprom_page_buf[offset] = value;
            eeprom_page_mask |= 1u << offset;
            eeprom_page_count++;
         }
         break;
      default:
         break;
   }
}

// Select line went high. Instructions that change the device are
// executed now, and only if select was raised on a byte boundary.
static void spi_eeprom_deselect(void) {
   int cmd = spi_eeprom_dev.in_bits == 0 ? eeprom_cmd : SPI_CMD_IGNORED;

   switch (cmd) {
      case SPI_EEPROM_CMD_WRITE_ENABLE:
         if (eeprom_arg_count == 0) eeprom_wel = 1;
         break;
      case SPI_EEPROM_CMD_WRITE_DISABLE:
         if (eeprom_arg_count == 0) eeprom_wel = 0;
         break;
      case SPI_EEPROM_CMD_WRITE_STATUS:
         if (eeprom_arg_count == 1 && eeprom_wel) {
            eeprom_status = eeprom_page_buf[0] & SPI_EEPROM_STATUS_MASK;
            eeprom_busy_ticks = SPI_EEPROM_WRITE_BUSY_TICKS;
         }
         break;
      case SPI_EEPROM_CMD_WRITE:
         if (eeprom_page_count > 0) {
            uint32_t page_addr = eeprom_addr & SPI_EEPROM_ADDR_MASK &
               ~(SPI_EEPROM_PAGE_SIZE - 1);
            if (!eeprom_wel) {
               printf ("WARNING: SPI eeprom WRITE without WRITE_ENABLE ignored\n");
            } else if (spi_eeprom_protected(page_addr)) {
               printf ("WARNING: SPI eeprom WRITE to protected block ignored\n");
               eeprom_wel = 0;
            } else {
               for (int i = 0; i < SPI_EEPROM_PAGE_SIZE; i++) {
                  if (eeprom_page_mask & (1u << i)) {
                     spi_eeprom_mem_write(page_addr + i, eeprom_page_buf[i]);
                  }
               }
               eeprom_busy_ticks = SPI_EEPROM_WRITE_BUSY_TICKS;
            }
         }
         break;
      case SPI_EEPROM_CMD_WRITE_ID:
         if (eeprom_page_count > 0) {
            if (!eeprom_wel) {
               printf ("WARNING: SPI eeprom WRITE ID without WRITE_ENABLE ignored\n");
            } else if (eeprom_id_locked) {
               printf ("WARNING: SPI eeprom id page is locked, write ignored\n");
               eeprom_wel = 0;
            } else {
               if (eeprom_addr & SPI_EEPROM_ID_A10) {
                  // Lock id. Bit 2 of the data byte must be set.
                  if (eeprom_page_count == 1 &&
                         (eeprom_page_buf[eeprom_addr &
                            (SPI_EEPROM_PAGE_SIZE - 1)] & 2)) {
                     eeprom_id_locked = 1;
                  }
               } else {
                  for (int i = 0; i < SPI_EEPROM_PAGE_SIZE; i++) {
                     if (eeprom_page_mask & (1u << i)) {
                        eeprom_id_page[i] = eeprom_page_buf[i];
                     }
                  }
               }
               eeprom_busy_ticks = SPI_EEPROM_WRITE_BUSY_TICKS;
            }
         }
         break;
      default:
         break;
   }

   eeprom_cmd = SPI_CMD_NONE;
}

/* ---- SPI BUS ---- */

// One tick of do_flash()
static void spi_flash_tick(void) {
   if (spi_busy_ticks > 0) {
      spi_busy_ticks--;
      if (spi_busy_ticks == 0) {
         // Write enable latch clears when program/erase completes
         spi_wel = 0;
      }
   }
   if (eeprom_busy_ticks > 0) {
      eeprom_busy_ticks--;
      if (eeprom_busy_ticks == 0) {
         // Write enable latch clears when the write cycle completes
         eeprom_wel = 0;
      }
   }
}

// New line levels for one device.
static void spi_dev_set_lines(spi_dev_t *dev, int sel, int clk, int data) {
   if (sel) {
      if (!dev->sel) {
         dev->deselect();
         dev->in_bits = 0;
         dev->out_active = 0;
         dev->out = SPI_DO_IDLE;
      }
   } else if (dev->sel) {
      // Selected. Start of a new instruction.
      dev->in_bits = 0;
      dev->out_active = 0;
      dev->out = SPI_DO_IDLE;
   } else if (clk && !spi_clk) {
      // Rising edge, device samples its input
      dev->in_shift = (dev->in_shift << 1) | data;
      dev->in_bits++;
      if (dev->in_bits == 8) {
         dev->in_bits = 0;
         dev->byte_in(dev->in_shift);
      }
   } else if (!clk && spi_clk) {
      // Falling edge, device shifts out next bit
      if (dev->out_active) {
         dev->out = (dev->out_shift >> 7) & 1;
         dev->out_shift <<= 1;
      } else {
         dev->out = SPI_DO_IDLE;
      }
   }
   dev->sel = sel;
}

// The 6510 set the SPI lines directly through SPI_REG.
static void spi_set_lines(uint8_t value) {
   int clk = (value & SPI_CLK) ? 1 : 0;
   int data = (value & SPI_DATA) ? 1 : 0;

   spi_dev_set_lines(&spi_flash_dev, (value & SPI_FLASH_SEL) ? 1 : 0,
      clk, data);
   spi_dev_set_lines(&spi_eeprom_dev, (value & SPI_EEPROM_SEL) ? 1 : 0,
      clk, data);
   spi_clk = clk;
}

// SPI data in line (SPI_REG bit 1 on read). A device that is not
// selected leaves its output at SPI_DO_IDLE.
static int spi_get_data_in(void) {
   return spi_flash_dev.out | spi_eeprom_dev.out;
}

/* ---- END SPI FLASH EMULATION ---- */

/* Unused bits in VIC-II registers: these are always 1 when read.  */
static const uint8_t unused_bits_in_registers[0x40] =
{
    0x00 /* $D000 */, 0x00 /* $D001 */, 0x00 /* $D002 */, 0x00 /* $D003 */,
    0x00 /* $D004 */, 0x00 /* $D005 */, 0x00 /* $D006 */, 0x00 /* $D007 */,
    0x00 /* $D008 */, 0x00 /* $D009 */, 0x00 /* $D00A */, 0x00 /* $D00B */,
    0x00 /* $D00C */, 0x00 /* $D00D */, 0x00 /* $D00E */, 0x00 /* $D00F */,
    0x00 /* $D010 */, 0x00 /* $D011 */, 0x00 /* $D012 */, 0x00 /* $D013 */,
    0x00 /* $D014 */, 0x00 /* $D015 */, 0xc0 /* $D016 */, 0x00 /* $D017 */,
    0x01 /* $D018 */, 0x70 /* $D019 */, 0xf0 /* $D01A */, 0x00 /* $D01B */,
    0x00 /* $D01C */, 0x00 /* $D01D */, 0x00 /* $D01E */, 0x00 /* $D01F */,
    0xf0 /* $D020 */, 0xf0 /* $D021 */, 0xf0 /* $D022 */, 0xf0 /* $D023 */,
    0xf0 /* $D024 */, 0xf0 /* $D025 */, 0xf0 /* $D026 */, 0xf0 /* $D027 */,
    0xf0 /* $D028 */, 0xf0 /* $D029 */, 0xf0 /* $D02A */, 0xf0 /* $D02B */,
    0xf0 /* $D02C */, 0xf0 /* $D02D */, 0xf0 /* $D02E */, 0xff /* $D02F */,
    0xff /* $D030 */, 0xff /* $D031 */, 0xff /* $D032 */, 0xff /* $D033 */,
    0xff /* $D034 */, 0xff /* $D035 */, 0xff /* $D036 */, 0xff /* $D037 */,
    0xff /* $D038 */, 0xff /* $D039 */, 0xff /* $D03A */, 0xff /* $D03B */,
    0xff /* $D03C */, 0xff /* $D03D */, 0xff /* $D03E */, 0xff    /* $D03F */
};


/* FIXME plus60k/256k needs these for now */
inline static void vicii_local_store_vbank(uint16_t addr, uint8_t value)
{
    vicii.ram_base_phi2[addr] = value;
}

void vicii_mem_vbank_store(uint16_t addr, uint8_t value)
{
    vicii_local_store_vbank(addr, value);
}

void vicii_mem_vbank_39xx_store(uint16_t addr, uint8_t value)
{
    vicii_local_store_vbank(addr, value);
}

void vicii_mem_vbank_3fxx_store(uint16_t addr, uint8_t value)
{
    vicii_local_store_vbank(addr, value);
}


inline static void store_sprite_x_position_lsb(const uint16_t addr, uint8_t value)
{
    int n;

    if (value == vicii.regs[addr]) {
        return;
    }

    vicii.regs[addr] = value;
    n = addr >> 1;                /* Number of changed sprite.  */

    VICII_DEBUG_REGISTER(("Sprite #%d X position LSB: $%02X", n, value));

    vicii.sprite[n].x = (value | (vicii.regs[0x10] & (1 << n) ? 0x100 : 0));
}

inline static void store_sprite_y_position(const uint16_t addr, uint8_t value)
{
    vicii.regs[addr] = value;
}

static inline void store_sprite_x_position_msb(const uint16_t addr, uint8_t value)
{
    int i;
    uint8_t b;

    VICII_DEBUG_REGISTER(("Sprite X position MSBs: $%02X", value));

    if (value == vicii.regs[addr]) {
        return;
    }

    vicii.regs[addr] = value;

    /* Recalculate the sprite X coordinates.  */
    for (i = 0, b = 0x01; i < 8; b <<= 1, i++) {
        vicii.sprite[i].x = (vicii.regs[2 * i] | (value & b ? 0x100 : 0));
    }
}

inline static void update_raster_line(void)
{
    unsigned int new_line;

    new_line = vicii.regs[0x12];
    new_line |= (vicii.regs[0x11] & 0x80) << 1;

    vicii.raster_irq_line = new_line;

    VICII_DEBUG_REGISTER(("Raster interrupt line set to $%04X",
                          vicii.raster_irq_line));
}

inline static void d011_store(uint8_t value)
{
    VICII_DEBUG_REGISTER(("Control register: $%02X", value));
    VICII_DEBUG_REGISTER(("$D011 tricks at cycle %d, line $%04X, "
                          "value $%02X", vicii.raster_cycle, vicii.raster_line, value));

    vicii.ysmooth = value & 0x7;

    vicii.regs[0x11] = value;

    update_raster_line();
}

inline static void d012_store(uint8_t value)
{
    VICII_DEBUG_REGISTER(("Raster compare register: $%02X", value));

    if (value == vicii.regs[0x12]) {
        return;
    }

    vicii.regs[0x12] = value;

    update_raster_line();
}

inline static void d015_store(const uint8_t value)
{
    vicii.regs[0x15] = value;
}

inline static void d016_store(const uint8_t value)
{
    VICII_DEBUG_REGISTER(("Control register: $%02X", value));

    vicii.regs[0x16] = value;
}

inline static void d017_store(const uint8_t value)
{
    int i;
    uint8_t b;

    VICII_DEBUG_REGISTER(("Sprite Y Expand register: $%02X", value));

    if (value == vicii.regs[0x17]) {
        return;
    }

    for (i = 0, b = 0x01; i < 8; b <<= 1, i++) {
        if (!(value & b) && !vicii.sprite[i].exp_flop) {
            /* sprite crunch */
            /* if (cycle == VICII_PAL_CYCLE(15))) { */
            if (cycle_is_check_spr_crunch(vicii.cycle_flags)) {
                uint8_t mc = vicii.sprite[i].mc;
                uint8_t mcbase = vicii.sprite[i].mcbase;

                /* 0x2a = 0b101010
                   0x15 = 0b010101 */
                vicii.sprite[i].mc = (0x2a & (mcbase & mc)) | (0x15 & (mcbase | mc));

                /* mcbase is set from mc on the following vicii_cycle() call */
            }

            vicii.sprite[i].exp_flop = 1;
        }
    }

    vicii.regs[0x17] = value;
}

inline static void d018_store(const uint8_t value)
{
    VICII_DEBUG_REGISTER(("Memory register: $%02X", value));

    if (vicii.regs[0x18] == value) {
        return;
    }

    vicii.regs[0x18] = value;
}

inline static void d019_store(const uint8_t value)
{
    // Need to include dma irq for kawari
    vicii.irq_status &= ~((value & (extra_regs_activated ? 0x1f : 0xf)) | 0x80);
    vicii_irq_set_line();

    VICII_DEBUG_REGISTER(("IRQ flag register: $%02X", vicii.irq_status));
}

inline static void d01a_store(const uint8_t value)
{
    // Need to include dma irq for kawari
    vicii.regs[0x1a] = value & (extra_regs_activated ? 0x1f : 0xf);

    vicii_irq_set_line();

    VICII_DEBUG_REGISTER(("IRQ mask register: $%02X", vicii.regs[0x1a]));
}

inline static void d01b_store(const uint8_t value)
{
    VICII_DEBUG_REGISTER(("Sprite priority register: $%02X", value));

    vicii.regs[0x1b] = value;
}

inline static void d01c_store(const uint8_t value)
{
    VICII_DEBUG_REGISTER(("Sprite Multicolor Enable register: $%02X", value));

    vicii.regs[0x1c] = value;
}

inline static void d01d_store(const uint8_t value)
{
    VICII_DEBUG_REGISTER(("Sprite X Expand register: $%02X", value));

    vicii.regs[0x1d] = value;
}

inline static void collision_store(const uint16_t addr, const uint8_t value)
{
    VICII_DEBUG_REGISTER(("(collision register, Read Only)"));
}

inline static void color_reg_store(uint16_t addr, uint8_t value)
{
    vicii.regs[addr] = value;
    vicii.last_color_reg = (uint8_t)(addr);
    vicii.last_color_value = value;
}

inline static void d020_store(uint8_t value)
{
    VICII_DEBUG_REGISTER(("Border color register: $%02X", value));

    value &= 0x0f;

    color_reg_store(0x20, value);
}

inline static void d021_store(uint8_t value)
{
    VICII_DEBUG_REGISTER(("Background #0 color register: $%02X", value));

    value &= 0x0f;

    color_reg_store(0x21, value);
}

inline static void ext_background_store(uint16_t addr, uint8_t value)
{
    value &= 0x0f;

    VICII_DEBUG_REGISTER(("Background color #%d register: $%02X",
                          addr - 0x21, value));

    color_reg_store(addr, value);
}

inline static void d025_store(uint8_t value)
{
    value &= 0xf;

    VICII_DEBUG_REGISTER(("Sprite multicolor register #0: $%02X", value));

    color_reg_store(0x25, value);
}

inline static void d026_store(uint8_t value)
{
    value &= 0xf;

    VICII_DEBUG_REGISTER(("Sprite multicolor register #1: $%02X", value));

    color_reg_store(0x26, value);
}

inline static void sprite_color_store(uint16_t addr, uint8_t value)
{
    value &= 0xf;

    VICII_DEBUG_REGISTER(("Sprite #%d color register: $%02X",
                          addr - 0x27, value));

    color_reg_store(addr, value);
}

extern CLOCK maincpu_clk;

/* Kawari: auto increment/decrement of the two port pointers.

   This follows the HDL (registers_common.vi / registers_ram.vi), where the
   pointer does not move at the access itself. An access of a value register
   ($d03b or $d03e) raises a flag and the pointer is stepped once, a little
   later, at a check that runs at the end of every cycle:

     - a write is checked at the end of its own cycle, so the next cycle
       sees the stepped pointer
     - a read is checked at the end of the cycle after it, so an access in
       the very next cycle still sees the old pointer
     - a check steps the pointer once however many flags are up. A read
       followed directly by a write (the dummy read of sta (zp),y, or a
       read-modify-write instruction) is therefore one step, and the write
       lands on the address the read used.
     - the check steps the port that was accessed last, using the function
       bits of $d03f as they are at the time of the check

   Only block ram backed locations raise the flag: video memory and, with
   the overlay on, the RGB palette (0x40-0x7f) and the luma/phase/amplitude
   registers (0xa0-0xcf). The other overlay registers never move the
   pointer.

   The checks are applied lazily. Each access records when its check is due
   and autoinc_settle() applies whatever has come due before the next access
   of a Kawari register is handled. */

#define AUTOINC_MAX_PENDING 2

static CLOCK autoinc_due[AUTOINC_MAX_PENDING];
static int autoinc_num_pending = 0;
static int autoinc_port_selector = 0; /* 0 = port 1 ($d039), 1 = port 2 */

static void autoinc_step(void)
{
    int reg = autoinc_port_selector ? 0x3c : 0x39;
    int fl = autoinc_port_selector ? (extraRegs[0x3f] >> 2) & 3
                                   : extraRegs[0x3f] & 3;

    if (fl == 1) {
        extraRegs[reg] = (extraRegs[reg] + 1) & 0xff;
        if (extraRegs[reg] == 0x00) {
            extraRegs[reg + 1] = (extraRegs[reg + 1] + 1) & 0xff;
        }
    } else if (fl == 2) {
        extraRegs[reg] = (extraRegs[reg] - 1) & 0xff;
        if (extraRegs[reg] == 0xff) {
            extraRegs[reg + 1] = (extraRegs[reg + 1] - 1) & 0xff;
        }
    }
}

/* Apply every check that came due before the current cycle. Call this
   before handling any access of a Kawari register. */
static void autoinc_settle(void)
{
    int i, n = 0;

    if (autoinc_num_pending == 0) {
        return;
    }

    /* Entries are in ascending order of due time. A due time far in the
       future means the cpu clock was rebased; treat it as due. */
    for (i = 0; i < autoinc_num_pending; i++) {
        if (autoinc_due[i] < maincpu_clk
            || autoinc_due[i] > maincpu_clk + AUTOINC_MAX_PENDING) {
            autoinc_step();
        } else {
            autoinc_due[n++] = autoinc_due[i];
        }
    }
    autoinc_num_pending = n;
}

static void autoinc_schedule(CLOCK due)
{
    int i;

    for (i = 0; i < autoinc_num_pending; i++) {
        if (autoinc_due[i] == due) {
            return; /* one step per check */
        }
    }
    if (autoinc_num_pending < AUTOINC_MAX_PENDING) {
        autoinc_due[autoinc_num_pending++] = due;
    }
}

/* Does an access through a port at this overlay address raise the auto
   inc/dec flag? */
static int autoinc_overlay_reg(int idx)
{
    return (idx >= 0x40 && idx <= 0x7f) || (idx >= 0xa0 && idx <= 0xcf);
}

/* Note an access of a value register. port is 0 for $d03b, 1 for $d03e.
   moves is 0 if the location accessed does not raise the flag. */
static void autoinc_access(int port, int is_write, int moves)
{
    autoinc_port_selector = port;
    if (moves) {
        autoinc_schedule(is_write ? maincpu_clk : maincpu_clk + 1);
    }
}

void vicii_autoinc_reset(void)
{
    autoinc_num_pending = 0;
    autoinc_port_selector = 0;
}


static void handle_dma(int fl, int value) {
   if (fl == 3) {
        if (value == 1) { // block copy low to high
           dma_op = 1;
           copy_num = extraRegs[0x36]*256+extraRegs[0x35];
           copy_idx = 0;
           copy_dest = extraRegs[0x3a]*256+extraRegs[0x39];
           copy_src = extraRegs[0x3d]*256+extraRegs[0x3c];
        } else if (value == 2) { // block copy high to low
           dma_op = 2;
           copy_num = extraRegs[0x36]*256+extraRegs[0x35];
           copy_idx = copy_num - 1;
           copy_dest = extraRegs[0x3a]*256+extraRegs[0x39];
           copy_src = extraRegs[0x3d]*256+extraRegs[0x3c];
        } else if (value == 4) { // fill
           dma_op = 4;
           fill_num = extraRegs[0x36]*256+extraRegs[0x35];
           fill_start = extraRegs[0x3a]*256+extraRegs[0x39];
           fill_b = extraRegs[0x3c];
           fill_idx = fill_start;
        } else if (value == 8) { // dma DRAM to VMEM
           dma_op = 8;
           copy_src = extraRegs[0x3d]*256+extraRegs[0x3c];
           copy_dest = extraRegs[0x3a]*256+extraRegs[0x39];
           copy_num = extraRegs[0x36]*256+extraRegs[0x35];
           copy_idx = 0;
        } else if (value == 16) { // dma VMEM to DRAM
           dma_op = 16;
           copy_src = extraRegs[0x3d]*256+extraRegs[0x3c];
           copy_dest = extraRegs[0x3a]*256+extraRegs[0x39];
           copy_num = extraRegs[0x36]*256+extraRegs[0x35];
           copy_idx = 0;
        } else if (value == 32) { // Set Blitter SRC
           blit_width = (u_op_1_hi << 8) | u_op_1_lo;
           blit_width &= 0x3ff;
           blit_height = (u_op_2_hi << 8) | u_op_2_lo;
           blit_height &= 0x3ff;
           blit_src_ptr = ((extraRegs[0x35] << 8) | extraRegs[0x36]) +
                          (((extraRegs[0x3a] << 8) | extraRegs[0x39]) / pixels_per_byte) +
                             extraRegs[0x3c] * extraRegs[0x3d];
           blit_src_x = extraRegs[0x39] & 0x3;
           blit_src_stride = extraRegs[0x3d];
        } else if (value == 64) { // Set Blitter DST & Execute
           blit_flags = u_op_1_hi;
           blit_dst_ptr = ((extraRegs[0x35] << 8) | extraRegs[0x36]) +
              (((extraRegs[0x3a] << 8) | extraRegs[0x39]) / pixels_per_byte) +
                 extraRegs[0x3c] * extraRegs[0x3d];
           blit_dst_x = extraRegs[0x39] & 0x3;
           blit_dst_stride = extraRegs[0x3d];
           blit_done = 0;
           blit_state = 0;
           blit_init = 1;
        }
   }
}

static int custom_state = 0;
static void vicii_custom(uint8_t value) {
   FILE* fp = NULL;
   if (custom_state == 0 && value == 128) {
       custom_state = 1;
   }
   else if (custom_state == 1) {
       custom_state = 0;
       // LOAD assets.bin file into VMEM 0x8000
       switch (value) {
        case 0:
          fp = fopen(
              "/shared/Vivado/vicii-kawari/games/him/assets/assets.bin","rb");
          if (fp != NULL) {
             for (int ii=0;ii<32000;ii++) extraMem[0x8000+ii] = fgetc(fp);
             fclose(fp);
          }
          break;
        case 1:
          fp = fopen(
              "/shared/Vivado/vicii-kawari/games/him/title.bin","rb");
          if (fp != NULL) {
             for (int ii=0;ii<16384;ii++) extraMem[0x0000+ii] = fgetc(fp);
             fclose(fp);
          }
          break;
       }
 
      
   }
}

/* Store a value in a VIC-II register.  */
void vicii_store(uint16_t addr, uint8_t value)
{
    int fl;
    uint16_t tmpaddr;
    addr &= 0x3f;

    vicii.last_bus_phi2 = value;

    if (addr >= 0x2f) {
        autoinc_settle();
    }

    VICII_DEBUG_REGISTER(("WRITE $D0%02X at cycle %d of current_line $%04X",
                          addr, vicii.raster_cycle, vicii.raster_line));

    switch (addr) {
        case 0x0:                 /* $D000: Sprite #0 X position LSB */
        case 0x2:                 /* $D002: Sprite #1 X position LSB */
        case 0x4:                 /* $D004: Sprite #2 X position LSB */
        case 0x6:                 /* $D006: Sprite #3 X position LSB */
        case 0x8:                 /* $D008: Sprite #4 X position LSB */
        case 0xa:                 /* $D00a: Sprite #5 X position LSB */
        case 0xc:                 /* $D00c: Sprite #6 X position LSB */
        case 0xe:                 /* $D00e: Sprite #7 X position LSB */
            store_sprite_x_position_lsb(addr, value);
            break;

        case 0x1:                 /* $D001: Sprite #0 Y position */
        case 0x3:                 /* $D003: Sprite #1 Y position */
        case 0x5:                 /* $D005: Sprite #2 Y position */
        case 0x7:                 /* $D007: Sprite #3 Y position */
        case 0x9:                 /* $D009: Sprite #4 Y position */
        case 0xb:                 /* $D00B: Sprite #5 Y position */
        case 0xd:                 /* $D00D: Sprite #6 Y position */
        case 0xf:                 /* $D00F: Sprite #7 Y position */
            store_sprite_y_position(addr, value);
            break;

        case 0x10:                /* $D010: Sprite X position MSB */
            store_sprite_x_position_msb(addr, value);
            break;

        case 0x11:                /* $D011: video mode, Y scroll, 24/25 line
                                     mode and raster MSB */
            d011_store(value);
            break;

        case 0x12:                /* $D012: Raster line compare */
            d012_store(value);
            break;

        case 0x13:                /* $D013: Light Pen X */
        case 0x14:                /* $D014: Light Pen Y */
            break;

        case 0x15:                /* $D015: Sprite Enable */
            d015_store(value);
            break;

        case 0x16:                /* $D016 */
            d016_store(value);
            break;

        case 0x17:                /* $D017: Sprite Y-expand */
            d017_store(value);
            break;

        case 0x18:                /* $D018: Video and char matrix base
                                     address */
            d018_store(value);
            break;

        case 0x19:                /* $D019: IRQ flag register */
            d019_store(value);
            break;

        case 0x1a:                /* $D01A: IRQ mask register */
            d01a_store(value);
            break;

        case 0x1b:                /* $D01B: Sprite priority */
            d01b_store(value);
            break;

        case 0x1c:                /* $D01C: Sprite Multicolor select */
            d01c_store(value);
            break;

        case 0x1d:                /* $D01D: Sprite X-expand */
            d01d_store(value);
            break;

        case 0x1e:                /* $D01E: Sprite-sprite collision */
        case 0x1f:                /* $D01F: Sprite-background collision */
            collision_store(addr, value);
            break;

        case 0x20:                /* $D020: Border color */
            d020_store(value);
            break;

        case 0x21:                /* $D021: Background #0 color */
            d021_store(value);
            break;

        case 0x22:                /* $D022: Background #1 color */
        case 0x23:                /* $D023: Background #2 color */
        case 0x24:                /* $D024: Background #3 color */
            ext_background_store(addr, value);
            break;

        case 0x25:                /* $D025: Sprite multicolor register #0 */
            d025_store(value);
            break;

        case 0x26:                /* $D026: Sprite multicolor register #1 */
            d026_store(value);
            break;

        case 0x27:                /* $D027: Sprite #0 color */
        case 0x28:                /* $D028: Sprite #1 color */
        case 0x29:                /* $D029: Sprite #2 color */
        case 0x2a:                /* $D02A: Sprite #3 color */
        case 0x2b:                /* $D02B: Sprite #4 color */
        case 0x2c:                /* $D02C: Sprite #5 color */
        case 0x2d:                /* $D02D: Sprite #6 color */
        case 0x2e:                /* $D02E: Sprite #7 color */
            sprite_color_store(addr, value);
            break;

        case 0x2f:                /* $D02F: Unused */
            u_op_1_hi = value;
            break;
        case 0x30:                /* $D030: Unused */
            u_op_1_lo = value;
            break;
        case 0x31:                /* $D031: Unused */
            u_op_2_hi = value;
            break;
        case 0x32:                /* $D032: Unused */
            u_op_2_lo = value;
            break;
        case 0x33:                /* $D033: Unused */
            u1 = (u_op_1_hi * 256 + u_op_1_lo);
            u2 = (u_op_2_hi * 256 + u_op_2_lo);
            s1 = u1;
            s2 = u2;
            divzero = 0;
            if (value == 0) { // UMULT
               uresult  = u1 * u2;
               u_op_1_hi = (uresult >> 24) & 0xff;
               u_op_1_lo = (uresult >> 16) & 0xff;
               u_op_2_hi = (uresult >> 8) & 0xff;
               u_op_2_lo = (uresult) & 0xff;
            }
            else if (value == 1) { // UDIV
               if (u2 == 0) { divzero = 1; return; }
               uquotient  = u1 / u2;
               uremain  = u1 % u2;
               u_op_1_hi = (uremain >> 8) & 0xff;
               u_op_1_lo = (uremain) & 0xff;
               u_op_2_hi = (uquotient >> 8) & 0xff;
               u_op_2_lo = (uquotient) & 0xff;
            }
            else if (value == 2) { // SMULT
               sresult  = s1 * s2;
               u_op_1_hi = (sresult >> 24) & 0xff;
               u_op_1_lo = (sresult >> 16) & 0xff;
               u_op_2_hi = (sresult >> 8) & 0xff;
               u_op_2_lo = (sresult) & 0xff;
            }
            else if (value == 3) { // SDIV
               if (s2 == 0) { divzero = 1; return; }
               squotient  = s1 / s2;
               sremain  = s1 % s2;
               u_op_1_hi = (sremain >> 8) & 0xff;
               u_op_1_lo = (sremain) & 0xff;
               u_op_2_hi = (squotient >> 8) & 0xff;
               u_op_2_lo = (squotient) & 0xff;
            }
            break;
        case 0x34:                /* $D034: Unused */
            if (!flash_reg_activated) {
                if (value == 'S') {
                   flash_reg_activated_counter = 1;
                } else if (value == 'P' && flash_reg_activated_counter == 1) {
                   flash_reg_activated_counter++;
                } else if (value == 'I' && flash_reg_activated_counter == 2) {
                   flash_reg_activated_counter = 0;
                   flash_reg_activated = 1;
                   printf ("SPI activated\n");
                } else {
                   flash_reg_activated_counter = 0;
                }
            } else {
               if ((value & 0b10000000) == FLASH_BULK_OP) {
                   if ((value & 0b11) == FLASH_BULK_READ)
                   {
                       // POKE(VIDEO_MEM_FLAGS, 0);
                       // POKE(VIDEO_MEM_1_IDX,(start_addr >> 16) & 0xff);
                       // POKE(VIDEO_MEM_1_HI,(start_addr >> 8) & 0xff);
                       // POKE(VIDEO_MEM_1_LO,(start_addr & 0xff));
                       // POKE(VIDEO_MEM_2_HI, 0);
                       // POKE(VIDEO_MEM_2_LO, 0);
                       flash_bulk_vmem_addr = extraRegs[0x3D]*256+extraRegs[0x3C];
                       flash_bulk_flash_addr = extraRegs[0x35]*65536+extraRegs[0x3A]*256+extraRegs[0x39];
                       // 4k page assumed (efinix)
                       flash_tick_count = 0;      
                       flash_byte_count = 0;      
                       flash_busy = 1;      
                       flash_op = FLASH_BULK_READ;      
                   } 
                   else if ((value & 0b11) == FLASH_BULK_WRITE)
                   {
                       // POKE(VIDEO_MEM_FLAGS, 0);
                       // POKE(VIDEO_MEM_1_IDX,(start_addr >> 16) & 0xff);
                       // POKE(VIDEO_MEM_1_HI,(start_addr >> 8) & 0xff);
                       // POKE(VIDEO_MEM_1_LO,(start_addr & 0xff));
                       // POKE(VIDEO_MEM_2_HI, 0);
                       // POKE(VIDEO_MEM_2_LO, 0);
                       // mprintf ("READ FLASH,");
                       // POKE(SPI_REG, FLASH_BULK_OP | FLASH_BULK_READ);
                       flash_bulk_vmem_addr = extraRegs[0x3D]*256+extraRegs[0x3C];
                       flash_bulk_flash_addr = extraRegs[0x35]*65536+extraRegs[0x3A]*256+extraRegs[0x39];
                       // 4k page assumed (efinix)
                       flash_tick_count = 0;      
                       flash_byte_count = 0;      
                       flash_busy = 1;      
                       flash_op = FLASH_BULK_WRITE;      
                   }
               } else {
                   spi_set_lines(value);
               }
            }
            break;
        case 0x35:                /* $D035: Unused */
            if (extra_regs_activated)
               extraRegs[addr] = value;
            break;
        case 0x36:                /* $D036: Unused */
            if (extra_regs_activated)
               extraRegs[addr] = value;
            break;
        case 0x37:                /* $D037: Unused */
            if (extra_regs_activated) {
               vicii.hires_mode = (value & 0b11100000) >> 5;
               vicii.hires_enabled = (value & 0b00010000) >> 4;
               vicii.hires_allow_badlines = (value & 0b00001000) >> 3;
               vicii.hires_char_pixel_base = (value & 0b111);

               // This is changed with every change to hires_mode
               pixels_per_byte = vicii.hires_mode == 0b011 ? 4 : 2;
            }
            break;
        case 0x38:                /* $D038: Unused */
            if (extra_regs_activated) {
               vicii.hires_matrix_base = value & 0b1111;
               vicii.hires_color_base = (value & 0b11110000) >> 4;
            }
            break;
        case 0x39:                /* $D039: Unused */
            if (extra_regs_activated) {
               extraRegs[addr] = value;
            }
            break;
        case 0x3a:                /* $D03A: Unused */
            if (extra_regs_activated) {
               extraRegs[addr] = value;
            }
            break;
        case 0x3b:                /* $D03B: Unused */
            if (extra_regs_activated) {
              fl = (extraRegs[0x3f] & 0b11);

              // Changed in 1.16 to unconditionally look at dma bits
              // first. Used to include overlay flag in this condition
              // but that prevented us from dma copying into overlay regs
              if ((extraRegs[0x3f] & 0b1111) == 0b1111) {
                 handle_dma(fl, value);
              } else {
                 if (extraRegs[0x3F] & 32) {
                    overlay_write(extraRegs[0x39], value);
                    autoinc_access(0, 1,
                                   autoinc_overlay_reg(extraRegs[0x39]));
                 } else {
                    tmpaddr = extraRegs[0x39]+extraRegs[0x3a]*256+                                                   extraRegs[0x35];
                    write_vram(tmpaddr, value);
                    autoinc_access(0, 1, 1);
                 }
              }
            }
            break;
        case 0x3c:                /* $D03C: Unused */
           if (extra_regs_activated) {
               extraRegs[addr] = value;
            }
            break;
        case 0x3d:                /* $D03D: Unused */
            if (extra_regs_activated) {
              extraRegs[addr] = value;
            }
            break;
        case 0x3e:                /* $D03E: Unused */
            if (extra_regs_activated) {
              if (extraRegs[0x3F] & 32) {
                 overlay_write(extraRegs[0x3c], value);
                 autoinc_access(1, 1, autoinc_overlay_reg(extraRegs[0x3c]));
              } else {
                 tmpaddr = extraRegs[0x3c]+
                    extraRegs[0x3d]*256+extraRegs[0x36];
                 write_vram(tmpaddr, value);
                 autoinc_access(1, 1, 1);
              }
            }
            break;
        case 0x3f:                /* $D03F: Unused */
            if (extra_regs_activated) {
                // Matches the HDL: bit 7 is not stored and reads back 0,
                // bit 4 is the read-only eeprom busy flag (never busy
                // here). Writing bit 7 deactivates the extra registers
                // until the next VIC2 sequence. The other flags are
                // still taken from the same write.
                extraRegs[addr] = value & 0x6f;
                if (value & 128) {
                   extra_regs_activated = 0;
                   /* As in the HDL (vicii.v): enhanced sprites go away
                      with the extensions and must be enabled again after
                      the next activation. The bases are kept. */
                   sprite_enh_en = 0;
                }
            } else {
                if (value == 'V') {
                   extra_regs_activation_counter = 1;
                } else if (value == 'I' && extra_regs_activation_counter == 1) {
                   extra_regs_activation_counter++;
                } else if (value == 'C' && extra_regs_activation_counter == 2) {
                   extra_regs_activation_counter++;
                } else if (value == '2' && extra_regs_activation_counter == 3) {
                   extra_regs_activation_counter = 0;
                   extra_regs_activated = 1;
                } else {
                   extra_regs_activation_counter = 0;
                }
            }
            break;
    }
}

/* used by monitor when sfx off */
void vicii_poke(uint16_t addr, uint8_t value)
{
    addr &= 0x3f;
    if ((addr >= 0x20) && (addr <= 0x2e)) {
        vicii_monitor_colreg_store(addr, value);
        return;
    } else if (addr == 0x3f) {
        if (value & 0x80) {


                   printf ("RAM dump\n");
                   int memaddr = 0;
                   while (memaddr < 65536) {
                     printf ("%04x: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",memaddr, extraMem[memaddr],extraMem[memaddr+1],extraMem[memaddr+2],extraMem[memaddr+3],extraMem[memaddr+4],extraMem[memaddr+5],extraMem[memaddr+6],extraMem[memaddr+7],extraMem[memaddr+8],extraMem[memaddr+9],extraMem[memaddr+10],extraMem[memaddr+11],extraMem[memaddr+12],extraMem[memaddr+13],extraMem[memaddr+14],extraMem[memaddr+15]);
                     memaddr+=16;
                   }

                   printf ("Overlay\n");
                   memaddr=0;
                   while (memaddr < 256) {
                     printf ("%02x: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",memaddr, overlayMem[memaddr],overlayMem[memaddr+1],overlayMem[memaddr+2],overlayMem[memaddr+3],overlayMem[memaddr+4],overlayMem[memaddr+5],overlayMem[memaddr+6],overlayMem[memaddr+7],overlayMem[memaddr+8],overlayMem[memaddr+9],overlayMem[memaddr+10],overlayMem[memaddr+11],overlayMem[memaddr+12],overlayMem[memaddr+13],overlayMem[memaddr+14],overlayMem[memaddr+15]);
                     memaddr+=16;
                   }
        }
    }
    vicii_store(addr, value);
}

/* Helper function for reading from $D011/$D012.  */
inline static unsigned int read_raster_y(void)
{
    int raster_y;

    raster_y = vicii.raster_line;

    return raster_y;
}

inline static uint8_t d01112_read(uint16_t addr)
{
    unsigned int tmp = read_raster_y();

    VICII_DEBUG_REGISTER(("Raster Line register %svalue = $%04X",
                          (addr == 0x11 ? "(highest bit) " : ""), tmp));
    if (addr == 0x11) {
        return (vicii.regs[addr] & 0x7f) | ((tmp & 0x100) >> 1);
    } else {
        return tmp & 0xff;
    }
}


inline static uint8_t d019_read(void)
{
    return vicii.irq_status | (extra_regs_activated ? 0x60 : 0x70);
}

inline static uint8_t d01e_read(void)
{
    if (!vicii_resources.sprite_sprite_collisions_enabled) {
        VICII_DEBUG_REGISTER(("Sprite-sprite collision mask: $00 "
                              "(emulation disabled)"));
        vicii.sprite_sprite_collisions = 0;
        return 0;
    }

    vicii.regs[0x1e] = vicii.sprite_sprite_collisions;
    vicii.clear_collisions = 0x1e;
    VICII_DEBUG_REGISTER(("Sprite-sprite collision mask: $%02X",
                          vicii.regs[0x1e]));

    return vicii.regs[0x1e];
}

inline static uint8_t d01f_read(void)
{
    if (!vicii_resources.sprite_background_collisions_enabled) {
        VICII_DEBUG_REGISTER(("Sprite-background collision mask: $00 "
                              "(emulation disabled)"));
        vicii.sprite_background_collisions = 0;
        return 0;
    }

    vicii.regs[0x1f] = vicii.sprite_background_collisions;
    vicii.clear_collisions = 0x1f;
    VICII_DEBUG_REGISTER(("Sprite-background collision mask: $%02X",
                          vicii.regs[0x1f]));

#if defined (VICII_DEBUG_SB_COLLISIONS)
    log_message(vicii.log,
                "vicii.sprite_background_collisions reset by $D01F "
                "read at line 0x%X.",
                VICII_RASTER_Y(clk));
#endif

    return vicii.regs[0x1f];
}

/* Read a value from a VIC-II register.  */
uint8_t vicii_read(uint16_t addr)
{
    uint16_t tmpaddr;
    uint8_t value;
    addr &= 0x3f;

    if (addr >= 0x2f) {
        autoinc_settle();
    }

    VICII_DEBUG_REGISTER(("READ $D0%02X at cycle %d of current_line $%04X:",
                          addr, vicii.raster_cycle, vicii.raster_line));

    /* Note: we use hardcoded values instead of `unused_bits_in_registers[]'
       here because this is a little bit faster.  */
    switch (addr) {
        case 0x0:                 /* $D000: Sprite #0 X position LSB */
        case 0x2:                 /* $D002: Sprite #1 X position LSB */
        case 0x4:                 /* $D004: Sprite #2 X position LSB */
        case 0x6:                 /* $D006: Sprite #3 X position LSB */
        case 0x8:                 /* $D008: Sprite #4 X position LSB */
        case 0xa:                 /* $D00a: Sprite #5 X position LSB */
        case 0xc:                 /* $D00c: Sprite #6 X position LSB */
        case 0xe:                 /* $D00e: Sprite #7 X position LSB */
            VICII_DEBUG_REGISTER(("Sprite #%d X position LSB: $%02X",
                                  addr >> 1, vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x1:                 /* $D001: Sprite #0 Y position */
        case 0x3:                 /* $D003: Sprite #1 Y position */
        case 0x5:                 /* $D005: Sprite #2 Y position */
        case 0x7:                 /* $D007: Sprite #3 Y position */
        case 0x9:                 /* $D009: Sprite #4 Y position */
        case 0xb:                 /* $D00B: Sprite #5 Y position */
        case 0xd:                 /* $D00D: Sprite #6 Y position */
        case 0xf:                 /* $D00F: Sprite #7 Y position */
            VICII_DEBUG_REGISTER(("Sprite #%d Y position: $%02X",
                                  addr >> 1, vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x10:                /* $D010: Sprite X position MSB */
            VICII_DEBUG_REGISTER(("Sprite X position MSB: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x11:              /* $D011: video mode, Y scroll, 24/25 line mode
                                   and raster MSB */
        case 0x12:              /* $D012: Raster line compare */
            value = d01112_read(addr);
            break;

        case 0x13:                /* $D013: Light Pen X */
            VICII_DEBUG_REGISTER(("Light pen X: %d", vicii.light_pen.x));
            value = vicii.light_pen.x;
            break;

        case 0x14:                /* $D014: Light Pen Y */
            VICII_DEBUG_REGISTER(("Light pen Y: %d", vicii.light_pen.y));
            value = vicii.light_pen.y;
            break;

        case 0x15:                /* $D015: Sprite Enable */
            VICII_DEBUG_REGISTER(("Sprite Enable register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x16:                /* $D016 */
            VICII_DEBUG_REGISTER(("$D016 Control register read: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr] | 0xc0;
            break;

        case 0x17:                /* $D017: Sprite Y-expand */
            VICII_DEBUG_REGISTER(("Sprite Y Expand register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x18:              /* $D018: Video and char matrix base address */
            VICII_DEBUG_REGISTER(("Video memory address register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr] | 0x1;
            break;

        case 0x19:                /* $D019: IRQ flag register */
            value = d019_read();
            VICII_DEBUG_REGISTER(("Interrupt register: $%02X", value));
            break;

        case 0x1a:                /* $D01A: IRQ mask register  */
            value = vicii.regs[addr] | (extra_regs_activated ? 0xe0 : 0xf0);
            VICII_DEBUG_REGISTER(("Mask register: $%02X", value));
            break;

        case 0x1b:                /* $D01B: Sprite priority */
            VICII_DEBUG_REGISTER(("Sprite Priority register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x1c:                /* $D01C: Sprite Multicolor select */
            VICII_DEBUG_REGISTER(("Sprite Multicolor Enable register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x1d:                /* $D01D: Sprite X-expand */
            VICII_DEBUG_REGISTER(("Sprite X Expand register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr];
            break;

        case 0x1e:                /* $D01E: Sprite-sprite collision */
            value = d01e_read();
            break;

        case 0x1f:                /* $D01F: Sprite-background collision */
            value = d01f_read();
            break;

        case 0x20:                /* $D020: Border color */
            VICII_DEBUG_REGISTER(("Border Color register: $%02X",
                                  vicii.regs[addr]));
            value = vicii.regs[addr] | 0xf0;
            break;

        case 0x21:                /* $D021: Background #0 color */
        case 0x22:                /* $D022: Background #1 color */
        case 0x23:                /* $D023: Background #2 color */
        case 0x24:                /* $D024: Background #3 color */
            VICII_DEBUG_REGISTER(("Background Color #%d register: $%02X",
                                  addr - 0x21, vicii.regs[addr]));
            value = vicii.regs[addr] | 0xf0;
            break;

        case 0x25:                /* $D025: Sprite multicolor register #0 */
        case 0x26:                /* $D026: Sprite multicolor register #1 */
            VICII_DEBUG_REGISTER(("Multicolor register #%d: $%02X",
                                  addr - 0x22, vicii.regs[addr]));
            value = vicii.regs[addr] | 0xf0;
            break;

        case 0x27:                /* $D027: Sprite #0 color */
        case 0x28:                /* $D028: Sprite #1 color */
        case 0x29:                /* $D029: Sprite #2 color */
        case 0x2a:                /* $D02A: Sprite #3 color */
        case 0x2b:                /* $D02B: Sprite #4 color */
        case 0x2c:                /* $D02C: Sprite #5 color */
        case 0x2d:                /* $D02D: Sprite #6 color */
        case 0x2e:                /* $D02E: Sprite #7 color */
            VICII_DEBUG_REGISTER(("Sprite #%d color: $%02X",
                                  addr - 0x22, vicii.regs[addr]));
            value = vicii.regs[addr] | 0xf0;
            break;

        // Kawari: Extra regs PEEK handled here.
        case 0x2f:
            if (extra_regs_activated)
                value = u_op_1_hi;
            else
                value = 0xff;
            break;
        case 0x30:
            if (extra_regs_activated)
                value = u_op_1_lo;
            else
                value = 0xff;
            break;
        case 0x31:
            if (extra_regs_activated)
                value = u_op_2_hi;
            else
                value = 0xff;
            break;
        case 0x32:
            if (extra_regs_activated)
                value = u_op_2_lo;
            else
                value = 0xff;
            break;
        case 0x33:
            if (extra_regs_activated)
                value = divzero;
            else
                value = 0xff;
            break;
        case 0x34:
            if (extra_regs_activated)
                value = spi_get_data_in() | (flash_busy << 1) | (flash_verify_error << 2);
            else
                value = 0xff;
            break;
        case 0x35: // ptr 1 idx
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
               value = 0xff;
            break;
        case 0x36: // ptr 2 idx
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
               value = 0xff;
            break;
        case 0x37: // vmode 1
            if (extra_regs_activated)
               value = (vicii.hires_mode << 5) | (vicii.hires_enabled << 4) |
                    (vicii.hires_allow_badlines << 3) | vicii.hires_char_pixel_base;
            else
               value = 0xff;
            break;
        case 0x38: // vmode 2
            if (extra_regs_activated)
               value = vicii.hires_matrix_base | (vicii.hires_color_base << 4);
            else
               value = 0xff;
            break;
        case 0x39: // ptr 1 lo
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
               value = 0xff;
            break;
        case 0x3a: // ptr 1 hi
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
               value = 0xff;
            break;
        case 0x3b: // ptr 1 value
            if (extra_regs_activated) {
               if (extraRegs[0x3F] & 32) {
                  value = overlay_read(extraRegs[0x39]);
                  autoinc_access(0, 0, autoinc_overlay_reg(extraRegs[0x39]));
               } else {
                  value = read_vram(extraRegs[0x39]+
                    extraRegs[0x3a]*256+extraRegs[0x35]);
                  autoinc_access(0, 0, 1);
               }
            }
            else
               value = 0xff;
            break;
        case 0x3c: // ptr 2 lo
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
                value = 0xff;
            break;
        case 0x3d: // ptr 2 hi
            if (extra_regs_activated)
               value = extraRegs[addr];
            else
                value = 0xff;
            break;
        case 0x3e: // ptr 2 value
            if (extra_regs_activated) {
               if (extraRegs[0x3F] & 32) {
                  value = overlay_read(extraRegs[0x3c]);
                  autoinc_access(1, 0, autoinc_overlay_reg(extraRegs[0x3c]));
               } else {
                  tmpaddr = extraRegs[0x3c]+
                    extraRegs[0x3d]*256+extraRegs[0x36];
                  value = read_vram(tmpaddr);
                  autoinc_access(1, 0, 1);
               }
            }
            else
                value = 0xff;
            break;

        default:
            if (extra_regs_activated)
                value = extraRegs[addr];
            else
                value = 0xff;
            break;
    }

    vicii.last_bus_phi2 = value;
    return value;
}

inline static uint8_t d019_peek(void)
{
    return vicii.irq_status | (extra_regs_activated ? 0x60 : 0x70);
}

uint8_t vicii_peek(uint16_t addr)
{
    addr &= 0x3f;

    switch (addr) {
        case 0x11:            /* $D011: video mode, Y scroll, 24/25 line mode
                                 and raster MSB */
            return (vicii.regs[addr] & 0x7f) | ((read_raster_y () & 0x100) >> 1);
        case 0x12:            /* $D012: Raster line LSB */
            return read_raster_y() & 0xff;
        case 0x13:            /* $D013: Light Pen X */
            return vicii.light_pen.x;
        case 0x14:            /* $D014: Light Pen Y */
            return vicii.light_pen.y;
        case 0x19:
            return d019_peek();
        case 0x1e:            /* $D01E: Sprite-sprite collision */
            return vicii.sprite_sprite_collisions;
        case 0x1f:            /* $D01F: Sprite-background collision */
            return vicii.sprite_background_collisions;
        case 0x2f:
        case 0x30:
        case 0x31:
        case 0x32:
        case 0x33:
        case 0x34:
        case 0x35:
        case 0x36:
        case 0x37:
        case 0x38:
        case 0x39:
        case 0x3a:
        case 0x3b:
        case 0x3c:
        case 0x3d:
        case 0x3e:
        case 0x3f:
            if (extra_regs_activated) {
              return extraRegs[addr];
            } else {
              return vicii.regs[addr] | unused_bits_in_registers[addr];
            }
            break;
        default:
            return vicii.regs[addr] | unused_bits_in_registers[addr];
    }
}

void do_copy(void) {
   if (dma_op == 0) return;

   switch (dma_op) {
     case 1: // low to high
       if (extraRegs[0x3F] & 32) { // added in 1.16
          overlay_write((copy_dest + copy_idx) & 0xff, read_vram(copy_src + copy_idx));
          handle_color_change((copy_dest + copy_idx) & 0xff, read_vram(copy_src + copy_idx));
       } else {
          write_vram(copy_dest + copy_idx, read_vram(copy_src + copy_idx));
       }
       copy_idx++;
       if (copy_idx == copy_num) {
           dma_op = 0;
           // done
           vicii_irq_dma_set();
           extraRegs[0x35] = 0;
           extraRegs[0x36] = 0;
       }
       break;
     case 2: // high to low
       if (extraRegs[0x3F] & 32) { // added in 1.16
          overlay_write((copy_dest + copy_idx) & 0xff, read_vram(copy_src + copy_idx));
          handle_color_change((copy_dest + copy_idx) & 0xff,
              read_vram(copy_src + copy_idx));
       } else {
          write_vram(copy_dest+copy_idx, read_vram(copy_src+copy_idx));
       }
       copy_idx--;
       if (copy_idx < 0) {
           dma_op = 0;
           // done
           vicii_irq_dma_set();
           extraRegs[0x35] = 0;
           extraRegs[0x36] = 0;
       }
       break;
     default:
       break;
   }
}

void do_flash(void) {
   // We want to emulate the same amount of cpu time
   // it would take on the actual device.  This call
   // represents one tick of the flash state machine
   //
   // For write, 42 write + 18 wait + 42 verify per byte
   // For read, 42 read per byte
   spi_flash_tick();

   if (flash_op == FLASH_BULK_WRITE) {
      // Write from VMEM to FLASH
      flash_tick_count++;
      if (flash_tick_count == 42+18+42) {
          flash_tick_count = 0;
          // All ticks for the next byte are complete.
          // Write to the page buf
          flash_page[flash_byte_count]=read_vram(flash_bulk_vmem_addr);
          flash_bulk_vmem_addr++;
          flash_byte_count++;
          if (flash_byte_count == 4096) { // assume efinix
             // Persist the page
             spi_flash_file_write(flash_bulk_flash_addr, flash_page, 4096);
             flash_op = 0;
             flash_busy = 0;
             flash_verify_error = 0; // assume always good
          }
      }
   } else if (flash_op == FLASH_BULK_READ) {
      // Read flash into VMEM
      flash_tick_count++;
      if (flash_tick_count == 42) {
          flash_tick_count = 0;
          flash_byte_count++;
          if (flash_byte_count == 4096) { // assume efinix
             // Read the whole page at once
             spi_flash_file_read(flash_bulk_flash_addr, flash_page, 4096);
    
             for (int i=0;i<4096;i++) {
                write_vram(flash_bulk_vmem_addr, flash_page[i]);
                flash_bulk_vmem_addr++;
             }
             flash_op = 0;
             flash_busy = 0;
             flash_verify_error = 0; // assume always good
          }
      }
   }
}

void do_fill(void) {
   if (dma_op == 0) return;

   switch (dma_op) {
     case 4:
       write_vram(fill_idx, fill_b);
       fill_idx++;
       if (fill_idx == fill_start + fill_num) {
          dma_op = 0;
          // done
          vicii_irq_dma_set();
          extraRegs[0x35] = 0;
          extraRegs[0x36] = 0;
       }
       break;
     default:
       break;
   }
}

void do_dma_xfer(void) {
   if (dma_op == 0) return;

   unsigned char cia2 = mem_bank_read(3, 56576,0);
   unsigned int bank = ~cia2 & 0x3;
   switch (dma_op) {
     case 8:
       // HDL drives only dma_addr[13:0]; CIA2 supplies the top two bits and
       // DMA always hits RAM (see addressgen.v).
       write_vram(copy_dest, mem_ram[(bank << 14) | (copy_src & 0x3fff)]);
       copy_src++; copy_dest++;
       copy_idx++;
       if (copy_idx == copy_num) {
          dma_op = 0;
          // done
          vicii_irq_dma_set();
          extraRegs[0x35] = 0;
          extraRegs[0x36] = 0;
       }
       break;
     case 16:
       mem_ram[(bank << 14) | (copy_dest & 0x3fff)] = read_vram(copy_src);
       copy_src++; copy_dest++;
       copy_idx++;
       if (copy_idx == copy_num) {
          dma_op = 0;
          // done
          vicii_irq_dma_set();
          extraRegs[0x35] = 0;
          extraRegs[0x36] = 0;
       }
       break;
     default:
       break;
   }
}

void do_blit(void) {
    if (!blit_done) {
       switch (blit_state) {
           case 0:
               if (blit_init) {
                   blit_src_cur = blit_src_ptr;
                   blit_dst_cur = blit_dst_ptr;
                   if (pixels_per_byte == 2) {
                       blit_dst_align = blit_dst_x & 1;
                       blit_src_align = blit_src_x & 1;
                   } else {
                       blit_dst_align = blit_dst_x & 3;
                       blit_src_align = blit_src_x & 3;
                   }
                   blit_src_avail = 0;
                   blit_dst_avail = 0;
                   blit_out_avail = 0;
                   blit_pixels_written = 0;
                   blit_src_pos = 0;
                   blit_dst_pos = 0;
                   blit_line = 0;
                   blit_init = 0;
               }
               break;
            case 1:
               if (blit_dst_avail == 0) {
                   blit_tmp_addr = blit_dst_cur + blit_dst_pos;
               }
               break;
            case 2:
               break;
            case 3:
               if (blit_dst_avail == 0) {
                    blit_dst_avail = pixels_per_byte;
                    blit_d = read_vram(blit_tmp_addr);
               }
               if (blit_src_avail == 0) {
                    blit_tmp_addr = blit_src_cur + blit_src_pos;
               }
               break;
            case 4:
               break;
            case 5:
               if (blit_src_avail == 0) {
                   blit_src_avail = pixels_per_byte;
                   blit_s = read_vram(blit_tmp_addr);
                   blit_src_pos = blit_src_pos + 1;
               }
               // Handle dst misalignment
               if (blit_dst_align != 0) {
                  // If we
                  if (pixels_per_byte == 2) {
                      blit_o = (blit_d >> 4) & 0xf;
                      blit_d = (blit_d & 0xf) << 4;
                      blit_out_avail = 1;
                      blit_dst_avail = 1;
                  } else {
                      // This case is a litte more...
                      if (blit_dst_align == 1) {
                          blit_o = (blit_d >> 6) & 0b11;
                          blit_d = (blit_d & 0b111111) << 2;
                      } else if (blit_dst_align == 2) {
                          blit_o = (blit_d >> 4) & 0b1111;
                          blit_d = (blit_d & 0b1111) << 4;
                      } else if (blit_dst_align == 3) {
                          blit_o = (blit_d >> 2) & 0b111111;
                          blit_d = (blit_d & 0b11) << 6;
                      }
                      blit_out_avail = blit_dst_align;
                      blit_dst_avail = 4 - blit_dst_align;
                  }
                  blit_dst_align = 0;
               }

               if (blit_src_align != 0) {
                  // If we
                  if (pixels_per_byte == 2) {
                      blit_s = (blit_s & 0xf) << 4;
                      blit_src_avail = blit_src_avail - 1;
                  } else {
                      // NOTE: Had a blitter bug in < 1.16
                      if (blit_src_align == 1) {
                         blit_s = (blit_s & 0b111111) << 2;
                      } else if (blit_src_align == 2) { // was dst in < 1.16
                         blit_s = (blit_s & 0b1111) << 4;
                      } else if (blit_src_align == 3) { // was dst in < 1.16
                         blit_s = (blit_s & 0b11) << 6;
                      }
                      blit_src_avail = 4 - blit_src_align;
                  }
                  blit_src_align = 0;
               }
               break;
           case 6:
               if (blit_pixels_written < blit_width) {
                  if (pixels_per_byte == 2) {
                     if ((blit_flags & 8) && (blit_s & 0b11110000) == (blit_flags & 0b11110000)) {
                        blit_o = ((blit_o & 0b1111) << 4) | ((blit_d & 0b11110000) >> 4);
                     } else {
                        switch (blit_flags & 0b111) {
                           case 0:
                               blit_o = ((blit_o & 0b1111) << 4) | ((blit_s & 0b11110000) >> 4);
                               break;
                           case 1:
                               blit_o = ((blit_o & 0b1111) << 4) | (((blit_s & 0b11110000) >> 4) | ((blit_d & 0b11110000) >> 4));
                               break;
                           case 2:
                               blit_o = ((blit_o & 0b1111) << 4) | (((blit_s & 0b11110000) >> 4) & ((blit_d & 0b11110000) >> 4));
                               break;
                           case 3:
                               blit_o = ((blit_o & 0b1111) << 4) | (((blit_s & 0b11110000) >> 4) ^ ((blit_d & 0b11110000) >> 4));
                               break;
                           default:
                               break;
                        }
                     }
                     blit_d = (blit_d & 0b1111) << 4;
                     blit_s = (blit_s & 0b1111) << 4;
                  } else {
                     if ((blit_flags & 8) && ( ((blit_s & 0b11000000) >>6) == ((blit_flags & 0b110000) >> 4))) {
                         blit_o = ((blit_o & 0b111111) << 2) | ((blit_d & 0b11000000) >> 6); // transp
                     } else {
                        switch (blit_flags & 0b111) {
                           case 0:
                               blit_o = ((blit_o & 0b111111) << 2) | ((blit_s & 0b11000000) >> 6);
                               break;
                           case 1:
                               blit_o = ((blit_o & 0b111111) << 2) | (((blit_s & 0b11000000) >> 6) | ((blit_d & 0b11000000) >> 6));
                               break;
                           case 2:
                               blit_o = ((blit_o & 0b111111) << 2) | (((blit_s & 0b11000000) >> 6) & ((blit_d & 0b11000000) >> 6));
                               break;
                           case 3:
                               blit_o = ((blit_o & 0b111111) << 2) | (((blit_s & 0b11000000) >> 6) ^ ((blit_d & 0b11000000) >> 6));
                               break;
                           default:
                               break;
                        }
                     }
                     blit_d = (blit_d & 0b111111) << 2;
                     blit_s = (blit_s & 0b111111) << 2;
                  }
                  blit_src_avail = blit_src_avail - 1;
                  blit_pixels_written = blit_pixels_written + 1;
               } else {
                  if (pixels_per_byte == 2) {
                     blit_o = ((blit_o & 0b1111) << 4) | ((blit_d & 0b11110000) >> 4);
                     // Next line was missing in < 1.16 but did not matter
                     // since there are only two pixels
                     blit_d = (blit_d & 0b1111) << 4;
                  } else {
                     blit_o = ((blit_o & 0b111111) << 2) | ((blit_d & 0b11000000) >> 6);
                     // Next line was missing in < 1.16 and caused right edge
                     // to be destroyed sometimes
                     blit_d = (blit_d & 0b111111) << 2;
                  }
               }
               blit_dst_avail = blit_dst_avail - 1;
               blit_out_avail = blit_out_avail + 1;
               break;
            case 7:
               if (blit_out_avail == pixels_per_byte) {
                   write_vram(blit_dst_cur + blit_dst_pos, blit_o);
                   blit_out_avail = 0;
                   blit_dst_pos = blit_dst_pos + 1;
                   if (blit_pixels_written >= blit_width) {
                       blit_pixels_written = 0;
                       blit_dst_pos = 0;
                       blit_dst_cur = blit_dst_cur + blit_dst_stride;
                       blit_line = blit_line + 1;
                       if (pixels_per_byte == 2) {
                          blit_dst_align = blit_dst_x & 0b1;
                       } else {
                          blit_dst_align = blit_dst_x & 0b11;
                       }
                       blit_src_pos = 0;
                       blit_src_cur = blit_src_cur + blit_src_stride;
                       if (pixels_per_byte == 2) {
                          blit_src_align = blit_src_x & 0b1;
                       } else {
                          blit_src_align = blit_src_x & 0b11;
                       }
                       blit_src_avail = 0;

                       if (blit_line == blit_height) {
                          blit_done = 1;
                          extraRegs[0x3d] = 0; // signal done
                          vicii_irq_dma_set();
                       }
                   }
               }
               break;
            default:
               break;
       }
       blit_state = blit_state + 1;
       blit_state = blit_state & 0x7;
    }
}

void handle_color_change(uint8_t reg, uint8_t value) {

   if (!kawari_is_composite()) {
       if (reg >= 0x40 && reg <= 0x7f) {
          // RGB
          int colorIndex = (reg - 0x40) / 4;
          int channel = (reg - 0x40) % 4;

          if (channel < 3) {
              kawari_set_rgb(colorIndex, channel, value);
              vicii_color_update_palette(vicii.raster.canvas);
          }
       }
   } else {
       if (reg >= 0xa0 && reg <= 0xaf) {
           // Luma
           kawari_set_luma(reg - 0xa0, value);
           vicii_color_update_palette(vicii.raster.canvas);
       } else if (reg >= 0xb0 && reg <= 0xbf) {
           // Phase
           kawari_set_angle(reg - 0xb0, value);
           vicii_color_update_palette(vicii.raster.canvas);
       } else if (reg >= 0xc0 && reg <= 0xcf) {
           // Amplitude
           kawari_set_amplitude(reg - 0xc0, value);
           vicii_color_update_palette(vicii.raster.canvas);
       }
   }
}

static void handle_eeprom_save(int reg, int value) {
   if (extraRegs[0x3f] & 64) {

       if (!flash_file_name) return;

       // Save just this register, like the HDL does. Rewriting the
       // whole file from overlayMem would undo anything the 6510 wrote
       // by bit banging the EEPROM (see spi_eeprom_mem_write).
       if (reg >= 0 && reg < 256) {
          FILE *fp = fopen(flash_file_name,"r+b");
          if (fp != NULL) {
             if (fseek(fp, reg, SEEK_SET) == 0) {
                fputc(value & 0xff, fp);
             }
             fclose(fp);
          }
       }
       // Bit 16 goes off to indicate we are done, but we are not emulating
       // flash delay anyway, so it never went high. TODO: Set high and then
       // schedule this into the future.
       extraRegs[0x3f] = extraRegs[0x3f] & 239;
   }
}

void set_flash_file_name(char* fname) {
   flash_file_name = fname;
}

void set_fpga_flash_file_name(char* fname) {
   fpga_flash_file_name = fname;
}

