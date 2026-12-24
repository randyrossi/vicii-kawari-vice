/*
 * vicii-color.h - Colors for the MOS 6569 (VIC-II) emulation.
 *
 * Written by
 *  John Selck <graham@cruise.de>
 *
 * Research about the YUV values by
 *  Philip Timmermann <pepto@pepto.de>
 *  John Selck <graham@cruise.de>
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

#ifndef VICE_VICII_COLOR_H
#define VICE_VICII_COLOR_H

struct video_canvas_s;

/* RGB/DVI resolves color after the one-line pixel-index buffer in
 * hires_vga_sync.v / hires_dvi_sync.v. Composite resolves the native line.
 * Map a palette sampled on an input raster line to its source pixel row.
 */
static inline unsigned int kawari_palette_source_line(unsigned int line,
                                                      unsigned int lines,
                                                      int composite)
{
    if (composite || lines == 0) {
        return line;
    }
    return line ? line - 1 : lines - 1;
}

extern int kawari_is_composite(void);
extern void kawari_set_composite(int composite);
extern void kawari_set_rgb(int colorIndex, int channel, int value);
extern void kawari_set_luma(int index, int value);
extern void kawari_set_angle(int index, int value);
extern void kawari_set_amplitude(int index, int value);

extern int vicii_color_update_palette(struct video_canvas_s *canvas);

#endif
