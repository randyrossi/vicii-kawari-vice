/*
 * vicii-resources.c - Resources for the MOS 6569 (VIC-II) emulation.
 *
 * Written by
 *  Andreas Boose <viceteam@t-online.de>
 *  Ettore Perazzoli <ettore@comm2000.it>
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

#include "archdep.h"
#include "fullscreen.h"
#include "machine.h"
#include "raster-resources.h"
#include "resources.h"
#include "vicii-chip-model.h"
#include "vicii-cycle.h"
#include "vicii-color.h"
#include "vicii-mem.h"
#include "vicii-resources.h"
#include "vicii-timing.h"
#include "vicii.h"
#include "viciitypes.h"
#include "video.h"
#include "vsync.h"


vicii_resources_t vicii_resources;
static video_chip_cap_t video_chip_cap;

static int next_border_mode;

static void on_vsync_set_border_mode(void *unused)
{
    if (vicii_resources.border_mode != next_border_mode) {
        vicii_resources.border_mode = next_border_mode;
        /* this works because vicii-timing.c only handles borders in
           viciisc. */
        vicii_change_timing(0, vicii_resources.border_mode);
    }
}

static int set_border_mode(int val, void *param)
{
    switch (val) {
        case VICII_NORMAL_BORDERS:
        case VICII_FULL_BORDERS:
        case VICII_DEBUG_BORDERS:
        case VICII_NO_BORDERS:
            break;
        default:
            return -1;
    }

    next_border_mode = val;
    vsync_on_vsync_do(on_vsync_set_border_mode, NULL);

    return 0;
}

static int set_sprite_sprite_collisions_enabled(int val, void *param)
{
    vicii_resources.sprite_sprite_collisions_enabled = val;
    return 0;
}

static int set_sprite_background_collisions_enabled(int val, void *param)
{
    vicii_resources.sprite_background_collisions_enabled = val;
    return 0;
}

static int set_vsp_bug_enabled(int val, void *param)
{
    vicii_resources.vsp_bug_enabled = val;
    vicii_init_vsp_bug();
    return 0;
}

extern int vicii_kawari_raster_palettes;
static int set_kawari_raster_palettes(int val, void *param)
{
    vicii_kawari_raster_palettes = val ? 1 : 0;
    return 0;
}

static int set_kawari_yuv(int val, void *param)
{
    vicii_resources.kawari_yuv = val ? 1 : 0;
    vicii_kawari_set_color_mode(vicii_resources.kawari_yuv);
    return 0;
}

struct vicii_model_info_s {
    int video;
    int luma;
};

static const struct vicii_model_info_s vicii_info[] = {
    /* VICII_MODEL_6569: PAL, 63 cycle, 9 luma, "old" */
    { MACHINE_SYNC_PAL, 1 },

    /* VICII_MODEL_8565: PAL, 63 cycle, 9 luma, "new" */
    { MACHINE_SYNC_PAL, 1 },

    /* VICII_MODEL_6569R1: PAL, 63 cycle, 5 luma, "old" */
    { MACHINE_SYNC_PAL, 0 },

    /* VICII_MODEL_6567: NTSC, 65 cycle, 9 luma, "old" */
    { MACHINE_SYNC_NTSC, 1 },

    /* VICII_MODEL_8562: NTSC, 65 cycle, 9 luma, "new" */
    { MACHINE_SYNC_NTSC, 1 },

    /* VICII_MODEL_6567R56A: NTSC, 64 cycle, 5? luma, "old" */
    { MACHINE_SYNC_NTSCOLD, 0 },

    /* VICII_MODEL_6572: PAL-N, 65 cycle, 9? luma, "?" */
    { MACHINE_SYNC_PALN, 1 }
};

/* Kawari: the gamma at which the palette is shown unchanged depends on the
   video standard (VICE uses 2.8 for PAL, 2.2 for NTSC). Make it the
   default for the selected model, and move a gamma still at the other
   standard's neutral value along with it. */
#define KAWARI_GAMMA_PAL  2800
#define KAWARI_GAMMA_NTSC 2200

static void kawari_follow_neutral_gamma(int model)
{
    int target, other, cur;

    if (vicii_info[model].video == MACHINE_SYNC_NTSC
        || vicii_info[model].video == MACHINE_SYNC_NTSCOLD) {
        target = KAWARI_GAMMA_NTSC;
        other = KAWARI_GAMMA_PAL;
    } else {
        target = KAWARI_GAMMA_PAL;
        other = KAWARI_GAMMA_NTSC;
    }
    if (resources_set_default_int("VICIIColorGamma", target) < 0) {
        return;
    }
    if (resources_get_int("VICIIColorGamma", &cur) == 0 && cur == other) {
        resources_set_int("VICIIColorGamma", target);
    }
}

static int set_model(int model, void *param)
{
    int old;

    switch (model) {
        case VICII_MODEL_6569:
        case VICII_MODEL_8565:
        case VICII_MODEL_6569R1:
        case VICII_MODEL_6567:
        case VICII_MODEL_8562:
        case VICII_MODEL_6567R56A:
        case VICII_MODEL_6572:
            break;
        default:
            return -1;
    }

    old = vicii_resources.model;
    vicii_resources.model = model;

    if (model != old) {
        vicii_chip_model_init();
        resources_set_int("MachineVideoStandard", vicii_info[model].video);
        kawari_follow_neutral_gamma(model);
    }

    return 0;
}

static const resource_int_t resources_int[] =
{
    { "VICIIKawariRasterPalette", 1, RES_EVENT_NO, NULL,
      &vicii_kawari_raster_palettes, set_kawari_raster_palettes, NULL },
    { "VICIIBorderMode", VICII_NORMAL_BORDERS, RES_EVENT_SAME, NULL,
      &vicii_resources.border_mode,
      set_border_mode, NULL },
    { "VICIICheckSsColl", 1, RES_EVENT_SAME, NULL,
      &vicii_resources.sprite_sprite_collisions_enabled,
      set_sprite_sprite_collisions_enabled, NULL },
    { "VICIICheckSbColl", 1, RES_EVENT_SAME, NULL,
      &vicii_resources.sprite_background_collisions_enabled,
      set_sprite_background_collisions_enabled, NULL },
    { "VICIIVSPBug", 0, RES_EVENT_SAME, NULL,
      &vicii_resources.vsp_bug_enabled,
      set_vsp_bug_enabled, NULL },
    { "VICIIKawariYUV", 0, RES_EVENT_SAME, NULL,
      &vicii_resources.kawari_yuv,
      set_kawari_yuv, NULL },
    RESOURCE_INT_LIST_END
};

static resource_int_t resources_int2[] =
{
    { "VICIIModel", VICII_MODEL_6569, RES_EVENT_NO, NULL,
      &vicii_resources.model,
      set_model, NULL },
    RESOURCE_INT_LIST_END
};

static int kawari_set_neutral_color_defaults(void)
{
    static const struct {
        const char *name;
        int value;
    } neutral[] = {
        { "VICIIColorSaturation", 1000 },
        { "VICIIColorContrast", 1000 },
        { "VICIIColorBrightness", 1000 },
        { "VICIIColorGamma", KAWARI_GAMMA_PAL },
    };
    size_t i;

    for (i = 0; i < sizeof neutral / sizeof neutral[0]; i++) {
        if (resources_set_default_int(neutral[i].name, neutral[i].value) < 0
            || resources_set_int(neutral[i].name, neutral[i].value) < 0) {
            return -1;
        }
    }
    return 0;
}

int vicii_resources_init(void)
{
    video_chip_cap.dsize_allowed = ARCHDEP_VICII_DSIZE;
    video_chip_cap.dsize_default = ARCHDEP_VICII_DSIZE;
    video_chip_cap.dsize_limit_width = 0;
    video_chip_cap.dsize_limit_height = 0;
    video_chip_cap.dscan_allowed = ARCHDEP_VICII_DSCAN;
    video_chip_cap.external_palette_name = "pepto-pal";
    video_chip_cap.double_buffering_allowed = ARCHDEP_VICII_DBUF;
    video_chip_cap.single_mode.sizex = 1;
    video_chip_cap.single_mode.sizey = 1;
    video_chip_cap.single_mode.rmode = VIDEO_RENDER_PAL_NTSC_1X1;
    video_chip_cap.double_mode.sizex = 2;
    video_chip_cap.double_mode.sizey = 2;
    video_chip_cap.double_mode.rmode = VIDEO_RENDER_PAL_NTSC_2X2;

    fullscreen_capability(&(video_chip_cap.fullscreen));

    vicii.video_chip_cap = &video_chip_cap;

    if ((machine_class == VICE_MACHINE_C64SC) ||
        (machine_class == VICE_MACHINE_SCPU64)){
        resources_int2[0].factory_value = VICII_MODEL_8565;
    }

    if (raster_resources_chip_init("VICII", &vicii.raster, &video_chip_cap) < 0) {
        return -1;
    }

    /* Kawari: the palette holds the exact RGB values the device outputs.
       The VIC-II defaults (125% saturation and contrast, gamma 2.2) are
       tuned for VICE's own C64 palettes and would show every Kawari colour
       brighter and more saturated than the program set it; fully
       saturated colours then also overflow the CRT colour tables
       ("cbcr vector too long"). Default to neutral settings instead:
       100% saturation, contrast and brightness, and the gamma at which the
       screen shows the programmed RGB values (2.8 for PAL, 2.2 for NTSC,
       see kawari_follow_neutral_gamma()). */
    if (kawari_set_neutral_color_defaults() < 0) {
        return -1;
    }

    if (resources_register_int(resources_int2) < 0) {
        return -1;
    }
    kawari_follow_neutral_gamma(vicii_resources.model);
    return resources_register_int(resources_int);
}

void vicii_comply_with_video_standard(int machine_sync)
{
    /* We're assuming that the model has a sensible value already
     * here, but that's an assumption we make everywhere so it's
     * probably fine */
    if (vicii_info[vicii_resources.model].video != machine_sync) {
        int newmodel;
        switch (machine_sync) {
        case MACHINE_SYNC_PAL:
            newmodel = VICII_MODEL_6569;
            break;
        case MACHINE_SYNC_NTSC:
            newmodel = VICII_MODEL_6567;
            break;
        case MACHINE_SYNC_NTSCOLD:
            newmodel = VICII_MODEL_6567R56A;
            break;
        case MACHINE_SYNC_PALN:
            newmodel = VICII_MODEL_6572;
            break;
        default:
            return;
        }
        resources_set_int("VICIIModel", newmodel);
    }
}
