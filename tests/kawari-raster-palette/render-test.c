/* SPDX-License-Identifier: GPL-2.0-or-later
 * Exercise the production live converters without a window or screenshot driver.
 */
#include "vice.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "video.h"
#include "../../src/viciisc/vicii-color.h"
#include "render1x1.h"
#include "render2x2.h"
#include "renderscale2x.h"
#include "render1x1pal.h"
#include "render1x1ntsc.h"
#include "render2x2pal.h"
#include "render2x2palu.h"
#include "render2x2ntsc.h"

enum { WIDTH = 32, HEIGHT = 200, ROWS = 206, PITCH = 64, OUTPITCH = 80 };
static video_render_config_t config;
static video_raster_palette_t rows[ROWS];
static uint8_t source[ROWS * PITCH];
static uint32_t output[(HEIGHT * 2 + 16) * OUTPITCH];
static uint32_t reference[(HEIGHT * 2 + 16) * OUTPITCH];

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #c); exit(1); \
} } while (0)

static void initialize(void)
{
    unsigned int y, x, i;
    memset(&config, 0, sizeof(config));
    memset(rows, 0, sizeof(rows));
    memset(output, 0, sizeof(output));
    config.readable = 1;
    config.video_resources.pal_scanlineshade = 750;
    config.video_resources.pal_oddlines_offset = 1000;
    for (i = 0; i < 768; i++) {
        unsigned int v = i < 256 ? 0 : i > 511 ? 255 : i - 256;
        config.color_tables.gamma_red[i] = v << 16;
        config.color_tables.gamma_grn[i] = v << 8;
        config.color_tables.gamma_blu[i] = v;
        config.color_tables.gamma_red_fac[i * 2] = v << 16;
        config.color_tables.gamma_grn_fac[i * 2] = v << 8;
        config.color_tables.gamma_blu_fac[i * 2] = v;
        config.color_tables.gamma_red_fac[i * 2 + 1] = v << 16;
        config.color_tables.gamma_grn_fac[i * 2 + 1] = v << 8;
        config.color_tables.gamma_blu_fac[i * 2 + 1] = v;
    }
    for (y = 0; y < ROWS; y++) {
        rows[y].valid = 1;
        rows[y].physical_colors[0] = 0x100 + y;
        rows[y].physical_colors[1] = ((y + 1) << 16) | 0x11;
        rows[y].physical_colors[2] = ((y + 1) << 16) | 0x22;
        rows[y].ytableh[1] = (y % 100 + 20) << 15;
        rows[y].ytableh[2] = (y % 100 + 110) << 15;
        for (x = 0; x < PITCH; x++) source[y * PITCH + x] = x < 24 ? 1 : 2;
    }
    config.color_tables.raster_palettes = rows;
    config.color_tables.raster_palette_lines = ROWS;
}

static void check_pixels(unsigned int scale, unsigned int blank)
{
    unsigned int x, y;
    for (y = 0; y < HEIGHT * scale; y++) {
        const video_raster_palette_t *row = &rows[2 + y / scale];
        for (x = 0; x < WIDTH * scale; x++) {
            unsigned int index = x < WIDTH * scale / 2 ? 1 : 2;
            if (blank && (y & 1)) index = 0;
            CHECK(output[(y + 2) * OUTPITCH + x + 2] == row->physical_colors[index]);
        }
    }
}

static void unfiltered(void)
{
    initialize();
    render_32_1x1_04(&config.color_tables, source, (uint8_t *)output,
        WIDTH, HEIGHT, 8, 2, 2, 2, PITCH, OUTPITCH * 4);
    check_pixels(1, 0);
    render_32_2x2(&config.color_tables, source, (uint8_t *)output,
        WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4, 1, &config);
    check_pixels(2, 0);
    render_32_2x2(&config.color_tables, source, (uint8_t *)output,
        WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4, 0, &config);
    check_pixels(2, 1);
    render_32_scale2x(&config.color_tables, source, (uint8_t *)output,
        WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4);
    check_pixels(2, 0);

    /* A cropped refresh must use source y, not destination y or row zero. */
    render_32_1x1_04(&config.color_tables, source, (uint8_t *)output,
        9, 7, 8, 17, 3, 5, PITCH, OUTPITCH * 4);
    CHECK(output[5 * OUTPITCH + 3] == rows[17].physical_colors[1]);
    CHECK(output[11 * OUTPITCH + 3] == rows[23].physical_colors[1]);

    /* Startup/invalid rows and chips without scanline palettes use old tables. */
    config.color_tables.physical_colors[1] = 0x123456;
    rows[17].valid = 0;
    render_32_1x1_04(&config.color_tables, source, (uint8_t *)output,
        1, 1, 8, 17, 0, 0, PITCH, OUTPITCH * 4);
    CHECK(output[0] == 0x123456);
    config.color_tables.raster_palettes = NULL;
    render_32_1x1_04(&config.color_tables, source, (uint8_t *)output,
        1, 1, 8, 2, 0, 0, PITCH, OUTPITCH * 4);
    CHECK(output[0] == 0x123456);
    puts("PASS: 400 row colors, 1x1/2x2, blank scanlines, Scale2x, crop and fallback");
}

static void filtered_render(unsigned int mode)
{
    switch (mode) {
        case 0: render_32_1x1_pal(&config.color_tables, source, (uint8_t *)output,
            WIDTH, HEIGHT, 8, 2, 2, 2, PITCH, OUTPITCH * 4, &config); break;
        case 1: render_32_1x1_ntsc(&config.color_tables, source, (uint8_t *)output,
            WIDTH, HEIGHT, 8, 2, 2, 2, PITCH, OUTPITCH * 4); break;
        case 2: render_32_2x2_pal(&config.color_tables, source, (uint8_t *)output,
            WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4, 0, 1000, &config); break;
        case 3: render_32_2x2_pal_u(&config.color_tables, source, (uint8_t *)output,
            WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4, 0, 1000, &config); break;
        case 4: render_32_2x2_ntsc(&config.color_tables, source, (uint8_t *)output,
            WIDTH * 2, HEIGHT * 2, 8, 2, 2, 2, PITCH, OUTPITCH * 4, 0, 1000, &config); break;
    }
}

static void filtered(unsigned int mode)
{
    unsigned int y, changes = 0;
    initialize();
    filtered_render(mode);
    for (y = 4; y < HEIGHT; y++) {
        unsigned int stride = mode < 2 ? 1 : 2;
        if (output[(y * stride + 2) * OUTPITCH + 10] !=
            output[((y - 1) * stride + 2) * OUTPITCH + 10]) changes++;
    }
    CHECK(changes > 80);
    /* Constant palettes must remain identical to the pre-existing path. */
    for (y = 0; y < ROWS; y++) rows[y] = rows[2];
    memcpy(config.color_tables.physical_colors, rows[2].physical_colors, sizeof(rows[2].physical_colors));
    memcpy(config.color_tables.ytableh, rows[2].ytableh, sizeof(rows[2].ytableh));
    memcpy(config.color_tables.ytablel, rows[2].ytablel, sizeof(rows[2].ytablel));
    memcpy(config.color_tables.cbtable, rows[2].cbtable, sizeof(rows[2].cbtable));
    memcpy(config.color_tables.cbtable_odd, rows[2].cbtable_odd, sizeof(rows[2].cbtable_odd));
    memcpy(config.color_tables.crtable, rows[2].crtable, sizeof(rows[2].crtable));
    memcpy(config.color_tables.crtable_odd, rows[2].crtable_odd, sizeof(rows[2].crtable_odd));
    memcpy(config.color_tables.cutable, rows[2].cutable, sizeof(rows[2].cutable));
    memcpy(config.color_tables.cutable_odd, rows[2].cutable_odd, sizeof(rows[2].cutable_odd));
    memcpy(config.color_tables.cvtable, rows[2].cvtable, sizeof(rows[2].cvtable));
    memcpy(config.color_tables.cvtable_odd, rows[2].cvtable_odd, sizeof(rows[2].cvtable_odd));
    memset(output, 0, sizeof(output));
    filtered_render(mode);
    memcpy(reference, output, sizeof(output));
    config.color_tables.raster_palettes = NULL;
    memset(output, 0, sizeof(output));
    filtered_render(mode);
    CHECK(!memcmp(reference, output, sizeof(output)));
    printf("PASS: CRT renderer %u retains row luma and constant-palette output\n", mode);
}

int main(void)
{
    unsigned int mode;
    CHECK(kawari_palette_source_line(52, 312, 0) == 51);
    CHECK(kawari_palette_source_line(251, 312, 0) == 250);
    CHECK(kawari_palette_source_line(0, 312, 0) == 311);
    CHECK(kawari_palette_source_line(0, 263, 0) == 262);
    CHECK(kawari_palette_source_line(1, 263, 0) == 0);
    CHECK(kawari_palette_source_line(52, 312, 1) == 52);
    CHECK(kawari_palette_source_line(0, 312, 1) == 0);
    puts("PASS: RGB buffered-row mapping, PAL/NTSC wrap, native composite mapping");
    unfiltered();
    for (mode = 0; mode < 5; mode++) filtered(mode);
    return 0;
}
