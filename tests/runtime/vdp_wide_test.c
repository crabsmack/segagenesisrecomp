/* genesis_vdp.c's extensions for wide margins, each with its control (off = unchanged):
 *   - the host's rewrite of a line's planes (gvdp_set_plane_hook; batched only)
 *   - signed sprite x (gvdp_set_signed_sprite_x)
 * Build with GENESIS_BATCHED_PLANES=0 and =1 (both plane paths). */
#include "genesis_vdp.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "line %d: %s\n", __LINE__, #c); exit(1); } } while (0)

static GVDP v;
static uint8_t row[GVDP_MAX_WIDTH], ref[GVDP_MAX_WIDTH];

static void wr(unsigned a, unsigned n) { gvdp_store_vram_word(&v, (uint16_t)a, (uint16_t)n); }

/* H40, display on, plane A $C000, B $E000, SAT $F800, H-scroll $FC00, 64x32 planes.
 * Tile t (1..15) is solid colour t. */
static void base(void)
{
    gvdp_init(&v);
    v.reg[1] = 0x40; v.reg[2] = 0x30; v.reg[4] = 0x07; v.reg[5] = 0x7C;
    v.reg[12] = 0x01; v.reg[13] = 0x3F; v.reg[16] = 0x01;
    for (int t = 1; t < 16; t++)
        memset(v.vram + t * 32, (t << 4) | t, 32);
    gvdp_set_ws_extra(0); gvdp_set_ws_canvas(0); gvdp_set_unlimited_sprites(0);
}

static void sprite(int i, int sx, int sy, int size, int next, unsigned attr)
{
    unsigned a = 0xF800 + i * 8;
    wr(a, (unsigned)(sy + 128)); wr(a + 2, (unsigned)((size << 8) | next));
    wr(a + 4, attr); wr(a + 6, (unsigned)(sx + 128));
}

static int render(int line) { memset(row, 0xEE, sizeof row); return gvdp_render_scanline(&v, line, row); }

static int s_hook_total, s_hook_offset, s_hook_calls;
static void paint_right(const GVDP *vdp, int line, int total, int offset, uint8_t *a, uint8_t *b)
{
    (void)vdp; (void)line; (void)b;
    s_hook_total = total; s_hook_offset = offset; s_hook_calls++;
    for (int x = 330; x < 340; x++) a[x + offset] = 0x40 | 7;   /* opaque, low priority */
    a[10 + offset] = 0;                                         /* nothing drawn there */
}

static void test_plane_hook(void)
{
    base();
    for (int c = 0; c < 64; c++) wr(0xC000 + c * 2, 3);         /* plane A: colour 3 */
    sprite(0, 332, 0, 0, 0, 0x0001);                            /* 8 px in the margin, in front */
    gvdp_set_ws_extra(40);
    render(0); memcpy(ref, row, 400);
    s_hook_calls = 0;
    int batched = !strcmp(gvdp_plane_implementation(), "BATCHED");
    CHECK(gvdp_set_plane_hook(paint_right) == batched);
    render(0);
    CHECK(s_hook_calls == batched);
    if (batched) {
        CHECK(s_hook_total == 400 && s_hook_offset == 40);
        for (int x = 0; x < 400; x++) {
            int sx = x - 40, want = ref[x];
            if (sx == 10) want = 0;
            else if (sx >= 330 && sx < 340 && !(sx >= 332 && sx < 340)) want = 7;
            CHECK(row[x] == want);
        }
        CHECK(row[40 + 332] == 1);                              /* the sprite over the painted pixel */
    }
    CHECK(gvdp_set_plane_hook(NULL) == 1);
    render(0);
    CHECK(!memcmp(ref, row, 400));                              /* off: as before */
    puts("plane hook: margin pixels rewritten under the sprites, off = unchanged");
}

static void test_signed_x(void)
{
    base();
    gvdp_set_ws_extra(88);                                      /* 496 px: screen x -88..407 */
    /* at VDP x 512 (screen 384): the hardware's 9-bit 0, which masks what follows it */
    sprite(0, 100, 0, 0, 1, 0x0001); sprite(1, 384, 0, 0, 2, 0x0002); sprite(2, 200, 0, 0, 0, 0x0003);
    CHECK(render(0) == 496);
    CHECK(row[88 + 100] == 1 && row[88 + 200] == 0);            /* the control: masked */
    gvdp_set_signed_sprite_x(1);
    CHECK(gvdp_signed_sprite_x() == 1);
    render(0);
    CHECK(row[88 + 100] == 1 && row[88 + 384] == 2 && row[88 + 200] == 3);
    /* the masking word masks, and is not drawn */
    wr(0xF800 + 8 + 6, GVDP_SPRITE_X_MASK);
    render(0);
    CHECK(row[88 + 100] == 1 && row[88 + 200] == 0);
    gvdp_set_signed_sprite_x(0);
    puts("signed sprite x: no masking at x 512, the masking word masks");
}

int main(void)
{
    printf("planes: %s\n", gvdp_plane_implementation());
    test_plane_hook();
    test_signed_x();
    puts("vdp_wide_test passed");
    return 0;
}
