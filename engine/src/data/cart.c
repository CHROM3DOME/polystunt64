/*
 * cart.c: the cartridge data loaded from the game's package.
 */
#include <stdio.h>
#include <stdlib.h>

#include "nshvc/nshvc.h"
#include "data/cart.h"

uint8_t cart[CART_SIZE];
#ifdef N64
uint32_t g_cart_bank_base[256];
uint16_t g_cart_bank_mask[256];
#endif

void cart_load(void)
{
#ifdef N64
    for (uint32_t b = 0; b < 256u; b++) {
        if (b < 0x40u) {
            g_cart_bank_base[b] = (b << 15) & (CART_SIZE - 1u);
            g_cart_bank_mask[b] = 0x7FFFu;
        } else {
            g_cart_bank_base[b] = ((b - 0x40u) << 16) & (CART_SIZE - 1u);
            g_cart_bank_mask[b] = 0xFFFFu;
        }
    }
#endif
    nshvc_asset a = nshvc_asset_open("cart.dat");
    uint32_t got = 0, n;

    /* a player who runs the program in the builder's game folder (the
       builder's copy of the game, without its data) is told to run the
       builder (GitHub issue 9) */
    if (!a.id) {
        fprintf(stderr, "PolyStunt 64: cart.dat is missing. Rebuild the ROM with the PolyStunt 64 converter and your own cartridge image.\n");
        exit(1);
    }
    while (got < CART_SIZE && (n = nshvc_asset_read(a, cart + got, CART_SIZE - got)) != 0)
        got += n;
    nshvc_asset_close(a);
    if (got < CART_SIZE) {
        fprintf(stderr, "PolyStunt 64: cart.dat is %u bytes, not %u: rebuild the ROM with the PolyStunt 64 converter.\n",
                (unsigned)got, (unsigned)CART_SIZE);
        exit(1);
    }
}
