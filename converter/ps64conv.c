/*
 * ps64conv - PolyStunt 64 ROM converter.
 *
 * Builds a playable polystunt64.z64 from the player's own cartridge image.
 * The program ships only the PolyStunt 64 engine (a code-only N64 ROM with an
 * empty 1 MiB data slot). The game data is read from the image you supply,
 * checked against a known SHA-1, and copied into that slot. Nothing from the
 * cartridge is stored in this program.
 *
 * Usage:  ps64conv <cartridge image> [output.z64]
 *
 * Exit codes: 0 success, 1 usage/IO error, 2 wrong input image, 3 internal check failed.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include "cart_map.h"
#include "rom_meta.h"

#define PS64_VERSION "1.0.0"

/* ---- embedded base ROM ------------------------------------------------- */

#ifndef PS64_BASE_ROM
#define PS64_BASE_ROM "polystunt64_base.z64"
#endif

#if defined(_WIN32)
#define PS64_RODATA ".section .rdata,\"dr\"\n"
#elif defined(__APPLE__)
#define PS64_RODATA ".section __TEXT,__const\n"
#else
#define PS64_RODATA ".section .rodata\n"
#endif

#if defined(__APPLE__)
#define PS64_SYM(x) "_" #x
#else
#define PS64_SYM(x) #x
#endif

__asm__(PS64_RODATA
        ".balign 16\n"
        ".globl " PS64_SYM(ps64_base_start) "\n"
        PS64_SYM(ps64_base_start) ":\n"
        ".incbin \"" PS64_BASE_ROM "\"\n"
        ".globl " PS64_SYM(ps64_base_end) "\n"
        PS64_SYM(ps64_base_end) ":\n"
        ".byte 0\n"
        ".text\n");

extern const uint8_t ps64_base_start[];
extern const uint8_t ps64_base_end[];

/* ---- SHA-1 ------------------------------------------------------------- */

typedef struct { uint32_t h[5]; uint64_t len; uint8_t buf[64]; size_t n; } sha1_ctx;

static uint32_t rol32(uint32_t x, int s) { return (x << s) | (x >> (32 - s)); }

static void sha1_block(sha1_ctx *c, const uint8_t *p)
{
    uint32_t w[80], a, b, d, e, f, k, t, cc;
    for (int i = 0; i < 16; i++)
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 80; i++)
        w[i] = rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    a = c->h[0]; b = c->h[1]; cc = c->h[2]; d = c->h[3]; e = c->h[4];
    for (int i = 0; i < 80; i++) {
        if (i < 20)      { f = (b & cc) | (~b & d);           k = 0x5A827999u; }
        else if (i < 40) { f = b ^ cc ^ d;                    k = 0x6ED9EBA1u; }
        else if (i < 60) { f = (b & cc) | (b & d) | (cc & d); k = 0x8F1BBCDCu; }
        else             { f = b ^ cc ^ d;                    k = 0xCA62C1D6u; }
        t = rol32(a, 5) + f + e + k + w[i];
        e = d; d = cc; cc = rol32(b, 30); b = a; a = t;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}

static void sha1(const uint8_t *data, size_t len, uint8_t out[20])
{
    sha1_ctx c = { { 0x67452301u, 0xEFCDAB89u, 0x98BADCFEu, 0x10325476u, 0xC3D2E1F0u }, 0, { 0 }, 0 };
    size_t i = 0;
    for (; i + 64 <= len; i += 64)
        sha1_block(&c, data + i);
    uint8_t tail[128] = { 0 };
    size_t r = len - i;
    memcpy(tail, data + i, r);
    tail[r] = 0x80;
    size_t tl = (r < 56) ? 64 : 128;
    uint64_t bits = (uint64_t)len * 8u;
    for (int j = 0; j < 8; j++)
        tail[tl - 1 - j] = (uint8_t)(bits >> (8 * j));
    sha1_block(&c, tail);
    if (tl == 128)
        sha1_block(&c, tail + 64);
    for (int j = 0; j < 5; j++) {
        out[4 * j] = (uint8_t)(c.h[j] >> 24); out[4 * j + 1] = (uint8_t)(c.h[j] >> 16);
        out[4 * j + 2] = (uint8_t)(c.h[j] >> 8); out[4 * j + 3] = (uint8_t)c.h[j];
    }
}

/* ---- SHA-256 ----------------------------------------------------------- */

static const uint32_t K256[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u,
};

static uint32_t ror32(uint32_t x, int s) { return (x >> s) | (x << (32 - s)); }

static void sha256_block(uint32_t h[8], const uint8_t *p)
{
    uint32_t w[64], a, b, c, d, e, f, g, hh;
    for (int i = 0; i < 16; i++)
        w[i] = (uint32_t)p[4 * i] << 24 | (uint32_t)p[4 * i + 1] << 16 | (uint32_t)p[4 * i + 2] << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ror32(w[i - 15], 7) ^ ror32(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = ror32(w[i - 2], 17) ^ ror32(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    a = h[0]; b = h[1]; c = h[2]; d = h[3]; e = h[4]; f = h[5]; g = h[6]; hh = h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = ror32(e, 6) ^ ror32(e, 11) ^ ror32(e, 25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = hh + S1 + ch + K256[i] + w[i];
        uint32_t S0 = ror32(a, 2) ^ ror32(a, 13) ^ ror32(a, 22);
        uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
        uint32_t t2 = S0 + mj;
        hh = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
}

static void sha256(const uint8_t *data, size_t len, uint8_t out[32])
{
    uint32_t h[8] = { 0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
                      0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    size_t i = 0;
    for (; i + 64 <= len; i += 64)
        sha256_block(h, data + i);
    uint8_t tail[128] = { 0 };
    size_t r = len - i;
    memcpy(tail, data + i, r);
    tail[r] = 0x80;
    size_t tl = (r < 56) ? 64 : 128;
    uint64_t bits = (uint64_t)len * 8u;
    for (int j = 0; j < 8; j++)
        tail[tl - 1 - j] = (uint8_t)(bits >> (8 * j));
    sha256_block(h, tail);
    if (tl == 128)
        sha256_block(h, tail + 64);
    for (int j = 0; j < 8; j++) {
        out[4 * j] = (uint8_t)(h[j] >> 24); out[4 * j + 1] = (uint8_t)(h[j] >> 16);
        out[4 * j + 2] = (uint8_t)(h[j] >> 8); out[4 * j + 3] = (uint8_t)h[j];
    }
}

static void to_hex(const uint8_t *d, size_t n, char *out)
{
    static const char hx[] = "0123456789abcdef";
    for (size_t i = 0; i < n; i++) {
        out[2 * i] = hx[d[i] >> 4];
        out[2 * i + 1] = hx[d[i] & 15];
    }
    out[2 * n] = 0;
}

/* ---- helpers ----------------------------------------------------------- */

static int g_pause_on_exit = 0;

static int finish(int code)
{
    if (g_pause_on_exit) {
        printf("\nPress Enter to close this window...");
        fflush(stdout);
        (void)getchar();
    }
    return code;
}

static uint8_t *read_file(const char *path, size_t *out_len, size_t max_len)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return NULL;
    uint8_t *buf = malloc(max_len + 1);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    size_t n = fread(buf, 1, max_len + 1, f);
    fclose(f);
    *out_len = n;
    return buf;
}

/* Output path: argv[2] if given, otherwise polystunt64.z64 beside the input. */
static char *default_output(const char *in)
{
    const char *name = "polystunt64.z64";
    const char *slash = NULL;
    for (const char *p = in; *p; p++)
        if (*p == '/' || *p == '\\')
            slash = p;
    size_t dir = slash ? (size_t)(slash - in + 1) : 0;
    char *out = malloc(dir + strlen(name) + 1);
    if (!out)
        return NULL;
    memcpy(out, in, dir);
    strcpy(out + dir, name);
    return out;
}

static void usage(void)
{
    printf("ps64conv %s - PolyStunt 64 ROM converter\n\n"
           "Usage: ps64conv <cartridge image> [output.z64]\n\n"
           "  <cartridge image>  your own dump of the original cartridge (.sfc/.smc,\n"
           "                     with or without a 512-byte copier header)\n"
           "  [output.z64]       default: polystunt64.z64 next to the input file\n\n"
           "Expected input SHA-1 (headerless): %s\n", PS64_VERSION, PS64_SRC_SHA1);
}

int main(int argc, char **argv)
{
#ifdef _WIN32
    {
        DWORD procs[2];
        /* launched by double-click / drag-and-drop: we are the only process on the console */
        if (GetConsoleProcessList(procs, 2) <= 1)
            g_pause_on_exit = 1;
    }
#endif
    if (argc < 2 || argc > 3 || !strcmp(argv[1], "-h") || !strcmp(argv[1], "--help")) {
        usage();
        return finish(argc < 2 ? 1 : (argc > 3 ? 1 : 0));
    }
    if (!strcmp(argv[1], "--version")) {
        printf("ps64conv %s\n", PS64_VERSION);
        return 0;
    }

    /* 1. the embedded engine ROM is intact */
    size_t base_len = (size_t)(ps64_base_end - ps64_base_start);
    uint8_t digest[32];
    char hex[65];
    if (base_len != PS64_ROM_SIZE) {
        fprintf(stderr, "error: embedded base ROM has the wrong size (%zu)\n", base_len);
        return finish(3);
    }
    sha256(ps64_base_start, base_len, digest);
    to_hex(digest, 32, hex);
    if (strcmp(hex, PS64_BASE_SHA256) != 0) {
        fprintf(stderr, "error: embedded base ROM is corrupt\n");
        return finish(3);
    }
    if (memcmp(ps64_base_start + PS64_SLOT_OFFSET, PS64_SLOT_MAGIC, PS64_SLOT_MAGIC_LEN) != 0) {
        fprintf(stderr, "error: data slot marker not found in base ROM\n");
        return finish(3);
    }

    /* 2. read and check the player's cartridge image */
    size_t in_len = 0;
    uint8_t *in = read_file(argv[1], &in_len, 8u << 20);
    if (!in) {
        fprintf(stderr, "error: cannot read '%s'\n", argv[1]);
        return finish(1);
    }
    const uint8_t *rom = in;
    size_t rom_len = in_len;
    if (rom_len == PS64_CART_SIZE + 512u) {
        rom += 512;           /* copier header */
        rom_len -= 512;
    }
    if (rom_len != PS64_CART_SIZE) {
        fprintf(stderr, "error: '%s' is %zu bytes; expected %u (or %u with a copier header).\n",
                argv[1], in_len, (unsigned)PS64_CART_SIZE, (unsigned)PS64_CART_SIZE + 512u);
        free(in);
        return finish(2);
    }
    uint8_t d1[20];
    char h1[41];
    sha1(rom, rom_len, d1);
    to_hex(d1, 20, h1);
    if (strcmp(h1, PS64_SRC_SHA1) != 0) {
        fprintf(stderr, "error: this is not the expected cartridge image.\n"
                        "  got SHA-1:      %s\n  expected SHA-1: %s\n"
                        "Use an unmodified dump of the correct cartridge revision.\n", h1, PS64_SRC_SHA1);
        free(in);
        return finish(2);
    }

    /* 3. keep only the data ranges the engine reads */
    uint8_t *cart = calloc(1, PS64_CART_SIZE);
    uint8_t *out = malloc(PS64_ROM_SIZE);
    if (!cart || !out) {
        fprintf(stderr, "error: out of memory\n");
        return finish(1);
    }
    for (size_t i = 0; i < sizeof(ps64_cart_ranges) / sizeof(ps64_cart_ranges[0]); i++) {
        uint32_t s = ps64_cart_ranges[i][0], e = ps64_cart_ranges[i][1];
        memcpy(cart + s, rom + s, e - s);
    }
    free(in);
    sha256(cart, PS64_CART_SIZE, digest);
    to_hex(digest, 32, hex);
    if (strcmp(hex, PS64_CART_SHA256) != 0) {
        fprintf(stderr, "error: extracted data does not match (internal check)\n");
        return finish(3);
    }

    /* 4. assemble and verify the final ROM */
    memcpy(out, ps64_base_start, PS64_ROM_SIZE);
    memcpy(out + PS64_SLOT_OFFSET, cart, PS64_CART_SIZE);
    free(cart);
    sha256(out, PS64_ROM_SIZE, digest);
    to_hex(digest, 32, hex);
    if (strcmp(hex, PS64_FULL_SHA256) != 0) {
        fprintf(stderr, "error: output ROM failed verification (internal check)\n");
        return finish(3);
    }

    char *out_path = (argc == 3) ? argv[2] : default_output(argv[1]);
    if (!out_path) {
        fprintf(stderr, "error: out of memory\n");
        return finish(1);
    }
    FILE *f = fopen(out_path, "wb");
    if (!f || fwrite(out, 1, PS64_ROM_SIZE, f) != PS64_ROM_SIZE || fclose(f) != 0) {
        fprintf(stderr, "error: cannot write '%s'\n", out_path);
        return finish(1);
    }
    free(out);
    printf("OK: wrote %s (%u bytes)\n    sha256 %s\n", out_path, (unsigned)PS64_ROM_SIZE, hex);
    return finish(0);
}
