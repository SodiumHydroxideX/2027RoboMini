#ifndef ROBOMINI_IMAGE_H
#define ROBOMINI_IMAGE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* F407VE sectors: 0 loader, 1..4 A, 5 B, 6..7 PID. First 512 B per slot
 * hold a manifest and three separate write-once state words. */
#define SLOT_A 0x08004000u
#define SLOT_B 0x08020000u
#define VECTOR_OFFSET 512u
#define IMAGE_LIMIT (80u * 1024u)
#define KEY_ADDRESS 0x08003fe0u
#define IMAGE_MAGIC 0x314f4d52u
#define READY_WORD 0x52454144u
#define TRIED_WORD 0x54524945u
#define GOOD_WORD  0x474f4f44u

typedef struct {
    uint32_t magic, base, generation, size;
    uint8_t tag[32];
    uint32_t ready, tried, good;
} Image;
_Static_assert(sizeof(Image) == 60, "OTA manifest layout");

void Image_Mac(const uint8_t key[32], const void *data, size_t size, uint8_t out[32]);
bool Image_Equal(const uint8_t a[32], const uint8_t b[32]);
bool Image_Check(const Image *im, uint32_t base, const void *payload, const uint8_t key[32]);
bool Image_Bootable(const Image *im);
#endif
