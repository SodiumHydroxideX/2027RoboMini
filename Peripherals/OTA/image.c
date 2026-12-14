#include "image.h"
#include <string.h>

/* RFC 7693, BLAKE2s-256 with a fixed 32-byte key. F407 is little endian.
 * Inputs are bounded by one slot, so the upper counter word is always zero. */
static const uint32_t iv[8] = {
    0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,
    0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19
};
static const uint8_t order[10][16] = {
    {0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15},
    {14,10,4,8,9,15,13,6,1,12,0,2,11,7,5,3},
    {11,8,12,0,5,2,15,13,10,14,3,6,7,1,9,4},
    {7,9,3,1,13,12,11,14,2,6,5,10,4,0,15,8},
    {9,0,5,7,2,4,10,15,14,1,11,12,6,8,3,13},
    {2,12,6,10,0,11,8,3,4,13,7,5,15,14,1,9},
    {12,5,1,15,14,13,4,10,0,7,6,3,9,2,8,11},
    {13,11,7,14,12,1,3,9,5,0,15,4,8,6,2,10},
    {6,15,14,9,11,3,0,8,12,2,13,7,1,4,10,5},
    {10,2,8,4,7,6,1,5,15,11,9,14,3,12,13,0}
};

static uint32_t rot(uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }

static void mix(uint32_t *v, int a,int b,int c,int d,uint32_t x,uint32_t y)
{
    v[a] += v[b] + x; v[d] = rot(v[d] ^ v[a], 16);
    v[c] += v[d];     v[b] = rot(v[b] ^ v[c], 12);
    v[a] += v[b] + y; v[d] = rot(v[d] ^ v[a], 8);
    v[c] += v[d];     v[b] = rot(v[b] ^ v[c], 7);
}

static void compress(uint32_t *h, const uint32_t *m, uint32_t count, bool last)
{
    uint32_t v[16];
    memcpy(v, h, 32);
    memcpy(v + 8, iv, 32);
    v[12] ^= count;
    if (last) v[14] = ~v[14];
    for (unsigned r=0; r<10; ++r) {
        const uint8_t *s = order[r];
        for (unsigned i=0; i<4; ++i)
            mix(v,i,i+4,i+8,i+12,m[s[i*2]],m[s[i*2+1]]);
        for (unsigned i=0; i<4; ++i)
            mix(v,i,4+(i+1)%4,8+(i+2)%4,12+(i+3)%4,m[s[8+i*2]],m[s[9+i*2]]);
    }
    for (unsigned i=0; i<8; ++i) h[i] ^= v[i] ^ v[i+8];
}

void Image_Mac(const uint8_t key[32], const void *data, size_t size, uint8_t out[32])
{
    uint32_t h[8], block[16] = {0}, total=64;
    const uint8_t *p=data;
    memcpy(h,iv,32);
    h[0] ^= 0x01012020u;
    memcpy(block,key,32);
    compress(h,block,total,size==0);
    while (size) {
        unsigned n = size < 64 ? (unsigned)size : 64;
        if (n < 64) memset(block,0,sizeof(block));
        memcpy(block,p,n);
        total+=n; p+=n; size-=n;
        compress(h,block,total,size==0);
    }
    memcpy(out,h,32);
}

bool Image_Equal(const uint8_t a[32], const uint8_t b[32])
{
    unsigned diff=0;
    for (unsigned i=0; i<32; ++i) diff |= a[i]^b[i];
    return diff==0;
}

bool Image_Check(const Image *im, uint32_t base, const void *payload, const uint8_t key[32])
{
    if ((base!=SLOT_A && base!=SLOT_B) || im->base!=base || im->magic!=IMAGE_MAGIC ||
        !im->generation || im->size<392 || im->size>IMAGE_LIMIT || (im->size & 3)) return false;
    uint32_t vec[2];
    memcpy(vec,payload,sizeof(vec));
    if (vec[0]!=0x20020000 || !(vec[1]&1) || vec[1]<base+VECTOR_OFFSET+392 ||
        vec[1]>=base+VECTOR_OFFSET+im->size) return false;
    /* Bind board format, slot, generation and byte count to the payload. */
    uint8_t buf[48], tag[32];
    memcpy(buf,im,16);
    Image_Mac(key,payload,im->size,buf+16);
    Image_Mac(key,buf,sizeof(buf),tag);
    return Image_Equal(tag,im->tag);
}

bool Image_Bootable(const Image *im)
{
    return im->ready==READY_WORD && (im->good==GOOD_WORD ||
        (im->tried==UINT32_MAX && im->good==UINT32_MAX));
}
