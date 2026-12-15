#include "ota.h"
#include "image.h"
#include "cmd.h"
#include "chassis.h"
#include <stdio.h>
#include <string.h>

#define HERE (FLASH_BASE + VECT_TAB_OFFSET - VECTOR_OFFSET)
#define TARGET (HERE == SLOT_A ? SLOT_B : SLOT_A)
_Static_assert(HERE == SLOT_A || HERE == SLOT_B, "bad OTA address");
static const Image *const current = (const Image *)HERE;
static const uint8_t *const key = (const uint8_t *)KEY_ADDRESS;
static uint32_t payload[IMAGE_LIMIT / 4];
static Image pending;
static uint32_t received, last_rx;
static bool active;

bool Ota_Locked(void)
{
    if (active && HAL_GetTick() - last_rx > 30000u) active = false;
    return active || current->good != GOOD_WORD;
}

static bool decimal(const char *s, uint32_t *v)
{
    *v = 0;
    if (!*s) return false;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        *v = *v * 10 + (*s - '0');
        if (*v > IMAGE_LIMIT) return false;
    }
    return true;
}

static int nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool decode(const char *s, uint8_t *out, unsigned bytes)
{
    if (strlen(s) != bytes * 2) return false;
    for (unsigned i=0; i<bytes; ++i) {
        int hi = nibble(*s++), lo = nibble(*s++);
        if (hi < 0 || lo < 0) return false;
        out[i] = (hi << 4) | lo;
    }
    return true;
}

static bool authorized(const char *action, const Image *im, const char *hex)
{
    uint8_t buf[56], actual[32], expected[32];
    size_t n = strlen(action);
    if (!decode(hex,actual,32)) return false;
    memcpy(buf,action,n);
    memcpy(buf+n,im,48);
    Image_Mac(key,buf,n+48,expected);
    return Image_Equal(actual,expected);
}

static void info(void)
{
    static const char hex[] = "0123456789abcdef";
    char digest[65], reply[120];
    for (unsigned i=0; i<32; ++i) {
        digest[2*i] = hex[current->tag[i] >> 4];
        digest[2*i+1] = hex[current->tag[i] & 15];
    }
    digest[64]=0;
    snprintf(reply,sizeof(reply),"OTA INFO %c %lu %lu %s %s\r\n",
             HERE==SLOT_A ? 'A' : 'B', (unsigned long)current->generation,
             (unsigned long)current->size,digest,current->good==GOOD_WORD ? "GOOD" : "TRIAL");
    UART_DMA_QueueString(reply);
}

static void next(void)
{
    char reply[32];
    last_rx = HAL_GetTick();
    snprintf(reply,sizeof(reply),"OTA NEXT %lu\r\n",(unsigned long)received);
    UART_DMA_QueueString(reply);
}

static bool program(uint32_t addr, const void *data, size_t bytes)
{
    for (size_t i=0; i<bytes; i+=4) {
        uint32_t word;
        memcpy(&word,(const uint8_t *)data+i,4);
        if (word!=UINT32_MAX &&
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,addr+i,word)!=HAL_OK) return false;
    }
    return true;
}

static bool marker(uint32_t addr, uint32_t word)
{
    if (*(volatile uint32_t *)addr != UINT32_MAX || !program(addr,&word,4)) return false;
    FLASH_FlushCaches();
    return *(volatile uint32_t *)addr == word;
}

/* Called only by the chassis task while stationary, after full RAM validation. */
static bool install(void)
{
    FLASH_EraseInitTypeDef erase = {
        .TypeErase=FLASH_TYPEERASE_SECTORS, .VoltageRange=FLASH_VOLTAGE_RANGE_3,
        .Sector=TARGET==SLOT_A ? FLASH_SECTOR_1 : FLASH_SECTOR_5,
        .NbSectors=TARGET==SLOT_A ? 4 : 1
    };
    uint32_t error;
    if (HAL_FLASH_Unlock()!=HAL_OK) return false;
    bool ok = HAL_FLASHEx_Erase(&erase,&error)==HAL_OK &&
              program(TARGET,&pending,offsetof(Image,ready)) &&
              program(TARGET+VECTOR_OFFSET,payload,pending.size);
    FLASH_FlushCaches();
    const Image *stored = (const Image *)TARGET;
    ok = ok && stored->tried==UINT32_MAX && stored->good==UINT32_MAX &&
         !memcmp(stored,&pending,offsetof(Image,ready)) &&
         Image_Check(stored,TARGET,(const void *)(TARGET+VECTOR_OFFSET),key) &&
         marker(TARGET+offsetof(Image,ready),READY_WORD);
    return HAL_FLASH_Lock()==HAL_OK && ok;
}

void Ota_Command(int argc, char **argv)
{
    Ota_Locked();
    if (argc==2 && !strcmp(argv[1],"info")) { info(); return; }
    if (Chassis_IsMoving()) { UART_DMA_QueueString("OTA ERR moving\r\n"); return; }
    if (argc==3 && !strcmp(argv[1],"confirm") && authorized("confirm",current,argv[2])) {
        bool ok = current->good==GOOD_WORD;
        if (!ok && current->tried==TRIED_WORD && HAL_FLASH_Unlock()==HAL_OK) {
            ok = marker(HERE+offsetof(Image,good),GOOD_WORD);
            ok = HAL_FLASH_Lock()==HAL_OK && ok;
        }
        UART_DMA_QueueString(ok ? "OTA GOOD\r\n" : "OTA ERR confirm\r\n");
        return;
    }
    if (current->good!=GOOD_WORD) { UART_DMA_QueueString("OTA ERR trial\r\n"); return; }
    if (argc==5 && !strcmp(argv[1],"begin")) {
        Image im = {.magic=IMAGE_MAGIC, .base=TARGET, .generation=current->generation+1};
        if (!im.generation || !decimal(argv[2],&im.size) || im.size<392 || im.size%4 ||
            !decode(argv[3],im.tag,32) || !authorized("begin",&im,argv[4])) {
            UART_DMA_QueueString("OTA ERR auth\r\n");
            return;
        }
        pending = im;
        active = true;
        received = 0;
        next();
        return;
    }
    if (!active) { UART_DMA_QueueString("OTA ERR inactive\r\n"); return; }
    if (argc==4 && !strcmp(argv[1],"put")) {
        uint32_t offset;
        size_t n = strlen(argv[3])/2;
        if (!decimal(argv[2],&offset) || !n || n>384 || offset>pending.size ||
            n>pending.size-offset) goto invalid;
        /* On a lost ACK report the accepted offset without writing twice. */
        if (offset==received) {
            if (!decode(argv[3],(uint8_t *)payload+offset,n)) goto invalid;
            received += n;
        }
        next();
        return;
    }
    if (argc==2 && !strcmp(argv[1],"finish") && received==pending.size) {
        active = false;
        if (!Image_Check(&pending,TARGET,payload,key)) {
            UART_DMA_QueueString("OTA ERR digest\r\n");
            return;
        }
        if (install()) NVIC_SystemReset();
        UART_DMA_QueueString("OTA ERR flash\r\n");
        return;
    }
invalid:
    UART_DMA_QueueString("OTA ERR request\r\n");
}
