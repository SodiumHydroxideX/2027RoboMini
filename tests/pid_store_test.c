/* Native C11 test, compile this translation unit alone with -Itests/mocks. */
#include <assert.h>
#include <stdio.h>
#include "../Peripherals/Chassis/pid_store.c"

Record __pid_a[SLOTS], __pid_b[SLOTS];
static int words_left = -1;
static bool unlocked, fail_erase;
static unsigned erases, writes;

int HAL_FLASH_Unlock(void) { unlocked = true; return HAL_OK; }
int HAL_FLASH_Lock(void) { unlocked = false; return HAL_OK; }
void FLASH_FlushCaches(void) {}

int HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *error)
{
	assert(unlocked && erase->NbSectors == 1 && erase->TypeErase == FLASH_TYPEERASE_SECTORS);
	assert(erase->Sector == FLASH_SECTOR_6 || erase->Sector == FLASH_SECTOR_7);
	assert(erase->Sector != current + 6);
	if (fail_erase)
	{
		*error = erase->Sector;
		return HAL_ERROR;
	}
	memset(erase->Sector == FLASH_SECTOR_6 ? __pid_a : __pid_b, 255, sizeof(__pid_a));
	++erases;
	return HAL_OK;
}

int HAL_FLASH_Program(unsigned type, uintptr_t address, uint32_t data)
{
	assert(unlocked && type == FLASH_TYPEPROGRAM_WORD && address % 4 == 0);
	if (!words_left) return HAL_ERROR;
	if (words_left > 0) --words_left;
	uint32_t old;
	memcpy(&old, (void *)address, 4);
	assert(old == UINT32_MAX);
	memcpy((void *)address, &data, 4);
	++writes;
	return HAL_OK;
}

int main(void)
{
	Gains original[LOOP_COUNT], loaded[LOOP_COUNT] = {0};
	for (int i = 0; i < LOOP_COUNT; ++i) original[i] = (Gains){100+i,20,3,i%2 ? -1 : 1};
	memset(__pid_a, 255, sizeof(__pid_a));
	memset(__pid_b, 255, sizeof(__pid_b));
	assert(!PidStore_Load(loaded));
	assert(PidStore_Save(original) && !unlocked);
	/* v1 flash stays in J1,J2,J4,J3 order even though the car faces USB. */
	assert(__pid_a[0].gains[0].kp == original[RIGHT_REAR].kp);
	assert(__pid_a[0].gains[1].kp == original[RIGHT_FRONT].kp);
	assert(__pid_a[0].gains[2].kp == original[LEFT_REAR].kp);
	assert(__pid_a[0].gains[3].kp == original[LEFT_FRONT].kp);
	assert(__pid_a[0].gains[YAW].kp == original[YAW].kp);
	assert(PidStore_Load(loaded) && !memcmp(loaded, original, sizeof(original)));
	assert(!strcmp(PidStore_Status(loaded), "saved"));
	unsigned initial = writes;
	assert(PidStore_Save(original) && writes == initial);
	for (unsigned i = 0; i < sizeof(Record)/4; ++i)
	{
		words_left = (int)i;
		loaded[YAW].kp = 1234;
		assert(!PidStore_Save(loaded) && !unlocked);
		assert(PidStore_Load(loaded) && !memcmp(original, loaded, sizeof(original)));
	}
	words_left = -1;
	loaded[0].ki++;
	assert(!strcmp(PidStore_Status(loaded), "dirty"));
	assert(PidStore_Save(loaded));
	__pid_a[next_slot[0]-1].gains[0].ki ^= 1;
	assert(PidStore_Load(loaded) && loaded[0].ki == original[0].ki);
	loaded[0].sign = 0;
	assert(!PidStore_Save(loaded));
	memcpy(loaded, original, sizeof(original));
	while (next_slot[1] < SLOTS)
	{
		loaded[0].kp++;
		assert(PidStore_Save(loaded));
	}
	memcpy(original, loaded, sizeof(original));
	loaded[0].kp++;
	fail_erase = true;
	assert(!PidStore_Save(loaded) && !unlocked);
	assert(PidStore_Load(loaded) && !memcmp(loaded, original, sizeof(original)));
	fail_erase = false;
	loaded[0].kp++;
	assert(PidStore_Save(loaded) && erases == 1);
	assert(PidStore_Load(original) && !memcmp(original, loaded, sizeof(original)));
	puts("PASS: PID flash reload, interrupted writes, CRC fallback, deduplication and bank rollover");
	return 0;
}
