#include "pid_store.h"
#include "stm32f4xx_hal.h"
#include <stddef.h>
#include <string.h>

/* STM32F407VE, RM0090 flash organization. Old bank survives recycling the other. */
typedef struct
{
	uint32_t version, sequence;
	Gains gains[LOOP_COUNT];
	uint32_t crc, commit;
} Record;

_Static_assert(sizeof(Record) == 96, "PID flash layout changed");
enum { VERSION = 1, COMMIT = 0x50494431, SLOTS = (128 * 1024) / sizeof(Record) };
extern Record __pid_a[], __pid_b[];
static const Record *const banks[] = {__pid_a, __pid_b};
static const Record *latest;
static unsigned current;
static unsigned next_slot[2];

/* Preserve the original on-flash order J1,J2,J4,J3,yaw for both upgrades
 * and rollback. This permutation is its own inverse. */
static void swap_wheel_order(Gains dest[LOOP_COUNT], const Gains src[LOOP_COUNT])
{
	for (unsigned i = 0; i < WHEEL_COUNT; ++i) dest[i] = src[WHEEL_COUNT - 1U - i];
	dest[YAW] = src[YAW];
}

static uint32_t checksum(const Record *r)
{
	const uint8_t *bytes = (const uint8_t *)r;
	uint32_t crc = UINT32_MAX;
	for (unsigned i = 0; i < offsetof(Record, crc); ++i)
	{
		crc ^= bytes[i];
		for (unsigned bit = 0; bit < 8; ++bit)
			crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
	}
	return ~crc;
}

static bool valid(const Record *r)
{
	if (r->commit != COMMIT || r->version != VERSION || r->crc != checksum(r)) return false;
	for (unsigned i = 0; i < LOOP_COUNT; ++i)
	{
		Gains g = r->gains[i];
		if ((unsigned)g.kp > 1000U * GAIN_SCALE || (unsigned)g.ki > 1000U * GAIN_SCALE ||
			(unsigned)g.kd > 1000U * GAIN_SCALE || (g.sign != 1 && g.sign != -1)) return false;
	}
	return true;
}

static bool blank(const Record *r)
{
	const uint8_t *bytes = (const uint8_t *)r;
	for (unsigned i = 0; i < sizeof(*r); ++i)
		if (bytes[i] != 0xFF) return false;
	return true;
}

bool PidStore_Load(Gains gains[LOOP_COUNT])
{
	latest = NULL;
	current = 0;
	for (unsigned bank = 0; bank < 2; ++bank)
	{
		next_slot[bank] = 0;
		for (unsigned i = 0; i < SLOTS; ++i)
		{
			const Record *r = &banks[bank][i];
			if (blank(r)) continue;
			next_slot[bank] = i + 1;
			if (valid(r) && (!latest || (int32_t)(r->sequence - latest->sequence) > 0))
			{
				current = bank;
				latest = r;
			}
		}
	}
	if (!latest) return false;
	swap_wheel_order(gains, latest->gains);
	return true;
}

const char *PidStore_Status(const Gains gains[LOOP_COUNT])
{
	if (!latest) return "empty";
	Gains saved[LOOP_COUNT];
	swap_wheel_order(saved, latest->gains);
	return memcmp(gains, saved, sizeof(saved)) ? "dirty" : "saved";
}

bool PidStore_Save(const Gains gains[LOOP_COUNT])
{
	/* Only called by the command task, with PWM stopped. Never save a motion. */
	static Record record;
	swap_wheel_order(record.gains, gains);
	if (latest && valid(latest) && !memcmp(record.gains, latest->gains, sizeof(record.gains))) return true;
	record.version = VERSION;
	record.sequence = latest ? latest->sequence + 1U : 1U;
	record.crc = checksum(&record);
	record.commit = COMMIT;
	if (!valid(&record) || HAL_FLASH_Unlock() != HAL_OK) return false;

	unsigned bank = current;
	bool ok = true;
	if (next_slot[bank] == SLOTS)
	{
		bank ^= 1U;
		if (next_slot[bank])
		{
			FLASH_EraseInitTypeDef erase = {
				.TypeErase = FLASH_TYPEERASE_SECTORS, .VoltageRange = FLASH_VOLTAGE_RANGE_3,
				.Sector = bank ? FLASH_SECTOR_7 : FLASH_SECTOR_6, .NbSectors = 1
			};
			uint32_t error;
			ok = HAL_FLASHEx_Erase(&erase, &error) == HAL_OK;
			if (ok) next_slot[bank] = 0;
		}
	}
	if (ok)
	{
		const Record *slot = &banks[bank][next_slot[bank]++];
		/* Write the commit word last. Partial records never become boot defaults. */
		for (unsigned offset = 0; offset < sizeof(record); offset += 4)
		{
			uint32_t word;
			memcpy(&word, (const uint8_t *)&record + offset, sizeof(word));
			if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, (uintptr_t)slot + offset, word) != HAL_OK)
			{
				ok = false;
				break;
			}
		}
		FLASH_FlushCaches();
		ok = ok && valid(slot) && !memcmp(slot, &record, sizeof(record));
		if (ok)
		{
			latest = slot;
			current = bank;
		}
	}
	return HAL_FLASH_Lock() == HAL_OK && ok;
}
