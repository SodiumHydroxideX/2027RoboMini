#include "oled.h"
#include "chassis.h"
#include "main.h"
#include <stdio.h>
#include <string.h>

#define OLED_WIDTH 128U
#define OLED_PAGES 8U
#define OLED_TIMEOUT_MS 18U
#define GLYPH_ADVANCE 6U

static I2C_HandleTypeDef oled_i2c;
static uint16_t oled_address;
/* SWD status: 1 = ready, 2 = no ACK, 3 = I2C initialization or write failed. */
static volatile uint8_t oled_status;
static uint8_t valid_rows;
static uint8_t next_row;
static uint32_t shown[4];

static const char glyph_names[] = "0123456789LFR";
/* Each glyph contains five columns, bit 0 at the top. */
static const uint8_t glyphs[][5] = {
	{0x3e, 0x51, 0x49, 0x45, 0x3e}, {0x00, 0x42, 0x7f, 0x40, 0x00},
	{0x42, 0x61, 0x51, 0x49, 0x46}, {0x22, 0x41, 0x49, 0x49, 0x36},
	{0x18, 0x14, 0x12, 0x7f, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
	{0x3e, 0x49, 0x49, 0x49, 0x32}, {0x01, 0x71, 0x09, 0x05, 0x03},
	{0x36, 0x49, 0x49, 0x49, 0x36}, {0x26, 0x49, 0x49, 0x49, 0x3e},
	{0x7f, 0x40, 0x40, 0x40, 0x40}, {0x7f, 0x09, 0x09, 0x09, 0x01},
	{0x7f, 0x09, 0x19, 0x29, 0x46},
};

static HAL_StatusTypeDef write_page(uint8_t page, uint8_t data[OLED_WIDTH + 1U])
{
	uint8_t position[] = {0x00, (uint8_t)(0xb0U + page), 0x00, 0x10};
	if (HAL_I2C_Master_Transmit(&oled_i2c, oled_address, position, sizeof(position), OLED_TIMEOUT_MS) != HAL_OK)
	{
		return HAL_ERROR;
	}
	return HAL_I2C_Master_Transmit(&oled_i2c, oled_address, data, OLED_WIDTH + 1U, OLED_TIMEOUT_MS);
}

void Oled_Init(void)
{
	GPIO_InitTypeDef gpio = {
		.Pin = GPIO_PIN_8 | GPIO_PIN_9,
		.Mode = GPIO_MODE_AF_OD,
		.Pull = GPIO_PULLUP,
		.Speed = GPIO_SPEED_FREQ_LOW,
		.Alternate = GPIO_AF4_I2C1,
	};
	HAL_GPIO_Init(GPIOB, &gpio);
	__HAL_RCC_I2C1_CLK_ENABLE();
	oled_i2c.Instance = I2C1;
	oled_i2c.Init.ClockSpeed = 100000;
	oled_i2c.Init.DutyCycle = I2C_DUTYCYCLE_2;
	oled_i2c.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
	oled_status = 3;
	if (HAL_I2C_Init(&oled_i2c) != HAL_OK)
	{
		return;
	}

	oled_address = 0x3cU << 1;
	if (HAL_I2C_IsDeviceReady(&oled_i2c, oled_address, 2, OLED_TIMEOUT_MS) != HAL_OK)
	{
		oled_address = 0x3dU << 1;
		if (HAL_I2C_IsDeviceReady(&oled_i2c, oled_address, 2, OLED_TIMEOUT_MS) != HAL_OK)
		{
			oled_status = 2;
			return;
		}
	}

	/* SSD1306: 128x64, charge pump enabled, page addressing, normal display. */
	uint8_t setup[] = {0x00, 0xae, 0xd5, 0x80, 0xa8, 0x3f, 0xd3, 0x00, 0x40,
		0x8d, 0x14, 0x20, 0x02, 0xa1, 0xc8, 0xda, 0x12, 0x81, 0x7f,
		0xd9, 0xf1, 0xdb, 0x40, 0xa4, 0xa6, 0x2e};
	if (HAL_I2C_Master_Transmit(&oled_i2c, oled_address, setup, sizeof(setup), OLED_TIMEOUT_MS) != HAL_OK)
	{
		return;
	}
	uint8_t blank[OLED_WIDTH + 1U] = {0x40};
	for (uint8_t page = 0; page < OLED_PAGES; ++page)
	{
		if (write_page(page, blank) != HAL_OK)
		{
			return;
		}
	}
	uint8_t on[] = {0x00, 0xaf};
	if (HAL_I2C_Master_Transmit(&oled_i2c, oled_address, on, sizeof(on), OLED_TIMEOUT_MS) == HAL_OK)
	{
		oled_status = 1;
	}
}

static void draw_text(uint8_t pages[2][OLED_WIDTH + 1U], unsigned x, const char *text)
{
	for (; *text != '\0'; ++text, x += GLYPH_ADVANCE)
	{
		const char *glyph = strchr(glyph_names, *text);
		if (glyph == NULL)
		{
			continue;
		}
		for (unsigned col = 0; col < 5U; ++col)
		{
			const uint8_t bits = glyphs[glyph - glyph_names][col];
			uint16_t doubled = 0U;
			for (unsigned bit = 0; bit < 7U; ++bit)
			{
				if ((bits & (1U << bit)) != 0U)
				{
					doubled |= (uint16_t)(3U << (bit * 2U));
				}
			}
			pages[0][x + col + 1U] = (uint8_t)doubled;
			pages[1][x + col + 1U] = (uint8_t)(doubled >> 8U);
		}
	}
}

void Oled_Update(void)
{
	static const char *const labels[] = {"LF", "RF", "LR", "RR"};
	static const uint8_t encoder_index[] = {0, 2, 1, 3};
	if (oled_status != 1U)
	{
		return;
	}
	uint8_t row = next_row;
	next_row = (next_row + 1U) % 4U;
	uint8_t bit = (uint8_t)(1U << row);
	uint32_t counts[4];
	Chassis_ReadEncoderCounts(counts);
	uint32_t count = counts[encoder_index[row]];
	if ((valid_rows & bit) != 0U && shown[row] == count)
	{
		return;
	}

	uint8_t pages[2][OLED_WIDTH + 1U] = {{0x40}, {0x40}};
	char number[11];
	snprintf(number, sizeof(number), "%lu", (unsigned long)count);
	draw_text(pages, 6U, labels[row]);
	draw_text(pages, OLED_WIDTH - 6U - GLYPH_ADVANCE * (unsigned)strlen(number), number);
	if (write_page(row * 2U, pages[0]) == HAL_OK && write_page(row * 2U + 1U, pages[1]) == HAL_OK)
	{
		shown[row] = count;
		valid_rows |= bit;
	}
}
