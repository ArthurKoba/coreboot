/* SPDX-License-Identifier: GPL-2.0-only */

#include <assert.h>
#include <arch/io.h>
#include <device/pci_ops.h>
#include <device/pci_type.h>
#include <gpio.h>
#include <stdint.h>

#include "southbridge/intel/common/gpio.h"
#include "southbridge/intel/common/lpc_def.h"

/*
 * If you want to use these macros outside this file, consider making
 * more helper functions to expose the functionality you want instead.
 */

/* ICH7 GPIOBASE */
#define GPIO_USE_SEL	0x00
#define GP_IO_SEL	0x04
#define GP_LVL		0x0c
#define GPO_BLINK	0x18
#define GPI_INV		0x2c
#define GPIO_USE_SEL2	0x30
#define GP_IO_SEL2	0x34
#define GP_LVL2		0x38
#define GPIO_USE_SEL3	0x40
#define GP_IO_SEL3	0x44
#define GP_LVL3		0x48
#define GP_RST_SEL1	0x60
#define GP_RST_SEL2	0x64
#define GP_RST_SEL3	0x68


static u16 get_gpio_base(void)
{
#ifdef __SIMPLE_DEVICE__
	/* Don't assume GPIOBASE is still the same */
	return pci_read_config16(PCI_DEV(0, 0x1f, 0), GPIOBASE) & 0xfffe;
#else
	static u16 gpiobase;

	if (gpiobase)
		return gpiobase;

	gpiobase = pci_read_config16(pcidev_on_root(0x1f, 0), GPIOBASE) & 0xfffe;

	return gpiobase;
#endif
}

void setup_pch_gpios(const struct pch_gpio_map *gpio)
{
	u16 gpiobase = get_gpio_base();

	/* The order of these calls does matter on ICH9M and prior.
	 * The level has to be set on pins configured as gpio,
	 * but on newer platforms we want to change the level first
	 * to make sure there are no glitches on the lines !
	 * Write the gpio level twice to satisfy both requirements.
	 */

	/* GPIO Set 1 */
	if (gpio->set1.level)
		outl(*((u32 *)gpio->set1.level), gpiobase + GP_LVL);
	if (gpio->set1.mode)
		outl(*((u32 *)gpio->set1.mode), gpiobase + GPIO_USE_SEL);
	if (gpio->set1.direction)
		outl(*((u32 *)gpio->set1.direction), gpiobase + GP_IO_SEL);
	if (gpio->set1.level)
		outl(*((u32 *)gpio->set1.level), gpiobase + GP_LVL);
	if (gpio->set1.reset)
		outl(*((u32 *)gpio->set1.reset), gpiobase + GP_RST_SEL1);
	if (gpio->set1.invert)
		outl(*((u32 *)gpio->set1.invert), gpiobase + GPI_INV);
	if (gpio->set1.blink)
		outl(*((u32 *)gpio->set1.blink), gpiobase + GPO_BLINK);

	/* GPIO Set 2 */
	if (gpio->set2.level)
		outl(*((u32 *)gpio->set2.level), gpiobase + GP_LVL2);
	if (gpio->set2.mode)
		outl(*((u32 *)gpio->set2.mode), gpiobase + GPIO_USE_SEL2);
	if (gpio->set2.direction)
		outl(*((u32 *)gpio->set2.direction), gpiobase + GP_IO_SEL2);
	if (gpio->set2.level)
		outl(*((u32 *)gpio->set2.level), gpiobase + GP_LVL2);
	if (gpio->set2.reset)
		outl(*((u32 *)gpio->set2.reset), gpiobase + GP_RST_SEL2);

	/* GPIO Set 3 */
	if (gpio->set3.level)
		outl(*((u32 *)gpio->set3.level), gpiobase + GP_LVL3);
	if (gpio->set3.mode)
		outl(*((u32 *)gpio->set3.mode), gpiobase + GPIO_USE_SEL3);
	if (gpio->set3.direction)
		outl(*((u32 *)gpio->set3.direction), gpiobase + GP_IO_SEL3);
	if (gpio->set3.level)
		outl(*((u32 *)gpio->set3.level), gpiobase + GP_LVL3);
	if (gpio->set3.reset)
		outl(*((u32 *)gpio->set3.reset), gpiobase + GP_RST_SEL3);
}

/* The masked API shares the legacy register map and level/mux/direction
 * ordering with setup_pch_gpios(), but retains unowned configuration bits.
 * Do not assume that reading a native GPIO direction or level reveals its
 * output latch. The caller owns decoder qualification and serialization.
 */
static const struct {
	uint8_t use, direction, level, reset;
} gpio_banks[PCH_GPIO_BANKS] = {
	{ GPIO_USE_SEL, GP_IO_SEL, GP_LVL, GP_RST_SEL1 },
	{ GPIO_USE_SEL2, GP_IO_SEL2, GP_LVL2, GP_RST_SEL2 },
	{ GPIO_USE_SEL3, GP_IO_SEL3, GP_LVL3, GP_RST_SEL3 },
};

static uint32_t gpio_bank_mask(unsigned int bank)
{
	const unsigned int count = CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS;
	const unsigned int first = 32 * bank;

	if (first >= count)
		return 0;
	if (count - first >= 32)
		return UINT32_MAX;
	return (1u << (count - first)) - 1;
}

bool pch_gpio_masked_map_valid(const struct pch_gpio_masked_bank map[PCH_GPIO_BANKS])
{
	if (CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS > 32 * PCH_GPIO_BANKS)
		return false;
	for (unsigned int i = 0; i < PCH_GPIO_BANKS; i++) {
		const struct pch_gpio_masked_bank *c = &map[i];

		if ((c->gpio & ~c->mux_mask) || (c->input & ~c->gpio) ||
		    (c->high & ~(c->gpio & ~c->input)) ||
		    (c->mux_mask & ~gpio_bank_mask(i)))
			return false;
	}
	return true;
}

bool pch_gpio_read_banks(uint16_t base, struct pch_gpio_bank_state state[PCH_GPIO_BANKS])
{
	if (CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS > 32 * PCH_GPIO_BANKS)
		return false;
	for (unsigned int i = 0; i < PCH_GPIO_BANKS; i++) {
		const uint32_t mask = gpio_bank_mask(i);

		if (!mask) {
			state[i] = (struct pch_gpio_bank_state){ 0 };
			continue;
		}
		state[i].use = inl(base + gpio_banks[i].use);
		state[i].direction = inl(base + gpio_banks[i].direction);
		state[i].level = inl(base + gpio_banks[i].level);
		state[i].reset = inl(base + gpio_banks[i].reset);
		if ((state[i].use & ~mask) || state[i].use == UINT32_MAX ||
		    state[i].direction == UINT32_MAX ||
		    state[i].level == UINT32_MAX || state[i].reset == UINT32_MAX)
			return false;
	}
	return true;
}

bool pch_gpio_configure_masked(uint16_t base,
			      const struct pch_gpio_masked_bank map[PCH_GPIO_BANKS])
{
	struct pch_gpio_bank_state state[PCH_GPIO_BANKS];

	if (!pch_gpio_masked_map_valid(map) || !pch_gpio_read_banks(base, state))
		return false;

	for (unsigned int i = 0; i < PCH_GPIO_BANKS; i++) {
		const struct pch_gpio_masked_bank *c = &map[i];
		const struct pch_gpio_bank_state *s = &state[i];
		const uint32_t outputs = c->gpio & ~c->input;
		const uint16_t use = base + gpio_banks[i].use;
		const uint16_t direction = base + gpio_banks[i].direction;
		const uint16_t level = base + gpio_banks[i].level;
		const uint32_t mux = (s->use & ~c->mux_mask) | c->gpio;
		const uint32_t lvl = (s->level & ~outputs) | c->high;
		uint32_t dir, value;

		if ((s->use & c->mux_mask) == c->gpio &&
		    (s->direction & c->gpio) == c->input &&
		    (s->level & outputs) == c->high)
			continue;

		if (outputs)
			outl(lvl, level);
		if (mux != s->use)
			outl(mux, use);
		value = inl(use);
		if (value == UINT32_MAX || (value & c->mux_mask) != c->gpio)
			return false;

		/* Native direction is not meaningful; sample again after mux. */
		dir = inl(direction);
		if (dir == UINT32_MAX)
			return false;
		if ((dir & c->gpio) != c->input)
			outl((dir & ~c->gpio) | c->input, direction);
		value = inl(direction);
		if (value == UINT32_MAX || (value & c->gpio) != c->input)
			return false;
		if (outputs)
			outl(lvl, level);
		value = inl(level);
		if (value == UINT32_MAX || (value & outputs) != c->high)
			return false;
	}
	return true;
}

/*
 * return current gpio level.
 */
int gpio_get(gpio_t gpio_num)
{
	static const int gpio_reg_offsets[] = {GP_LVL, GP_LVL2, GP_LVL3};
	u16 gpio_base = get_gpio_base();
	int index, bit;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return 0; /* Just ignore wrong gpio numbers. */

	index = gpio_num / 32;
	bit = gpio_num % 32;

	return (inl(gpio_base + gpio_reg_offsets[index]) >> bit) & 1;
}

/*
 * set gpio output to level.
 */
void gpio_set(gpio_t gpio_num, int value)
{
	static const int gpio_reg_offsets[] = {
		GP_LVL, GP_LVL2, GP_LVL3
	};
	u16 gpio_base = get_gpio_base();
	int index, bit;
	u32 config;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return; /* Just ignore wrong gpio numbers. */

	index = gpio_num / 32;
	bit = gpio_num % 32;

	config = inl(gpio_base + gpio_reg_offsets[index]);
	config &= ~(1 << bit);
	if (value != 0)
		config |= (1 << bit);
	outl(config, gpio_base + gpio_reg_offsets[index]);
}

int gpio_is_native(int gpio_num)
{
	static const int gpio_reg_offsets[] = {
		GPIO_USE_SEL, GPIO_USE_SEL2, GPIO_USE_SEL3
	};
	u16 gpio_base = get_gpio_base();
	int index, bit;
	u32 config;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return 0; /* Just ignore wrong gpio numbers. */

	index = gpio_num / 32;
	bit = gpio_num % 32;

	config = inl(gpio_base + gpio_reg_offsets[index]);
	return !(config & (1 << bit));
}

static void gpio_set_gpio(gpio_t gpio_num)
{
	static const int gpio_use_reg_offsets[] = {
		GPIO_USE_SEL, GPIO_USE_SEL2, GPIO_USE_SEL3
	};
	u16 gpio_base = get_gpio_base();
	int index, bit;
	u32 config;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return; /* Just ignore wrong gpio numbers. */

	index = gpio_num / 32;
	bit = gpio_num % 32;

	config = inl(gpio_base + gpio_use_reg_offsets[index]);
	if (config & (GPIO_MODE_GPIO << bit))
		return;

	config |= GPIO_MODE_GPIO << bit;
	outl(config, gpio_base + gpio_use_reg_offsets[index]);
}

void gpio_input(gpio_t gpio_num)
{
	static const int gpio_io_reg_offsets[] = {
		GP_IO_SEL, GP_IO_SEL2, GP_IO_SEL3
	};
	u16 gpio_base = get_gpio_base();
	int index, bit;
	u32 config;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return; /* Just ignore wrong gpio numbers. */

	gpio_set_gpio(gpio_num);

	index = gpio_num / 32;
	bit = gpio_num % 32;

	config = inl(gpio_base + gpio_io_reg_offsets[index]);
	if (((config >> bit) & 1) == GPIO_DIR_INPUT)
		return;

	config |= 1 << bit;
	outl(config, gpio_base + gpio_io_reg_offsets[index]);
}

void gpio_output(gpio_t gpio_num, int value)
{
	static const int gpio_io_reg_offsets[] = {
		GP_IO_SEL, GP_IO_SEL2, GP_IO_SEL3
	};
	u16 gpio_base = get_gpio_base();
	int index, bit;
	u32 config;

	if (gpio_num >= CONFIG_SOUTHBRIDGE_INTEL_COMMON_NUM_GPIOS)
		return; /* Just ignore wrong gpio numbers. */

	gpio_set_gpio(gpio_num);
	gpio_set(gpio_num, value);

	index = gpio_num / 32;
	bit = gpio_num % 32;

	config = inl(gpio_base + gpio_io_reg_offsets[index]);
	if (((config >> bit) & 1) == GPIO_DIR_OUTPUT)
		return;

	config &= ~(1 << bit);
	outl(config, gpio_base + gpio_io_reg_offsets[index]);

	/* Set value again in case output register was gated */
	gpio_set(gpio_num, value);
}

void gpio_invert(gpio_t gpio_num, bool invert)
{
	u16 gpio_blink_reg = get_gpio_base() + GPI_INV;
	u32 config;

	if (gpio_num >= 32)
		return; /* Just ignore wrong gpio numbers. */

	config = inl(gpio_blink_reg);
	if (invert)
		config |= BIT(gpio_num);
	else
		config &= ~BIT(gpio_num);
	outl(gpio_blink_reg, config);
}
