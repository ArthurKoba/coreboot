/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef SOUTHBRIDGE_INTEL_WELLSBURG_GPIO_H
#define SOUTHBRIDGE_INTEL_WELLSBURG_GPIO_H

#include <southbridge/intel/common/gpio.h>

#define WELLSBURG_GPIOBASE CONFIG_WELLSBURG_GPIOBASE

bool wellsburg_configure_gpio(const struct pch_gpio_masked_bank map[PCH_GPIO_BANKS]);
bool wellsburg_gpio_snapshot(struct pch_gpio_bank_state state[PCH_GPIO_BANKS]);

#endif
