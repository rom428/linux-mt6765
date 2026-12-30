/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6765_CONSYS_H
#define __SOC_MEDIATEK_MT6765_CONSYS_H

struct device;
struct device_node;
struct mt6765_consys;

struct mt6765_consys *mt6765_consys_get(struct device *consumer,
					struct device_node *np);
int mt6765_consys_power_on(struct mt6765_consys *consys);
void mt6765_consys_power_off(struct mt6765_consys *consys);

#endif
