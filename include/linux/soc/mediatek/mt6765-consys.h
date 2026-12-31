/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6765_CONSYS_H
#define __SOC_MEDIATEK_MT6765_CONSYS_H

#include <linux/types.h>

struct device;
struct device_node;
struct mt6765_consys;

typedef void (*mt6765_consys_bt_recv_t)(void *priv, const u8 *data, size_t len);

struct mt6765_consys *mt6765_consys_get(struct device *consumer,
					struct device_node *np);
int mt6765_consys_power_on(struct mt6765_consys *consys);
void mt6765_consys_power_off(struct mt6765_consys *consys);
int mt6765_consys_load_emi(struct mt6765_consys *consys, u32 addr,
			   const void *data, size_t len);

int mt6765_consys_bt_open(struct mt6765_consys *consys,
			  mt6765_consys_bt_recv_t recv, void *priv);
void mt6765_consys_bt_close(struct mt6765_consys *consys);
int mt6765_consys_bt_send(struct mt6765_consys *consys, const u8 *data,
			  size_t len);

#endif
