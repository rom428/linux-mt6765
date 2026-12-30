/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Audio front end registers of the MediaTek MT6765
 */

#ifndef _MT6765_REG_H_
#define _MT6765_REG_H_

#include <linux/bits.h>

/* AUDIO_TOP_CON0 (0x0000) belongs to the clock driver */
#define AFE_DAC_CON0			0x0010
#define AFE_DAC_CON1			0x0014
#define AFE_CONN3			0x002c
#define AFE_CONN4			0x0030
#define AFE_DL1_BASE			0x0040
#define AFE_DL1_CUR			0x0044
#define AFE_DL1_END			0x0048
#define AFE_CONN_24BIT			0x006c
#define AFE_MEMIF_MSB			0x00cc
#define AFE_ADDA_DL_SRC2_CON0		0x0108
#define AFE_ADDA_DL_SRC2_CON1		0x010c
#define AFE_ADDA_UL_DL_CON0		0x0124
#define AFE_ADDA_PREDIS_CON0		0x0260
#define AFE_ADDA_PREDIS_CON1		0x0264
#define AFE_IRQ_MCU_CON1		0x02e4
#define AFE_DAC_MON			0x02ec
#define AFE_IRQ_MCU_CNT0		0x0300
#define AFE_IRQ_MCU_CON0		0x03a0
#define AFE_IRQ_MCU_STATUS		0x03a4
#define AFE_IRQ_MCU_CLR			0x03a8
#define AFE_IRQ_MCU_EN			0x03b4
#define AFE_MEMIF_HD_MODE		0x03f8
#define AFE_MEMIF_HDALIGN		0x03fc
#define AFE_ADDA_DL_SDM_DCCOMP_CON	0x0c50
#define AFE_MAX_REGISTER		AFE_ADDA_DL_SDM_DCCOMP_CON

/* AFE_DAC_CON0 */
#define AFE_ON				BIT(0)
#define DL1_ON_SFT			1

/* AFE_DAC_CON1 */
#define DL1_MODE_SFT			0
#define DL1_MODE_MASK			0xf
#define DL1_DATA_SFT			21

/* AFE_DAC_MON */
#define AFE_ON_RETM			BIT(0)

/* AFE_CONNx: inputs of the interconnection */
#define I_DL1_CH1			5
#define I_DL1_CH2			6

/* AFE_CONN_24BIT: outputs of the interconnection */
#define O_ADDA_DL_CH1			BIT(3)
#define O_ADDA_DL_CH2			BIT(4)

/* AFE_ADDA_DL_SRC2_CON0 */
#define DL_2_INPUT_MODE_SFT		28
#define DL_2_UP_SAMPLING_X8		(0x3 << 24)
#define DL_2_MUTE_OFF			(0x3 << 11)
#define DL_2_VOICE_MODE			BIT(5)
#define DL_2_GAIN_ON			BIT(1)
#define DL_2_SRC_ON_SFT			0

/* AFE_ADDA_DL_SRC2_CON1: -0.3 dB */
#define DL_2_GAIN_DEFAULT		0xf74f0000

/* AFE_ADDA_UL_DL_CON0 */
#define ADDA_AFE_ON_SFT			0

/* AFE_IRQ_MCU_CON0, AFE_IRQ_MCU_STATUS, AFE_IRQ_MCU_CLR, AFE_IRQ_MCU_EN */
#define IRQ0_MCU_SFT			0
#define IRQ_MCU_ALL			0xff
/* The upper half clears the flags of the missed interrupts */
#define IRQ_MCU_CLR_ALL			0xff00ff

/* AFE_IRQ_MCU_CON1 */
#define IRQ0_MCU_MODE_SFT		0
#define IRQ0_MCU_MODE_MASK		0xf

/* AFE_IRQ_MCU_CNT0 */
#define IRQ0_MCU_CNT_MASK		0x3ffff

/* AFE_MEMIF_HD_MODE, AFE_MEMIF_HDALIGN */
#define DL1_HD_SFT			0
#define DL1_HD_ALIGN_SFT		0
#define MEMIF_NORMAL_MODE		(0x7fff << 16)

/* AFE_ADDA_DL_SDM_DCCOMP_CON: 0 is mute */
#define SDM_LEVEL_NORMAL		0x1d

#endif
