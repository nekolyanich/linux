// SPDX-License-Identifier: GPL-2.0 OR BSD-2-Clause
/*
 * Apple Type-C PHY driver
 *
 * The Apple Type-C PHY (ATCPHY) is a combined PHY for USB 2.0, USB 3.x,
 * USB4/Thunderbolt, and DisplayPort connectivity via Type-C ports found in
 * Apple Silicon SoCs.
 *
 * The PHY handles muxing between these different protocols and also provides the
 * reset controller for the attached DWC3 USB controller.
 *
 * No documentation for this PHY is available and its operation has been
 * reverse engineered by observing the XNU's MMIO access using a thin hypervisor
 * and correlating register access to XNU's very verbose debug output. Most
 * register names comes from this debug output as well.
 *
 * In order to correctly setup the high speed lanes for the various modes
 * calibration values copied from Apple's firmware by our bootloader m1n1 are
 * required. Without these only USB2 operation is possible.
 *
 * Copyright (C) The Asahi Linux Contributors
 * Author: Sven Peter <sven@kernel.org>
 */

#include <dt-bindings/phy/phy.h>
#include <linux/soc/apple/boot-crumb.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/phy/apple-atc.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <linux/soc/apple/tunable.h>
#include <linux/suspend.h>
#include <linux/soc/apple/sleep.h>
#include <linux/types.h>
#include <linux/usb/pd.h>
#include <linux/usb/typec.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_tbt.h>
#include <linux/soc/apple/dart.h>

#define AUSPLL_FSM_CTRL 0x1014

#define AUSPLL_APB_CMD_OVERRIDE 0x2000
#define AUSPLL_APB_CMD_OVERRIDE_REQ BIT(0)
#define AUSPLL_APB_CMD_OVERRIDE_ACK BIT(1)
#define AUSPLL_APB_CMD_OVERRIDE_UNK28 BIT(28)
#define AUSPLL_APB_CMD_OVERRIDE_CMD GENMASK(27, 3)

#define AUSPLL_FREQ_DESC_A 0x2080
#define AUSPLL_FD_FREQ_COUNT_TARGET GENMASK(9, 0)
#define AUSPLL_FD_FBDIVN_HALF BIT(10)
#define AUSPLL_FD_REV_DIVN GENMASK(13, 11)
#define AUSPLL_FD_KI_MAN GENMASK(17, 14)
#define AUSPLL_FD_KI_EXP GENMASK(21, 18)
#define AUSPLL_FD_KP_MAN GENMASK(25, 22)
#define AUSPLL_FD_KP_EXP GENMASK(29, 26)
#define AUSPLL_FD_KPKI_SCALE_HBW GENMASK(31, 30)

#define AUSPLL_FREQ_DESC_B 0x2084
#define AUSPLL_FD_FBDIVN_FRAC_DEN GENMASK(13, 0)
#define AUSPLL_FD_FBDIVN_FRAC_NUM GENMASK(27, 14)

#define AUSPLL_FREQ_DESC_C 0x2088
#define AUSPLL_FD_SDM_SSC_STEP GENMASK(7, 0)
#define AUSPLL_FD_SDM_SSC_EN BIT(8)
#define AUSPLL_FD_PCLK_DIV_SEL GENMASK(13, 9)
#define AUSPLL_FD_LFSDM_DIV GENMASK(15, 14)
#define AUSPLL_FD_LFCLK_CTRL GENMASK(19, 16)
#define AUSPLL_FD_VCLK_OP_DIVN GENMASK(21, 20)
#define AUSPLL_FD_VCLK_PRE_DIVN BIT(22)

#define AUSPLL_DCO_EFUSE_SPARE 0x222c
#define AUSPLL_RODCO_ENCAP_EFUSE GENMASK(10, 9)
#define AUSPLL_RODCO_BIAS_ADJUST_EFUSE GENMASK(14, 12)

#define AUSPLL_FRACN_CAN 0x22a4
#define AUSPLL_DLL_START_CAPCODE GENMASK(18, 17)

#define AUSPLL_CLKOUT_MASTER 0x2200
#define AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN BIT(2)
#define AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN BIT(4)
#define AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN BIT(6)

#define AUSPLL_CLKOUT_DIV 0x2208
#define AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI GENMASK(20, 16)

#define AUSPLL_BGR 0x2214
#define AUSPLL_BGR_CTRL_AVAIL BIT(0)

#define AUSPLL_CLKOUT_DTC_VREG 0x2220
#define AUSPLL_DTC_VREG_ADJUST GENMASK(16, 14)
#define AUSPLL_DTC_VREG_BYPASS BIT(7)

#define AUSPLL_FREQ_CFG 0x2224
#define AUSPLL_FREQ_REFCLK GENMASK(1, 0)

#define AUS_COMMON_SHIM_BLK_BIAS_REG 0x0a00
#define AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV BIT(1)

#define AUS_COMMON_SHIM_BLK_VREG 0x0a04
#define AUS_VREG_TRIM GENMASK(6, 2)

#define AUS_COMMON_DIG_RCAL1 0x804
#define AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE BIT(0)

#define AUS_UNK_A20 0x0a20
#define AUS_UNK_A20_TX_CAL_CODE GENMASK(23, 20)

#define ACIOPHY_CMN_SHM_STS_REG0 0x0a74
#define ACIOPHY_CMN_SHM_STS_REG0_CMD_READY BIT(0)

#define CIO3PLL_CLK_CTRL 0x2a00
#define CIO3PLL_CLK_PCLK_EN BIT(1)
#define CIO3PLL_CLK_REFCLK_EN BIT(5)

#define CIO3PLL_DCO_NCTRL 0x2a38
#define CIO3PLL_DCO_COARSEBIN_EFUSE0 GENMASK(6, 0)
#define CIO3PLL_DCO_COARSEBIN_EFUSE1 GENMASK(23, 17)

#define CIO3PLL_FRACN_CAN 0x2aa4
#define CIO3PLL_DLL_CAL_START_CAPCODE GENMASK(18, 17)

#define CIO3PLL_DTC_VREG 0x2a20
#define CIO3PLL_DTC_VREG_ADJUST GENMASK(16, 14)

#define ATCPHY_EVT_USB2_CTL 0x0
#define ATCPHY_EVT_USB2_CTL_EVT_EN 0x1
#define ATCPHY_EVT_USB2_CTL_LOAD_CNT 0x8

#define ACIOPHY_CFG0 0x08
#define ACIOPHY_CFG0_COMMON_BIG BIT(0)
#define ACIOPHY_CFG0_COMMON_BIG_OV BIT(1)
#define ACIOPHY_CFG0_COMMON_SMALL BIT(2)
#define ACIOPHY_CFG0_COMMON_SMALL_OV BIT(3)
#define ACIOPHY_CFG0_COMMON_CLAMP BIT(4)
#define ACIOPHY_CFG0_COMMON_CLAMP_OV BIT(5)
#define ACIOPHY_CFG0_RX_SMALL_OV GENMASK(9, 8)
#define ACIOPHY_CFG0_RX_BIG_OV GENMASK(13, 12)
#define ACIOPHY_CFG0_RX_CLAMP_OV GENMASK(17, 16)

#define ACIOPHY_CROSSBAR_T8103 0x4c
#define ACIOPHY_CROSSBAR_T8122 0x64
#define ACIOPHY_CROSSBAR_PROTOCOL GENMASK(4, 0)
#define ACIOPHY_CROSSBAR_PROTOCOL_USB4 0x0
#define ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED 0x1
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3 0xa
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED 0xb
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP 0x10
#define ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED 0x11
#define ACIOPHY_CROSSBAR_PROTOCOL_DP 0x14
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA GENMASK(16, 5)
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE 0x0000
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100 0x100
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008 0x008
/* set by macOS in USB4 mode on t6020 (CROSSBAR = 0x21); likely routes DP IN */
#define ACIOPHY_CROSSBAR_DP_SINGLE_PMA_USB4_DPIN 0x001
#define ACIOPHY_CROSSBAR_DP_BOTH_PMA BIT(17)

#define ACIOPHY_LANE_MODE_T8103 0x48
#define ACIOPHY_LANE_MODE_T8122 0x60
#define ACIOPHY_LANE_MODE_RX0 GENMASK(2, 0)
#define ACIOPHY_LANE_MODE_TX0 GENMASK(5, 3)
#define ACIOPHY_LANE_MODE_RX1 GENMASK(8, 6)
#define ACIOPHY_LANE_MODE_TX1 GENMASK(11, 9)

enum atcphy_lane_mode {
	ACIOPHY_LANE_MODE_USB4 = 0,
	ACIOPHY_LANE_MODE_USB3 = 1,
	ACIOPHY_LANE_MODE_DP = 2,
	ACIOPHY_LANE_MODE_OFF = 3,
};

#define ACIOPHY_TOP_BIST_CIOPHY_CFG1 0x84
#define ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN BIT(27)
#define ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN BIT(28)

#define ACIOPHY_TOP_BIST_OV_CFG 0x8c
#define ACIOPHY_TOP_BIST_OV_CFG_LN0_RESET_N_OV BIT(13)
#define ACIOPHY_TOP_BIST_OV_CFG_LN0_PWR_DOWN_OV BIT(25)

#define ACIOPHY_TOP_BIST_READ_CTRL 0x90
#define ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE BIT(2)

#define ACIOPHY_TOP_PHY_STAT 0x9c
#define ACIOPHY_TOP_PHY_STAT_LN0_UNK0 BIT(0)
#define ACIOPHY_TOP_PHY_STAT_LN0_UNK23 BIT(23)

#define ACIOPHY_TOP_BIST_PHY_CFG0 0xa8
#define ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N BIT(0)

#define ACIOPHY_TOP_BIST_PHY_CFG1 0xac
#define ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN GENMASK(13, 10)

#define ACIOPHY_BIST_CFG1 0x17000
#define ACIOPHY_BIST_CFG1_CLOCK_EN BIT(0)
#define ACIOPHY_BIST_CFG1_USB_EN BIT(2)

#define ACIOPHY_BIST_CFG2 0x17004
#define ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE BIT(2)

#define ACIOPHY_BIST_MAC_USBPHY_STATUS2 0x17080
#define ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2 BIT(7)

#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1 0x17088
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PIPE_RESET_N_OV 0x100000
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV GENMASK(26, 25)

#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2 0x1708c
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV 0x200
#define ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV 0x20

#define ACIOPHY_SLEEP_CTRL 0x1b0
#define ACIOPHY_SLEEP_CTRL_TX_BIG_OV GENMASK(3, 2)
#define ACIOPHY_SLEEP_CTRL_TX_SMALL_OV GENMASK(7, 6)
#define ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV GENMASK(11, 10)

#define ACIOPHY_PLL_PCTL_FSM_CTRL1 0x1014
#define ACIOPHY_PLL_APB_REQ_OV_SEL GENMASK(21, 13)
#define ACIOPHY_PLL_COMMON_CTRL 0x1028
#define ACIOPHY_PLL_WAIT_FOR_CMN_READY_BEFORE_RESET_EXIT BIT(24)

#define ATCPHY_POWER_CTRL 0x20000
#define ATCPHY_POWER_STAT 0x20004
#define ATCPHY_POWER_SLEEP_SMALL BIT(0)
#define ATCPHY_POWER_SLEEP_BIG BIT(1)
#define ATCPHY_POWER_CLAMP_EN BIT(2)
#define ATCPHY_POWER_APB_RESET_N BIT(3)
#define ATCPHY_POWER_PHY_RESET_N BIT(4)

#define ATCPHY_MISC 0x20008
#define ATCPHY_MISC_RESET_N BIT(0)
#define ATCPHY_MISC_LANE_SWAP BIT(2)

#define ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0 0x7000
#define DP_PMA_BYTECLK_RESET BIT(0)
#define DP_MAC_DIV20_CLK_SEL BIT(1)
#define DPTXPHY_PMA_LANE_RESET_N BIT(2)
#define DPTXPHY_PMA_LANE_RESET_N_OV BIT(3)
#define DPTX_PCLK1_SELECT GENMASK(6, 4)
#define DPTX_PCLK2_SELECT GENMASK(9, 7)
#define DPRX_PCLK_SELECT GENMASK(12, 10)
#define DPTX_PCLK1_ENABLE BIT(13)
#define DPTX_PCLK2_ENABLE BIT(14)
#define DPRX_PCLK_ENABLE BIT(15)

#define ACIOPHY_DP_PCLK_STAT 0x7044
#define ACIOPHY_AUSPLL_LOCK BIT(3)

#define LN0_AUSPMA_RX_TOP 0x9000
#define LN0_AUSPMA_RX_EQ 0xA000
#define LN0_AUSPMA_RX_SHM 0xB000
#define LN0_AUSPMA_TX_TOP 0xC000
#define LN0_AUSPMA_TX_SHM 0xD000

#define LN1_AUSPMA_RX_TOP 0x10000
#define LN1_AUSPMA_RX_EQ 0x11000
#define LN1_AUSPMA_RX_SHM 0x12000
#define LN1_AUSPMA_TX_TOP 0x13000
#define LN1_AUSPMA_TX_SHM 0x14000

#define LN_AUSPMA_RX_TOP_PMAFSM 0x0010
#define LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV BIT(0)
#define LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ BIT(9)

#define LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE 0x00F0
#define LN_RX_TXMODE BIT(0)

#define LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0 0x00
#define LN_TX_CLK_EN BIT(20)
#define LN_TX_CLK_EN_OV BIT(21)

#define LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1 0x04
#define LN_RX_DIV20_RESET_N_OV BIT(29)
#define LN_RX_DIV20_RESET_N BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL2 0x08
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL3 0x0C
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL4 0x10
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL5 0x14
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL6 0x18
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL7 0x1C
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL8 0x20
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL9 0x24
#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10 0x28
#define LN_DTVREG_ADJUST GENMASK(31, 27)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11 0x2C
#define LN_DTVREG_BIG_EN BIT(23)
#define LN_DTVREG_BIG_EN_OV BIT(24)
#define LN_DTVREG_SML_EN BIT(25)
#define LN_DTVREG_SML_EN_OV BIT(26)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12 0x30
#define LN_TX_BYTECLK_RESET_SYNC_CLR BIT(22)
#define LN_TX_BYTECLK_RESET_SYNC_CLR_OV BIT(23)
#define LN_TX_BYTECLK_RESET_SYNC_EN BIT(24)
#define LN_TX_BYTECLK_RESET_SYNC_EN_OV BIT(25)
#define LN_TX_HRCLK_SEL BIT(28)
#define LN_TX_HRCLK_SEL_OV BIT(29)
#define LN_TX_PBIAS_EN BIT(30)
#define LN_TX_PBIAS_EN_OV BIT(31)

#define LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13 0x34
#define LN_TX_PRE_EN BIT(0)
#define LN_TX_PRE_EN_OV BIT(1)
#define LN_TX_PST1_EN BIT(2)
#define LN_TX_PST1_EN_OV BIT(3)
#define LN_DTVREG_ADJUST_OV BIT(15)

#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL14A 0x38
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL14B 0x3C
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL15A 0x40
#define LN_AUSPMA_RX_SHM_TJ_UNK_CTRL15B 0x44
#define LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16 0x48
#define LN_RXTERM_EN BIT(21)
#define LN_RXTERM_EN_OV BIT(22)
#define LN_RXTERM_PULLUP_LEAK_EN BIT(23)
#define LN_RXTERM_PULLUP_LEAK_EN_OV BIT(24)
#define LN_TX_CAL_CODE GENMASK(29, 25)
#define LN_TX_CAL_CODE_OV BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17 0x4C
#define LN_TX_MARGIN GENMASK(19, 15)
#define LN_TX_MARGIN_OV BIT(20)
#define LN_TX_MARGIN_LSB BIT(21)
#define LN_TX_MARGIN_LSB_OV BIT(22)
#define LN_TX_MARGIN_P1 GENMASK(26, 23)
#define LN_TX_MARGIN_P1_OV BIT(27)
#define LN_TX_MARGIN_P1_LSB GENMASK(29, 28)
#define LN_TX_MARGIN_P1_LSB_OV BIT(30)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18 0x50
#define LN_TX_P1_CODE GENMASK(3, 0)
#define LN_TX_P1_CODE_OV BIT(4)
#define LN_TX_P1_LSB_CODE GENMASK(6, 5)
#define LN_TX_P1_LSB_CODE_OV BIT(7)
#define LN_TX_MARGIN_PRE GENMASK(10, 8)
#define LN_TX_MARGIN_PRE_OV BIT(11)
#define LN_TX_MARGIN_PRE_LSB GENMASK(13, 12)
#define LN_TX_MARGIN_PRE_LSB_OV BIT(14)
#define LN_TX_PRE_LSB_CODE GENMASK(16, 15)
#define LN_TX_PRE_LSB_CODE_OV BIT(17)
#define LN_TX_PRE_CODE GENMASK(21, 18)
#define LN_TX_PRE_CODE_OV BIT(22)

#define LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19 0x54
#define LN_TX_TEST_EN BIT(21)
#define LN_TX_TEST_EN_OV BIT(22)
#define LN_TX_EN BIT(23)
#define LN_TX_EN_OV BIT(24)
#define LN_TX_CLK_DLY_CTRL_TAPGEN GENMASK(27, 25)
#define LN_TX_CLK_DIV2_EN BIT(28)
#define LN_TX_CLK_DIV2_EN_OV BIT(29)
#define LN_TX_CLK_DIV2_RST BIT(30)
#define LN_TX_CLK_DIV2_RST_OV BIT(31)

#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL20 0x58
#define LN_AUSPMA_RX_SHM_TJ_RXA_UNK_CTRL21 0x5C
#define LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22 0x60
#define LN_VREF_ADJUST_GRAY GENMASK(11, 7)
#define LN_VREF_ADJUST_GRAY_OV BIT(12)
#define LN_VREF_BIAS_SEL GENMASK(14, 13)
#define LN_VREF_BIAS_SEL_OV BIT(15)
#define LN_VREF_BOOST_EN BIT(16)
#define LN_VREF_BOOST_EN_OV BIT(17)
#define LN_VREF_EN BIT(18)
#define LN_VREF_EN_OV BIT(19)
#define LN_VREF_LPBKIN_DATA GENMASK(29, 28)
#define LN_VREF_TEST_RXLPBKDT_EN BIT(30)
#define LN_VREF_TEST_RXLPBKDT_EN_OV BIT(31)

#define LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0 0x00
#define LN_BYTECLK_RESET_SYNC_EN_OV BIT(2)
#define LN_BYTECLK_RESET_SYNC_EN BIT(3)
#define LN_BYTECLK_RESET_SYNC_CLR_OV BIT(4)
#define LN_BYTECLK_RESET_SYNC_CLR BIT(5)
#define LN_BYTECLK_RESET_SYNC_SEL_OV BIT(6)

#define LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1 0x04
#define LN_TXA_DIV2_EN_OV BIT(8)
#define LN_TXA_DIV2_EN BIT(9)
#define LN_TXA_DIV2_RESET_OV BIT(10)
#define LN_TXA_DIV2_RESET BIT(11)
#define LN_TXA_CLK_EN_OV BIT(22)
#define LN_TXA_CLK_EN BIT(23)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG0 0x08
#define LN_TXA_CAL_CTRL_OV BIT(0)
#define LN_TXA_CAL_CTRL GENMASK(18, 1)
#define LN_TXA_CAL_CTRL_BASE_OV BIT(19)
#define LN_TXA_CAL_CTRL_BASE GENMASK(23, 20)
#define LN_TXA_HIZ_OV BIT(29)
#define LN_TXA_HIZ BIT(30)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG1 0x0C
#define LN_AUSPMA_TX_SHM_TXA_IMP_REG2 0x10
#define LN_TXA_MARGIN_OV BIT(0)
#define LN_TXA_MARGIN GENMASK(18, 1)
#define LN_TXA_MARGIN_2R_OV BIT(19)
#define LN_TXA_MARGIN_2R BIT(20)

#define LN_AUSPMA_TX_SHM_TXA_IMP_REG3 0x14
#define LN_TXA_MARGIN_POST_OV BIT(0)
#define LN_TXA_MARGIN_POST GENMASK(10, 1)
#define LN_TXA_MARGIN_POST_2R_OV BIT(11)
#define LN_TXA_MARGIN_POST_2R BIT(12)
#define LN_TXA_MARGIN_POST_4R_OV BIT(13)
#define LN_TXA_MARGIN_POST_4R BIT(14)
#define LN_TXA_MARGIN_PRE_OV BIT(15)
#define LN_TXA_MARGIN_PRE GENMASK(21, 16)
#define LN_TXA_MARGIN_PRE_2R_OV BIT(22)
#define LN_TXA_MARGIN_PRE_2R BIT(23)
#define LN_TXA_MARGIN_PRE_4R_OV BIT(24)
#define LN_TXA_MARGIN_PRE_4R BIT(25)

#define LN_AUSPMA_TX_SHM_TXA_UNK_REG0 0x18
#define LN_AUSPMA_TX_SHM_TXA_UNK_REG1 0x1C
#define LN_AUSPMA_TX_SHM_TXA_UNK_REG2 0x20

#define LN_AUSPMA_TX_SHM_TXA_LDOCLK 0x24
#define LN_LDOCLK_BYPASS_SML_OV BIT(8)
#define LN_LDOCLK_BYPASS_SML BIT(9)
#define LN_LDOCLK_BYPASS_BIG_OV BIT(10)
#define LN_LDOCLK_BYPASS_BIG BIT(11)
#define LN_LDOCLK_EN_SML_OV BIT(12)
#define LN_LDOCLK_EN_SML BIT(13)
#define LN_LDOCLK_EN_BIG_OV BIT(14)
#define LN_LDOCLK_EN_BIG BIT(15)

/* LPDPTX registers */
#define LPDPTX_AUX_CFG_BLK_AUX_CTRL 0x0000
#define LPDPTX_BLK_AUX_CTRL_PWRDN BIT(4)
#define LPDPTX_BLK_AUX_RXOFFSET GENMASK(25, 22)

#define LPDPTX_AUX_CFG_BLK_AUX_LDO_CTRL 0x0008

#define LPDPTX_AUX_CFG_BLK_AUX_MARGIN 0x000c
#define LPDPTX_MARGIN_RCAL_RXOFFSET_EN BIT(5)
#define LPDPTX_AUX_MARGIN_RCAL_TXSWING GENMASK(10, 6)

#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG0 0x0204
#define LPDPTX_CFG_PMA_AUX_SEL_LF_DATA BIT(15)

#define LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1 0x0208
#define LPDPTX_CFG_PMA_PHYS_ADJ GENMASK(22, 20)
#define LPDPTX_CFG_PMA_PHYS_ADJ_OV BIT(19)

#define LPDPTX_AUX_CONTROL 0x4000
#define LPDPTX_AUX_PWN_DOWN 0x10
#define LPDPTX_AUX_CLAMP_EN 0x04
#define LPDPTX_SLEEP_B_BIG_IN 0x02
#define LPDPTX_SLEEP_B_SML_IN 0x01
#define LPDPTX_TXTERM_CODEMSB 0x400
#define LPDPTX_TXTERM_CODE GENMASK(9, 5)

/* pipehandler registers */
#define PIPEHANDLER_OVERRIDE 0x00
#define PIPEHANDLER_OVERRIDE_RXVALID BIT(0)
#define PIPEHANDLER_OVERRIDE_RXDETECT BIT(2)

#define PIPEHANDLER_OVERRIDE_VALUES 0x04
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 BIT(1)
#define PIPEHANDLER_OVERRIDE_VAL_RXDETECT1 BIT(2)
#define PIPEHANDLER_OVERRIDE_VAL_PHY_STATUS BIT(4)

#define PIPEHANDLER_MUX_CTRL 0x0c
#define PIPEHANDLER_MUX_CTRL_CLK GENMASK(5, 3)
#define PIPEHANDLER_MUX_CTRL_DATA GENMASK(2, 0)
#define PIPEHANDLER_MUX_CTRL_CLK_OFF 0
#define PIPEHANDLER_MUX_CTRL_CLK_USB3 1
#define PIPEHANDLER_MUX_CTRL_CLK_USB4 2
#define PIPEHANDLER_MUX_CTRL_CLK_DUMMY 4

#define PIPEHANDLER_MUX_CTRL_DATA_USB3 0
#define PIPEHANDLER_MUX_CTRL_DATA_USB4 1
#define PIPEHANDLER_MUX_CTRL_DATA_DUMMY 2

#define PIPEHANDLER_LOCK_REQ 0x10
#define PIPEHANDLER_LOCK_ACK 0x14
#define PIPEHANDLER_LOCK_EN BIT(0)

#define PIPEHANDLER_AON_GEN 0x1C
#define PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN BIT(4)
#define PIPEHANDLER_AON_GEN_DWC3_RESET_N BIT(0)

#define PIPEHANDLER_NONSELECTED_OVERRIDE 0x20
#define PIPEHANDLER_NATIVE_RESET BIT(12)
#define PIPEHANDLER_DUMMY_PHY_EN BIT(15)
#define PIPEHANDLER_NATIVE_POWER_DOWN GENMASK(3, 0)

#define PIPEHANDLER_LOCK_ACK_TIMEOUT_US 1000

/* USB2 PHY regs */
#define USB2PHY_USBCTL 0x00
#define USB2PHY_USBCTL_USB_MODE 0x7
#define USB2PHY_USBCTL_RUN 2
#define USB2PHY_USBCTL_ISOLATION 4

#define USB2PHY_CTL 0x04
#define USB2PHY_CTL_RESET BIT(0)
#define USB2PHY_CTL_PORT_RESET BIT(1)
#define USB2PHY_CTL_APB_RESET_N BIT(2)
#define USB2PHY_CTL_SIDDQ BIT(3)

#define USB2PHY_SIG 0x08
#define USB2PHY_SIG_VBUSDET_FORCE_VAL BIT(0)
#define USB2PHY_SIG_VBUSDET_FORCE_EN BIT(1)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL BIT(2)
#define USB2PHY_SIG_VBUSVLDEXT_FORCE_EN BIT(3)
#define USB2PHY_SIG_HOST (7 << 12)

#define USB2PHY_MISCTUNE 0x1c
#define USB2PHY_MISCTUNE_APBCLK_GATE_OFF BIT(29)
#define USB2PHY_MISCTUNE_REFCLK_GATE_OFF BIT(30)

/*
 * The usb-drd's ADT reg 5, 16 KiB below the PIPE handler, not in the DT: its power control
 * ("pwrctl", aurora #2072's names; macOS 13's t6020 stores match it, Tanabota
 * notes/sleep/m2pro-73-usb-keep-2072.md)
 */
#define ATC_PWRCTL_FROM_PIPEHANDLER	0x4000
#define ATC_PWRCTL_CFG			0x00
#define ATC_PWRCTL_CFG_STATE_REQ	GENMASK(5, 4)
#define ATC_PWRCTL_STATUS		0x04
#define ATC_PWRCTL_STATUS_SLEEP		BIT(20)
#define ATC_PWRCTL_EVENTS		0x08
#define ATC_PWRCTL_ENABLE		0x10
#define ATC_PWRCTL_CLEAR		0x14
/* macOS W-c/W-d (a device on the port): 1 for ~2.7 ms after D3 at the entry and ~4 ms before D0 at the wake */
#define ATC_PWRCTL_RESTORE		0x18
#define ATC_PWRCTL_EVENT_D0_ON		BIT(0)
#define ATC_PWRCTL_EVENT_VDD_OFF	BIT(1)
#define ATC_PWRCTL_EVENT_WAKE		GENMASK(3, 2)
#define ATC_PWRCTL_TIMEOUT_US		200000

/* dwc3-apple's keep2 submode for the usb2 PHY's set_mode (bench), the arms in bits 1:0 */
#define ATC_USB2_KEEP2			0x6b320000
#define ATC_KEEP2_A			BIT(0)
#define ATC_KEEP2_B			BIT(1)
#define ATC_KEEP2_C			BIT(2)
/* dwc3-apple asks, at the sleep's start, whether this port would keep its host: no state change */
#define ATC_KEEP2_ASK			BIT(7)

static bool s2r_assume_cut;

/*
 * A USB2 port in host mode gets SIG's host bits before the PHY is started at a power-on, as it has them at boot
 * (iBoot's 0xc1700f) and over a macOS sleep (SIG lives in AON and is never rewritten at the wake). After a power cut
 * SIG is back at its reset value (0x1c10004, host 0), and selecting host on the running PHY afterwards leaves the
 * port without a connection (the Dell's USB2 hub after a wake: SIG 0x41700f, PORTSC RxDetect; aurora da332fd028f9).
 */
static bool usb2_host_first = true;
module_param(usb2_host_first, bool, 0644);
MODULE_PARM_DESC(usb2_host_first, "a USB2 port last in host mode gets SIG's host bits before the PHY starts at a power-on");

/* bench keep2 arm C: dwc3-apple's arm B with macOS's wake order and the pwrctl +0x18 restore pulse */
static bool keep2_c;
module_param(keep2_c, bool, 0644);
MODULE_PARM_DESC(keep2_c, "bench: with dwc3_apple.keep2=2, run arm C (macOS's wake order with the pwrctl restore pulse)");

/* bench keep2 arm C (a): at the wake only the PHY core's power-up inside +0x18, as macOS; no PIPE or mode restore */
static bool keep2_c_mac;
module_param(keep2_c_mac, bool, 0644);
MODULE_PARM_DESC(keep2_c_mac, "bench: with keep2_c, the entry powers the PHY core down with macOS's own writes inside the +0x18 window (W-d/e/g)");
static bool keep2_c_phy;
module_param(keep2_c_phy, bool, 0644);
MODULE_PARM_DESC(keep2_c_phy, "bench: with keep2_c, the wake powers the PHY core up only (no PIPE park, no mode set), as macOS");
static unsigned int keep2_ports = BIT(2);
module_param(keep2_ports, uint, 0644);
MODULE_PARM_DESC(keep2_ports, "keep2 on these ATC ports (bit N: atcN, j416s die 0); the others sleep as sleep_keep_hcd or are stopped");

enum atcphy_generation {
	ATCPHY_GENERATION_T8103,
	ATCPHY_GENERATION_T8122,
};

enum atcphy_dp_link_rate {
	ATCPHY_DP_LINK_RATE_RBR,
	ATCPHY_DP_LINK_RATE_HBR,
	ATCPHY_DP_LINK_RATE_HBR2,
	ATCPHY_DP_LINK_RATE_HBR3,
};

/**
 * enum atcphy_pipehandler_state - States of the PIPE mux interface ("pipehandler")
 * @ATCPHY_PIPEHANDLER_STATE_DUMMY: "Dummy PHY" (disables USB3, USB2 only)
 * @ATCPHY_PIPEHANDLER_STATE_USB3: USB3 directly connected to the Type-C port
 * @ATCPHY_PIPEHANDLER_STATE_USB4: USB3 tunneled via USB4/Thunderbolt
 *
 * DWC3's USB3 PIPE interface is connected to a multiplexer inside this PHY
 * which can switch between a dummy state (which effectively disables any USB3
 * support and falls back to USB2 only operation via the separate ULPI interface),
 * a USB3 state (for regular USB3 or USB3+DisplayPort operation) and a USB4 state
 * (for USB3 tunneled via USB4/Thunderbolt).
 */
enum atcphy_pipehandler_state {
	ATCPHY_PIPEHANDLER_STATE_DUMMY,
	ATCPHY_PIPEHANDLER_STATE_USB3,
	ATCPHY_PIPEHANDLER_STATE_USB4,
};

/**
 * enum atcphy_mode - Operating modes of the PHY
 * @APPLE_ATCPHY_MODE_OFF: all PHYs powered off
 * @APPLE_ATCPHY_MODE_USB2: Nothing on the four SS lanes (i.e. USB2 only on D-/+)
 * @APPLE_ATCPHY_MODE_USB3: USB3 on two lanes, nothing on the other two
 * @APPLE_ATCPHY_MODE_USB3_DP: USB3 on two lanes and DisplayPort on the other two
 * @APPLE_ATCPHY_MODE_TBT: Thunderbolt on all lanes
 * @APPLE_ATCPHY_MODE_USB4: USB4 on all lanes
 * @APPLE_ATCPHY_MODE_DP: DisplayPort on all lanes
 */
enum atcphy_mode {
	APPLE_ATCPHY_MODE_OFF,
	APPLE_ATCPHY_MODE_USB2,
	APPLE_ATCPHY_MODE_USB3,
	APPLE_ATCPHY_MODE_USB3_DP,
	APPLE_ATCPHY_MODE_TBT,
	APPLE_ATCPHY_MODE_USB4,
	APPLE_ATCPHY_MODE_DP,
};

enum atcphy_lane {
	APPLE_ATCPHY_LANE_0,
	APPLE_ATCPHY_LANE_1,
};

/* Link rate configuration, field names are taken from XNU debug output or register names */
struct atcphy_dp_link_rate_configuration {
	u16 freqinit_count_target;
	u16 fbdivn_frac_den;
	u16 fbdivn_frac_num;
	u16 pclk_div_sel;
	u8 lfclk_ctrl;
	u8 vclk_op_divn;
	bool plla_clkout_vreg_bypass;
	bool txa_ldoclk_bypass;
	bool txa_div2_en;
};

/* Crossbar and lane configuration */
struct atcphy_mode_configuration {
	u32 crossbar;
	u32 crossbar_dp_single_pma;
	bool crossbar_dp_both_pma;
	enum atcphy_lane_mode lane_mode[2];
	bool dp_lane[2];
	bool set_swap;
};

struct apple_atcphy;

struct atcphy_hw {
	void (*configure_post_tunable)(struct apple_atcphy *, enum atcphy_mode);
	enum atcphy_generation gen;
	int aciophy_lane_mode;
	int aciophy_crossbar;
	/*
	 * park_dummy_phy: keep the dummy PIPE backend enabled whenever the PIPE
	 * is parked; the lock handshake that starts the next PIPE change is only
	 * acknowledged while it runs (aurora 69c8d2d5, T8122; T6020: JJRPF R59T).
	 * restore_after_pd_off: a sleep with a power cut resets the block; bring
	 * the tracked state back at resume (aurora 9ebfd5a2, by function).
	 */
	bool park_dummy_phy;
	bool restore_after_pd_off;
};

/**
 * struct apple_atcphy - Apple Type-C PHY device struct
 * @np: Device node pointer
 * @dev: Device pointer
 * @tunables: Firmware-provided tunable parameters
 * @tunables.axi2af: AXI to AF interface tunables
 * @tunables.common: Common tunables for all lanes
 * @tunables.lane_usb3: USB3 lane-specific tunables
 * @tunables.lane_dp: DisplayPort lane-specific tunables
 * @tunables.lane_usb4: USB4 lane-specific tunables
 * @tunables.cio_top: ACIOPHY top tunables for USB4/Thunderbolt mode (optional)
 * @mode: Current PHY operating mode
 * @swap_lanes: True if lanes must be swapped due to cable orientation
 * @dp_link_rate: DisplayPort link rate
 * @pipehandler_up: True if the PIPE mux ("pipehandler") is set to USB3 or USB4 mode
 * @regs: Memory-mapped registers
 * @regs.core: Core registers
 * @regs.axi2af: AXI to Apple Fabric interface registers
 * @regs.usb2phy: USB2 PHY registers
 * @regs.pipehandler: USB3 PIPE interface ("pipehandler") registers
 * @regs.lpdptx: DisplayPort registers
 * @res: Resources for memory-mapped registers, used to verify that tunables aren't out of bounds
 * @res.core: Core register resource
 * @res.axi2af: AXI to Apple Fabric interface resource
 * @phys: PHY instances
 * @phys.usb2: USB2 PHY instance
 * @phys.usb3: USB3 PHY instance
 * @phys.dp: DisplayPort PHY instance
 * @phy_provider: PHY provider instance
 * @rcdev: Reset controller device
 * @sw: Type-C switch instance
 * @mux: Type-C mux instance
 * @lock: Mutex for synchronizing register access across PHY, Type-C switch/mux and reset controller
 */
struct apple_atcphy {
	struct device_node *np;
	struct device *dev;

	struct {
		struct apple_tunable *axi2af;
		struct apple_tunable *common[2];
		struct apple_tunable *lane_usb3[2];
		struct apple_tunable *lane_dp[2];
		struct apple_tunable *lane_usb4[2];
		struct apple_tunable *cio_top;
	} tunables;

	const struct atcphy_hw *hw;
	enum atcphy_mode mode;
	int dp_link_rate;
	bool swap_lanes;

	/* DP-over-USB4 tunnel pixel clock (apple_atc_dp_tunnel_rate) */
	bool tunnel_attempted, tunnel_saved;
	u32 tunnel_saved_regs[12];
	/* DP IN adapters (BIT(dpin)) whose pixel clock runs, and their rates */
	u8 tunnel_users;
	u8 tunnel_dpin_rate[2];
	u8 tunnel_slept;
	bool pipehandler_up;
	/* restore_after_pd_off: the block lost its state in a sleep with a power cut */
	bool pd_was_off;
	/* bench drd5: the usb-drd's reg 5, mapped from resume_early to complete */
	void __iomem *drd5;
	/* s2r_assume_cut: from PM_SUSPEND_PREPARE to PM_POST_SUSPEND, keep the mode (see usb3_power_off) */
	bool sleep_keep_mode;
	/* usb3_power_off kept the mode for a sleep; PM_POST_SUSPEND sets it again unless a cut was restored */
	bool sleep_kept_off;
	struct notifier_block pm_nb;
	/*
	 * bench keep2 (dwc3_apple.keep2): the arms dwc3-apple asked for this sleep, the arms the
	 * entry carried out, the usb2 PHY's power on skipped by a restore, the power control's
	 * last clear pending for complete, a core found unpowered after D3, the usb-drd's reg 5
	 */
	u8 keep2_req;
	u8 keep2_slept;
	bool keep2_skip_usb2_on;
	bool usb2_host; /* the USB2 PHY's last set_mode was host */
	bool usb2_after_cut; /* bench usb2_repower_wake: restored after a power cut, not yet re-powered */
	bool keep2_clear;
	bool keep2_aon;
	bool keep2_faulted;
	bool keep2_d_held[2];
	struct device_link *keep2_d_links[2];
	void __iomem *pwrctl;

	struct {
		void __iomem *core;
		void __iomem *axi2af;
		void __iomem *usb2phy;
		void __iomem *pipehandler;
		void __iomem *lpdptx;
	} regs;

	struct {
		struct resource *core;
		struct resource *axi2af;
		struct resource *pipehandler;
	} res;

	struct {
		struct phy *usb2;
		struct phy *usb3;
		struct phy *dp;
	} phys;
	struct phy_provider *phy_provider;

	struct reset_controller_dev rcdev;

	struct mutex lock;
};

/* atcN from the PHY's address on die 0 (0x703000000 + N * 0x400000000), or -1 */
static int atcphy_atc_index(struct apple_atcphy *atcphy)
{
	unsigned long long a;

	if (sscanf(dev_name(atcphy->dev), "%llx.", &a) != 1 || (a & 0xffffffff) != 0x03000000)
		return -1;
	a >>= 32;
	if (a < 7 || (a - 7) % 4 || (a - 7) / 4 > 3)
		return -1;
	return (a - 7) / 4;
}

/* keep2's arms on this port (keep2_ports; atc0's xHCI never came back from half of them, 4 of 4, 11-30 and 12-02) */
static bool atcphy_keep2_port(struct apple_atcphy *atcphy)
{
	int n = atcphy_atc_index(atcphy);

	return n >= 0 && (keep2_ports & BIT(n));
}

/* the port's mode keeps a host over a sleep: plain USB, not a USB4/TBT tunnel or DP only */
static bool atcphy_keep2_mode(struct apple_atcphy *atcphy)
{
	return atcphy->mode == APPLE_ATCPHY_MODE_USB2 || atcphy->mode == APPLE_ATCPHY_MODE_USB3 ||
	       atcphy->mode == APPLE_ATCPHY_MODE_USB3_DP;
}

static const struct {
	const struct atcphy_mode_configuration normal;
	const struct atcphy_mode_configuration swapped;
	bool enable_dp_aux;
	enum atcphy_pipehandler_state pipehandler_state;
} atcphy_modes[] = {
	[APPLE_ATCPHY_MODE_OFF] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false, /* doesn't matter since the SS lanes are off */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB2] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_OFF, ACIOPHY_LANE_MODE_OFF},
			.dp_lane = {false, false},
			.set_swap = false, /* doesn't matter since the SS lanes are off */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB3] = {
		/*
		 * Setting up the lanes as DP/USB3 is intentional here, USB3/USB3 does not work
		 * and isn't required since this PHY does not support 20GBps mode anyway.
		 * The only difference to APPLE_ATCPHY_MODE_USB3_DP is that DP Aux is not enabled.
		 */
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB3, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {false, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_USB3},
			.dp_lane = {true, false},
			.set_swap = true,
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB3,
	},
	[APPLE_ATCPHY_MODE_USB3_DP] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB3, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {false, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB3_DP_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_USB3},
			.dp_lane = {true, false},
			.set_swap = true,
		},
		.enable_dp_aux = true,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB3,
	},
	[APPLE_ATCPHY_MODE_TBT] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_NONE,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
	[APPLE_ATCPHY_MODE_USB4] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_USB4_DPIN,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_USB4_SWAPPED,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_USB4_DPIN,
			.crossbar_dp_both_pma = false,
			.lane_mode = {ACIOPHY_LANE_MODE_USB4, ACIOPHY_LANE_MODE_USB4},
			.dp_lane = {false, false},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = false,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_USB4,
	},
	[APPLE_ATCPHY_MODE_DP] = {
		.normal = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK100,
			.crossbar_dp_both_pma = true,
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {true, true},
			.set_swap = false,
		},
		.swapped = {
			.crossbar = ACIOPHY_CROSSBAR_PROTOCOL_DP,
			.crossbar_dp_single_pma = ACIOPHY_CROSSBAR_DP_SINGLE_PMA_UNK008,
			.crossbar_dp_both_pma = false, /* intentionally false */
			.lane_mode = {ACIOPHY_LANE_MODE_DP, ACIOPHY_LANE_MODE_DP},
			.dp_lane = {true, true},
			.set_swap = false, /* intentionally false */
		},
		.enable_dp_aux = true,
		.pipehandler_state = ATCPHY_PIPEHANDLER_STATE_DUMMY,
	},
};

static const struct atcphy_dp_link_rate_configuration dp_lr_config[] = {
	[ATCPHY_DP_LINK_RATE_RBR] = {
		.freqinit_count_target = 0x21c,
		.fbdivn_frac_den = 0x0,
		.fbdivn_frac_num = 0x0,
		.pclk_div_sel = 0x13,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x2,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = true,
	},
	[ATCPHY_DP_LINK_RATE_HBR] = {
		.freqinit_count_target = 0x1c2,
		.fbdivn_frac_den = 0x3ffe,
		.fbdivn_frac_num = 0x1fff,
		.pclk_div_sel = 0x9,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x2,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = false,
	},
	[ATCPHY_DP_LINK_RATE_HBR2] = {
		.freqinit_count_target = 0x1c2,
		.fbdivn_frac_den = 0x3ffe,
		.fbdivn_frac_num = 0x1fff,
		.pclk_div_sel = 0x4,
		.lfclk_ctrl = 0x5,
		.vclk_op_divn = 0x0,
		.plla_clkout_vreg_bypass = true,
		.txa_ldoclk_bypass = true,
		.txa_div2_en = false,
	},
	[ATCPHY_DP_LINK_RATE_HBR3] = {
		.freqinit_count_target = 0x2a3,
		.fbdivn_frac_den = 0x3ffc,
		.fbdivn_frac_num = 0x2ffd,
		.pclk_div_sel = 0x4,
		.lfclk_ctrl = 0x6,
		.vclk_op_divn = 0x0,
		.plla_clkout_vreg_bypass = false,
		.txa_ldoclk_bypass = false,
		.txa_div2_en = false,
	},
};

static inline void mask32(void __iomem *reg, u32 mask, u32 set)
{
	u32 value = readl(reg);

	value &= ~mask;
	value |= set;
	writel(value, reg);
}

static inline void core_mask32(struct apple_atcphy *atcphy, u32 reg, u32 mask, u32 set)
{
	mask32(atcphy->regs.core + reg, mask, set);
}

static inline void set32(void __iomem *reg, u32 set)
{
	mask32(reg, 0, set);
}

static inline void core_set32(struct apple_atcphy *atcphy, u32 reg, u32 set)
{
	core_mask32(atcphy, reg, 0, set);
}

static inline void clear32(void __iomem *reg, u32 clear)
{
	mask32(reg, clear, 0);
}

static inline void core_clear32(struct apple_atcphy *atcphy, u32 reg, u32 clear)
{
	core_mask32(atcphy, reg, clear, 0);
}

static const struct atcphy_mode_configuration *atcphy_get_mode_config(struct apple_atcphy *atcphy,
								      enum atcphy_mode mode)
{
	if (atcphy->swap_lanes)
		return &atcphy_modes[mode].swapped;
	else
		return &atcphy_modes[mode].normal;
}

static void atcphy_apply_tunables(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	const int lane0 = atcphy->swap_lanes ? 1 : 0;
	const int lane1 = atcphy->swap_lanes ? 0 : 1;

	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.common[0]);
	apple_tunable_apply(atcphy->regs.axi2af, atcphy->tunables.axi2af);
	apple_tunable_apply(atcphy->regs.core, atcphy->tunables.common[1]);

	switch (mode) {
	/*
	 * USB 3.2 Gen 2x2 / SuperSpeed 20Gbps is not supported by this hardware and applying USB3
	 * tunables to both lanes does not result in a working PHY configuration. Thus, both
	 * USB3-only and USB3/DP get the same tunable setup here.
	 */
	case APPLE_ATCPHY_MODE_USB3:
	case APPLE_ATCPHY_MODE_USB3_DP:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb3[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane1]);
		break;

	case APPLE_ATCPHY_MODE_DP:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_dp[lane1]);
		break;

	/*
	 * Even though the various Thunderbolt versions and USB4 are different protocols they need
	 * the same tunables. The actual protocol-specific setup happens inside the Thunderbolt/USB4
	 * native host interface.
	 */
	case APPLE_ATCPHY_MODE_TBT:
	case APPLE_ATCPHY_MODE_USB4:
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb4[lane0]);
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.lane_usb4[lane1]);
		/*
		 * Without these, starting a DP tunnel's pixel clock drops the USB4 link
		 * in one plug orientation.
		 */
		apple_tunable_apply(atcphy->regs.core, atcphy->tunables.cio_top);
		break;

	case APPLE_ATCPHY_MODE_OFF:
	case APPLE_ATCPHY_MODE_USB2:
		break;
	}
}

static int __atcphy_pipehandler_lock(struct apple_atcphy *atcphy, bool quiet)
{
	int ret;
	u32 reg;

	if (readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ) & PIPEHANDLER_LOCK_EN) {
		dev_warn(atcphy->dev, "Pipehandler already locked\n");
		return 0;
	}

	set32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);

	ret = readl_poll_timeout(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK, reg,
				 reg & PIPEHANDLER_LOCK_EN, 10, PIPEHANDLER_LOCK_ACK_TIMEOUT_US);
	if (ret) {
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, 1);
		if (quiet)
			dev_dbg(atcphy->dev, "Pipehandler lock not acked.\n");
		else
			dev_warn(atcphy->dev, "Pipehandler lock not acked.\n");
	}

	return ret;
}

static int atcphy_pipehandler_lock(struct apple_atcphy *atcphy)
{
	return __atcphy_pipehandler_lock(atcphy, false);
}

static int atcphy_pipehandler_unlock(struct apple_atcphy *atcphy)
{
	int ret;
	u32 reg;

	clear32(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_REQ, PIPEHANDLER_LOCK_EN);
	ret = readl_poll_timeout(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK, reg,
				 !(reg & PIPEHANDLER_LOCK_EN), 10, PIPEHANDLER_LOCK_ACK_TIMEOUT_US);
	if (ret)
		dev_warn(atcphy->dev, "Pipehandler lock release not acked.\n");

	return ret;
}

static int atcphy_pipehandler_check(struct apple_atcphy *atcphy)
{
	int ret;

	lockdep_assert_held(&atcphy->lock);

	if (readl(atcphy->regs.pipehandler + PIPEHANDLER_LOCK_ACK) & PIPEHANDLER_LOCK_EN) {
		dev_warn(atcphy->dev, "Pipehandler already locked\n");

		ret = atcphy_pipehandler_unlock(atcphy);
		if (ret) {
			dev_err(atcphy->dev, "Failed to unlock pipehandler\n");
			return ret;
		}
	}

	return 0;
}

static void atcphy_clear_nonselected_phy_reset(struct apple_atcphy *atcphy)
{
	/* Clear reset for non-selected USB3 PHY (?) */
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 3));
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
		PIPEHANDLER_NATIVE_RESET);
}

static void atcphy_configure_pipehandler_usb3_host_t8122(struct apple_atcphy *atcphy)
{
	int ret;
	u32 reg;

	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
	/* This should be a mask, but unsure what bits should be cleared */
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PIPE_RESET_N_OV | FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 2),
	       atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV1);
	/* This should be a mask, but unsure what bits should be cleared */
	writel(ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV | ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV,
	       atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_CFG_OV2);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN\n");
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 !(reg & ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2\n");

	core_set32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	core_mask32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1, ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV,
		    FIELD_PREP(ACIOPHY_BIST_MAC_USBPHY_CFG_OV1_LN0_PWR_DOWN_OV, 3));

	/* there is a read and write of ACIOPHY_BIST_MAC_USBPHY_CFG_OV2 here with same values */
	udelay(10);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN 2nd toggle\n");
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_MAC_USBPHY_STATUS2, reg,
				 !(reg & ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_MAC_USBPHY_STATUS2_LN0_PHY_STATUS2 2nd time\n");
	core_set32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_BIST_CFG2, ACIOPHY_BIST_CFG2_LN0_PHY_STATUS_RE);

	atcphy_clear_nonselected_phy_reset(atcphy);

	core_clear32(atcphy, ACIOPHY_BIST_MAC_USBPHY_CFG_OV2,
		     ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_RESET_N_OV | ACIOPHY_BIST_MAC_USBPHY_CFG_OV2_LN0_PWR_DOWN_OV);
	core_set32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_BIST_CFG1, reg,
				 (reg & ACIOPHY_BIST_CFG1_USB_EN), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_BIST_CFG1_USB_EN 3rd toggle\n");
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_USB_EN);
	core_clear32(atcphy, ACIOPHY_BIST_CFG1, ACIOPHY_BIST_CFG1_CLOCK_EN);
}

static void atcphy_configure_pipehandler_usb3_host_t8103(struct apple_atcphy *atcphy)
{
	bool failed = false;
	int ret;
	u32 reg;

	/* A host start over an uncut PHY (a refused sleep) finds CLK_EN | BIST_EN still set: no edge (aurora #6187) */
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);
	core_set32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG0,
		   ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N);
	core_set32(atcphy, ACIOPHY_TOP_BIST_OV_CFG, ACIOPHY_TOP_BIST_OV_CFG_LN0_RESET_N_OV);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 !(reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK23), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev,
			 "Timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK23\n");

	core_set32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		   ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		     ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);

	core_mask32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG1,
		    ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN,
		    FIELD_PREP(ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN, 3));

	core_set32(atcphy, ACIOPHY_TOP_BIST_OV_CFG,
		   ACIOPHY_TOP_BIST_OV_CFG_LN0_PWR_DOWN_OV);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN);
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 (reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK0), 10, 10000);
	if (ret) {
		dev_warn(atcphy->dev,
			 "timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK0\n");
		failed = true;
	}

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_TOP_PHY_STAT, reg,
				 !(reg & ACIOPHY_TOP_PHY_STAT_LN0_UNK23), 10, 10000);
	if (ret) {
		dev_warn(atcphy->dev,
			 "timed out waiting for ACIOPHY_TOP_PHY_STAT_LN0_UNK23\n");
		failed = true;
	}

	core_set32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		   ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_READ_CTRL,
		     ACIOPHY_TOP_BIST_READ_CTRL_LN0_PHY_STATUS_RE);

	if (!failed)
		atcphy_clear_nonselected_phy_reset(atcphy);

	/* Release the overrides and finish the strobe, leaving the BIST state clean for the next start */
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_OV_CFG);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_CLK_EN);
	core_set32(atcphy, ACIOPHY_TOP_BIST_CIOPHY_CFG1,
		   ACIOPHY_TOP_BIST_CIOPHY_CFG1_BIST_EN);
	writel(0, atcphy->regs.core + ACIOPHY_TOP_BIST_CIOPHY_CFG1);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG0,
		     ACIOPHY_TOP_BIST_PHY_CFG0_LN0_RESET_N);
	core_clear32(atcphy, ACIOPHY_TOP_BIST_PHY_CFG1,
		     ACIOPHY_TOP_BIST_PHY_CFG1_LN0_PWR_DOWN);
}

static void atcphy_pipehandler_set_mux(struct apple_atcphy *atcphy, u32 data, u32 clk)
{
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
	       FIELD_PREP(PIPEHANDLER_MUX_CTRL_CLK, PIPEHANDLER_MUX_CTRL_CLK_OFF));
	udelay(10);
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_DATA,
	       FIELD_PREP(PIPEHANDLER_MUX_CTRL_DATA, data));
	udelay(10);
	mask32(atcphy->regs.pipehandler + PIPEHANDLER_MUX_CTRL, PIPEHANDLER_MUX_CTRL_CLK,
	       FIELD_PREP(PIPEHANDLER_MUX_CTRL_CLK, clk));
	udelay(10);
}

static int atcphy_configure_pipehandler_usb3(struct apple_atcphy *atcphy, bool host)
{
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;

	/*
	 * Only host mode requires this unknown BIST sequence to work correctly, possibly due to
	 * some hardware quirk. Guest mode breaks if we try to apply this sequence.
	 */
	if (host) {
		/* Force disable link detection */
		clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
			PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
		set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE,
		      PIPEHANDLER_OVERRIDE_RXVALID);
		set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE,
		      PIPEHANDLER_OVERRIDE_RXDETECT);

		ret = atcphy_pipehandler_lock(atcphy);
		if (ret) {
			dev_err(atcphy->dev, "Failed to lock pipehandler");
			return ret;
		}

		/* BIST dance */
		if (atcphy->hw->gen == ATCPHY_GENERATION_T8103)
			atcphy_configure_pipehandler_usb3_host_t8103(atcphy);
		else
			atcphy_configure_pipehandler_usb3_host_t8122(atcphy);
	}

	/* Configure PIPE mux to USB3 PHY */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_USB3,
				   PIPEHANDLER_MUX_CTRL_CLK_USB3);

	/* Remove link detection override */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	/* Pipehandler was only locked when the BIST sequence was applied for host mode */
	if (host) {
		ret = atcphy_pipehandler_unlock(atcphy);
		if (ret)
			dev_warn(atcphy->dev, "Failed to unlock pipehandler");
	}

	return 0;
}

static int atcphy_configure_pipehandler_usb4(struct apple_atcphy *atcphy)
{
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;

	/* Force disable link detection */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
		PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	ret = atcphy_pipehandler_lock(atcphy);
	if (ret) {
		dev_err(atcphy->dev, "Failed to lock pipehandler\n");
		return ret;
	}

	/* Configure PIPE mux to the USB4/Thunderbolt controller */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_USB4,
				   PIPEHANDLER_MUX_CTRL_CLK_USB4);

	/* Remove link detection override */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	ret = atcphy_pipehandler_unlock(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Failed to unlock pipehandler\n");

	return 0;
}

/*
 * @cut: the park at the wake after a power cut, with dwc3 held in reset and the PHY powered off: nothing drives
 * the PIPE, so its lock is never acked (every port, every wake, nothing plugged; Tanabota todo 229). The mux is
 * set without the lock all the same, as on any failed lock here, so that failure is logged at debug only. A park
 * of a running controller (usb3 power-off, dwc3 reset) still warns: there a failed lock means a live PIPE.
 */
static int __atcphy_configure_pipehandler_dummy(struct apple_atcphy *atcphy, bool cut)
{
	int ret;

	ret = atcphy_pipehandler_check(atcphy);
	if (ret)
		return ret;

	/* Force disable link detection */
	clear32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE_VALUES,
		PIPEHANDLER_OVERRIDE_VAL_RXDETECT0 | PIPEHANDLER_OVERRIDE_VAL_RXDETECT1);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXVALID);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_OVERRIDE, PIPEHANDLER_OVERRIDE_RXDETECT);

	ret = __atcphy_pipehandler_lock(atcphy, cut);
	if (ret && cut)
		dev_dbg(atcphy->dev, "Failed to lock pipehandler after the power cut\n");
	else if (ret)
		dev_warn(atcphy->dev, "Failed to lock pipehandler");

	/* Switch to dummy PHY */
	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
				   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);

	ret = atcphy_pipehandler_unlock(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Failed to unlock pipehandler");

	mask32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	       PIPEHANDLER_NATIVE_POWER_DOWN, FIELD_PREP(PIPEHANDLER_NATIVE_POWER_DOWN, 2));
	set32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
	      PIPEHANDLER_NATIVE_RESET);
	/*
	 * iBoot leaves the dummy PHY enabled and it resets with the PHY's power
	 * domain, after which every USB3 start fails with "Pipehandler lock not
	 * acked": set it again on every park (T6020, JJRPF R59T/R59U).
	 */
	if (atcphy->hw->park_dummy_phy)
		set32(atcphy->regs.pipehandler + PIPEHANDLER_NONSELECTED_OVERRIDE,
		      PIPEHANDLER_DUMMY_PHY_EN);

	return 0;
}

static int atcphy_configure_pipehandler_dummy(struct apple_atcphy *atcphy)
{
	return __atcphy_configure_pipehandler_dummy(atcphy, false);
}

static int atcphy_configure_pipehandler(struct apple_atcphy *atcphy, bool host)
{
	int ret = -EINVAL;

	lockdep_assert_held(&atcphy->lock);

	switch (atcphy_modes[atcphy->mode].pipehandler_state) {
	case ATCPHY_PIPEHANDLER_STATE_USB3:
		ret = atcphy_configure_pipehandler_usb3(atcphy, host);
		atcphy->pipehandler_up = true;
		break;
	case ATCPHY_PIPEHANDLER_STATE_USB4:
		ret = atcphy_configure_pipehandler_usb4(atcphy);
		atcphy->pipehandler_up = true;
		break;
	case ATCPHY_PIPEHANDLER_STATE_DUMMY:
		ret = atcphy_configure_pipehandler_dummy(atcphy);
		atcphy->pipehandler_up = false;
		break;
	}

	return ret;
}

static void atcphy_setup_pipehandler(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	atcphy_pipehandler_set_mux(atcphy, PIPEHANDLER_MUX_CTRL_DATA_DUMMY,
				   PIPEHANDLER_MUX_CTRL_CLK_DUMMY);
}

static void atcphy_configure_lanes(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	const struct atcphy_mode_configuration *mode_cfg = atcphy_get_mode_config(atcphy, mode);

	core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_RX0,
		    FIELD_PREP(ACIOPHY_LANE_MODE_RX0, mode_cfg->lane_mode[0]));
	core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_TX0,
		    FIELD_PREP(ACIOPHY_LANE_MODE_TX0, mode_cfg->lane_mode[0]));
	core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_RX1,
		    FIELD_PREP(ACIOPHY_LANE_MODE_RX1, mode_cfg->lane_mode[1]));
	core_mask32(atcphy, atcphy->hw->aciophy_lane_mode, ACIOPHY_LANE_MODE_TX1,
		    FIELD_PREP(ACIOPHY_LANE_MODE_TX1, mode_cfg->lane_mode[1]));
	core_mask32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_PROTOCOL,
		    FIELD_PREP(ACIOPHY_CROSSBAR_PROTOCOL, mode_cfg->crossbar));

	if (mode_cfg->set_swap)
		core_set32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);
	else
		core_clear32(atcphy, ATCPHY_MISC, ATCPHY_MISC_LANE_SWAP);

	core_mask32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_SINGLE_PMA,
		    FIELD_PREP(ACIOPHY_CROSSBAR_DP_SINGLE_PMA, mode_cfg->crossbar_dp_single_pma));
	if (mode_cfg->crossbar_dp_both_pma)
		core_set32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_BOTH_PMA);
	else
		core_clear32(atcphy, atcphy->hw->aciophy_crossbar, ACIOPHY_CROSSBAR_DP_BOTH_PMA);

	/* unclear if we need the remainder for t8122 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122)
		return;

	if (mode_cfg->dp_lane[0]) {
		core_set32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			   LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
		core_clear32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ);
	} else {
		core_clear32(atcphy, LN0_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
	}

	if (mode_cfg->dp_lane[1]) {
		core_set32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			   LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
		core_clear32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_REQ);
	} else {
		core_clear32(atcphy, LN1_AUSPMA_RX_TOP + LN_AUSPMA_RX_TOP_PMAFSM,
			     LN_AUSPMA_RX_TOP_PMAFSM_PCS_OV);
		udelay(10);
	}
}

static void atcphy_enable_dp_aux(struct apple_atcphy *atcphy)
{
	/* FIXME */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122)
		return;

	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N_OV);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_SELECT,
		    FIELD_PREP(DPRX_PCLK_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_ENABLE);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_SELECT,
		    FIELD_PREP(DPTX_PCLK1_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);

	core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_SELECT,
		    FIELD_PREP(DPTX_PCLK2_SELECT, 1));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);

	core_set32(atcphy, ACIOPHY_PLL_COMMON_CTRL,
		   ACIOPHY_PLL_WAIT_FOR_CMN_READY_BEFORE_RESET_EXIT);

	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_SML_IN);
	udelay(10);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_BIG_IN);
	udelay(10);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_PWN_DOWN);
	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_TXTERM_CODEMSB);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_TXTERM_CODE,
	       FIELD_PREP(LPDPTX_TXTERM_CODE, 0x16));

	set32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_LDO_CTRL, 0x1c00);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1, LPDPTX_CFG_PMA_PHYS_ADJ,
	       FIELD_PREP(LPDPTX_CFG_PMA_PHYS_ADJ, 5));
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG1,
	      LPDPTX_CFG_PMA_PHYS_ADJ_OV);

	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_MARGIN,
		LPDPTX_MARGIN_RCAL_RXOFFSET_EN);

	clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_CTRL_PWRDN);
	set32(atcphy->regs.lpdptx + LPDPTX_AUX_SHM_CFG_BLK_AUX_CTRL_REG0,
	      LPDPTX_CFG_PMA_AUX_SEL_LF_DATA);
	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_RXOFFSET,
	       FIELD_PREP(LPDPTX_BLK_AUX_RXOFFSET, 3));

	mask32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_MARGIN, LPDPTX_AUX_MARGIN_RCAL_TXSWING,
	       FIELD_PREP(LPDPTX_AUX_MARGIN_RCAL_TXSWING, 12));

	atcphy->dp_link_rate = -1;
}

static void atcphy_disable_dp_aux(struct apple_atcphy *atcphy)
{
	/* FIXME */
	if (atcphy->hw->gen != ATCPHY_GENERATION_T8122) {
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_PWN_DOWN);
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CFG_BLK_AUX_CTRL, LPDPTX_BLK_AUX_CTRL_PWRDN);
		set32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_AUX_CLAMP_EN);
		clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_SML_IN);
		udelay(10);
		clear32(atcphy->regs.lpdptx + LPDPTX_AUX_CONTROL, LPDPTX_SLEEP_B_BIG_IN);
		udelay(10);
	}
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTXPHY_PMA_LANE_RESET_N);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPRX_PCLK_ENABLE);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);
}

static int atcphy_dp_configure_lane(struct apple_atcphy *atcphy, enum atcphy_lane lane,
				    const struct atcphy_dp_link_rate_configuration *cfg)
{
	void __iomem *tx_shm, *rx_shm, *rx_top;
	unsigned int tx_cal_code;

	lockdep_assert_held(&atcphy->lock);

	switch (lane) {
	case APPLE_ATCPHY_LANE_0:
		tx_shm = atcphy->regs.core + LN0_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN0_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN0_AUSPMA_RX_TOP;
		break;
	case APPLE_ATCPHY_LANE_1:
		tx_shm = atcphy->regs.core + LN1_AUSPMA_TX_SHM;
		rx_shm = atcphy->regs.core + LN1_AUSPMA_RX_SHM;
		rx_top = atcphy->regs.core + LN1_AUSPMA_RX_TOP;
		break;
	default:
		return -EINVAL;
	}

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_SML_OV);
	udelay(10);

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_EN_BIG_OV);
	udelay(10);

	if (cfg->txa_ldoclk_bypass) {
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML);
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML_OV);
		udelay(10);

		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG);
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG_OV);
		udelay(10);
	} else {
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML);
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_SML_OV);
		udelay(10);

		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG);
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_LDOCLK, LN_LDOCLK_BYPASS_BIG_OV);
		udelay(10);
	}

	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_SEL_OV);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_EN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_CLR);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG0, LN_BYTECLK_RESET_SYNC_CLR_OV);

	if (cfg->txa_div2_en)
		set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN);
	else
		clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_EN_OV);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_CLK_EN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_CFG_MAIN_REG1, LN_TXA_DIV2_RESET_OV);

	mask32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_BASE,
	       FIELD_PREP(LN_TXA_CAL_CTRL_BASE, 0xf));
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_BASE_OV);

	tx_cal_code = FIELD_GET(AUS_UNK_A20_TX_CAL_CODE, readl(atcphy->regs.core + AUS_UNK_A20));
	mask32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL,
	       FIELD_PREP(LN_TXA_CAL_CTRL, (1 << tx_cal_code) - 1));
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_CAL_CTRL_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG2, LN_TXA_MARGIN_2R_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_2R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_4R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_POST_4R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_2R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_2R_OV);
	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_4R);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG3, LN_TXA_MARGIN_PRE_4R_OV);

	clear32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ);
	set32(tx_shm + LN_AUSPMA_TX_SHM_TXA_IMP_REG0, LN_TXA_HIZ_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_AFE_CTRL1, LN_RX_DIV20_RESET_N);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_EN_OV);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_TX_CAL_CODE,
	       FIELD_PREP(LN_TX_CAL_CODE, tx_cal_code));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_TX_CAL_CODE_OV);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DLY_CTRL_TAPGEN,
	       FIELD_PREP(LN_TX_CLK_DLY_CTRL_TAPGEN, 3));

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10, LN_DTVREG_ADJUST);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_DTVREG_ADJUST_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_TEST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_TEST_EN_OV);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_TEST_RXLPBKDT_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_TEST_RXLPBKDT_EN_OV);
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_LPBKIN_DATA,
	       FIELD_PREP(LN_VREF_LPBKIN_DATA, 3));
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BIAS_SEL,
	       FIELD_PREP(LN_VREF_BIAS_SEL, 2));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BIAS_SEL_OV);
	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_ADJUST_GRAY,
	       FIELD_PREP(LN_VREF_ADJUST_GRAY, 0x18));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_ADJUST_GRAY_OV);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_EN_OV);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN_OV);
	udelay(10);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_VREF_CTRL22, LN_VREF_BOOST_EN_OV);
	udelay(10);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PRE_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PRE_EN_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PST1_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_TX_PST1_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_PBIAS_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_PBIAS_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_PULLUP_LEAK_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_SAVOS_CTRL16, LN_RXTERM_PULLUP_LEAK_EN_OV);

	set32(rx_top + LN_AUSPMA_RX_TOP_TJ_CFG_RX_TXMODE, LN_RX_TXMODE);

	if (cfg->txa_div2_en)
		set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN);
	else
		clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_CLK_DIV2_RST_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_HRCLK_SEL);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_HRCLK_SEL_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_LSB_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL17, LN_TX_MARGIN_P1_LSB_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_LSB_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_P1_LSB_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_LSB);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_MARGIN_PRE_LSB_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_LSB_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_LSB_CODE_OV);
	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_CODE);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TX_CTRL18, LN_TX_PRE_CODE_OV);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_SML_EN_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL11, LN_DTVREG_BIG_EN_OV);
	udelay(10);

	mask32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL10, LN_DTVREG_ADJUST,
	       FIELD_PREP(LN_DTVREG_ADJUST, 0xa));
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL13, LN_DTVREG_ADJUST_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_TERM_CTRL19, LN_TX_EN_OV);
	udelay(10);

	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_CTLE_CTRL0, LN_TX_CLK_EN_OV);

	clear32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR);
	set32(rx_shm + LN_AUSPMA_RX_SHM_TJ_RXA_DFE_CTRL12, LN_TX_BYTECLK_RESET_SYNC_CLR_OV);

	return 0;
}

static int atcphy_auspll_apb_command(struct apple_atcphy *atcphy, u32 command)
{
	int ret;
	u32 reg;

	reg = readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);
	reg &= ~AUSPLL_APB_CMD_OVERRIDE_CMD;
	reg |= FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, command);
	reg |= AUSPLL_APB_CMD_OVERRIDE_REQ;
	reg |= AUSPLL_APB_CMD_OVERRIDE_UNK28;
	writel(reg, atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);

	ret = readl_poll_timeout(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE, reg,
				 (reg & AUSPLL_APB_CMD_OVERRIDE_ACK), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev, "AUSPLL APB command was not acked\n");

	core_clear32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_REQ);

	return 0;
}

static int atcphy_dp_configure(struct apple_atcphy *atcphy, enum atcphy_dp_link_rate lr)
{
	const struct atcphy_dp_link_rate_configuration *cfg;
	const struct atcphy_mode_configuration *mode_cfg;
	int ret;
	u32 reg;

	guard(mutex)(&atcphy->lock);
	mode_cfg = atcphy_get_mode_config(atcphy, atcphy->mode);
	cfg = &dp_lr_config[lr];

	if (atcphy->dp_link_rate == lr)
		return 0;

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_CMN_SHM_STS_REG0, reg,
				 (reg & ACIOPHY_CMN_SHM_STS_REG0_CMD_READY), 10, 10000);
	if (ret) {
		dev_err(atcphy->dev, "ACIOPHY_CMN_SHM_STS_REG0_CMD_READY not set.\n");
		return ret;
	}

	core_clear32(atcphy, AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);

	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_FREQ_COUNT_TARGET,
		    FIELD_PREP(AUSPLL_FD_FREQ_COUNT_TARGET, cfg->freqinit_count_target));
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_FBDIVN_HALF);
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_REV_DIVN);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KI_MAN, FIELD_PREP(AUSPLL_FD_KI_MAN, 8));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KI_EXP, FIELD_PREP(AUSPLL_FD_KI_EXP, 3));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KP_MAN, FIELD_PREP(AUSPLL_FD_KP_MAN, 8));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KP_EXP, FIELD_PREP(AUSPLL_FD_KP_EXP, 7));
	core_clear32(atcphy, AUSPLL_FREQ_DESC_A, AUSPLL_FD_KPKI_SCALE_HBW);

	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, AUSPLL_FD_FBDIVN_FRAC_DEN,
		    FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_DEN, cfg->fbdivn_frac_den));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, AUSPLL_FD_FBDIVN_FRAC_NUM,
		    FIELD_PREP(AUSPLL_FD_FBDIVN_FRAC_NUM, cfg->fbdivn_frac_num));

	core_clear32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_SDM_SSC_STEP);
	core_clear32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_SDM_SSC_EN);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_PCLK_DIV_SEL,
		    FIELD_PREP(AUSPLL_FD_PCLK_DIV_SEL, cfg->pclk_div_sel));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_LFSDM_DIV,
		    FIELD_PREP(AUSPLL_FD_LFSDM_DIV, 1));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_LFCLK_CTRL,
		    FIELD_PREP(AUSPLL_FD_LFCLK_CTRL, cfg->lfclk_ctrl));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_VCLK_OP_DIVN,
		    FIELD_PREP(AUSPLL_FD_VCLK_OP_DIVN, cfg->vclk_op_divn));
	core_set32(atcphy, AUSPLL_FREQ_DESC_C, AUSPLL_FD_VCLK_PRE_DIVN);

	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 7));

	if (cfg->plla_clkout_vreg_bypass)
		core_set32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
	else
		core_clear32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);

	core_set32(atcphy, AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);

	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_PCLK2_DRVR_EN);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, AUSPLL_CLKOUT_MASTER_REFBUFCLK_DRVR_EN);

	ret = atcphy_auspll_apb_command(atcphy, 0);
	if (ret)
		return ret;

	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, reg,
				 (reg & ACIOPHY_AUSPLL_LOCK), 10, 10000);
	if (ret) {
		dev_err(atcphy->dev, "ACIOPHY_DP_PCLK did not lock.\n");
		return ret;
	}

	ret = atcphy_auspll_apb_command(atcphy, 0x2800);
	if (ret)
		return ret;

	if (mode_cfg->dp_lane[0]) {
		ret = atcphy_dp_configure_lane(atcphy, APPLE_ATCPHY_LANE_0, cfg);
		if (ret)
			return ret;
	}

	if (mode_cfg->dp_lane[1]) {
		ret = atcphy_dp_configure_lane(atcphy, APPLE_ATCPHY_LANE_1, cfg);
		if (ret)
			return ret;
	}

	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_PMA_BYTECLK_RESET);
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DP_MAC_DIV20_CLK_SEL);

	atcphy->dp_link_rate = lr;
	return 0;
}

static void atcphy_usb2_power_off(struct apple_atcphy *atcphy)
{
	/* Disable the PHY, this clears USB2PHY_USBCTL_RUN */
	mask32(atcphy->regs.usb2phy + USB2PHY_USBCTL, USB2PHY_USBCTL_USB_MODE, USB2PHY_USBCTL_ISOLATION);
	udelay(10);

	/* Switch the PHY to low power mode */
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
	udelay(10);

	/* Enable all resets */
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
	udelay(10);
	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	udelay(10);
	set32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
	set32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
}

static int atcphy_power_off(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	atcphy_disable_dp_aux(atcphy);

	/* Enable all reset lines */
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	core_clear32(atcphy, ATCPHY_MISC, ATCPHY_MISC_RESET_N | ATCPHY_MISC_LANE_SWAP);
	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);

	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 !(reg & ATCPHY_POWER_SLEEP_BIG), 10, 1000);
	if (ret) {
		dev_err(atcphy->dev, "Failed to sleep atcphy \"big\"\n");
		return ret;
	}

	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 !(reg & ATCPHY_POWER_SLEEP_SMALL), 10, 1000);
	if (ret) {
		dev_err(atcphy->dev, "Failed to sleep atcphy \"small\"\n");
		return ret;
	}

	return 0;
}

static void atcphy_usb2_power_on(struct apple_atcphy *atcphy)
{
	/* keep2: a restore after the cut with the USB2 PHY kept (suspended, given back) */
	if (atcphy->keep2_skip_usb2_on)
		return;
	if (usb2_host_first && atcphy->usb2_host)
		set32(atcphy->regs.usb2phy + USB2PHY_SIG, USB2PHY_SIG_HOST);
	set32(atcphy->regs.usb2phy + USB2PHY_SIG,
	      USB2PHY_SIG_VBUSDET_FORCE_VAL | USB2PHY_SIG_VBUSDET_FORCE_EN |
		      USB2PHY_SIG_VBUSVLDEXT_FORCE_VAL | USB2PHY_SIG_VBUSVLDEXT_FORCE_EN);
	udelay(10);

	/* Take the PHY out of its low power state */
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_SIDDQ);
	udelay(10);

	/* Release reset */
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_RESET);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_PORT_RESET);
	udelay(10);

	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122) {
		core_set32(atcphy, ATCPHY_EVT_USB2_CTL, ATCPHY_EVT_USB2_CTL_LOAD_CNT |
			ATCPHY_EVT_USB2_CTL_EVT_EN);
		udelay(10);
	}

	set32(atcphy->regs.usb2phy + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	udelay(10);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_APBCLK_GATE_OFF);
	clear32(atcphy->regs.usb2phy + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);

	/* Enable the PHY */
	writel(USB2PHY_USBCTL_RUN, atcphy->regs.usb2phy + USB2PHY_USBCTL);
}

static int atcphy_power_on(struct apple_atcphy *atcphy)
{
	u32 reg;
	int ret;

	atcphy_usb2_power_on(atcphy);

	core_set32(atcphy, ATCPHY_MISC, ATCPHY_MISC_RESET_N);

	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_SMALL);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 reg & ATCPHY_POWER_SLEEP_SMALL, 100, 100000);
	if (ret) {
		dev_err(atcphy->dev, "failed to wakeup atcphy \"small\"\n");
		return ret;
	}

	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_SLEEP_BIG);
	ret = readl_poll_timeout(atcphy->regs.core + ATCPHY_POWER_STAT, reg,
				 reg & ATCPHY_POWER_SLEEP_BIG, 100, 100000);
	if (ret) {
		dev_err(atcphy->dev, "failed to wakeup atcphy \"big\"\n");
		return ret;
	}

	core_clear32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_CLAMP_EN);
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_APB_RESET_N);

	return 0;
}

static void atcphy_configure_post_tunable_t8103(struct apple_atcphy *atcphy, enum atcphy_mode _mode)
{
	core_set32(atcphy, AUSPLL_FSM_CTRL, 0x1fe000);
	core_set32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_UNK28);

	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(10);
	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(10);
	set32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(10);

	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_SMALL_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_SMALL_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_BIG_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_BIG_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_SLEEP_CTRL, ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV,
	       FIELD_PREP(ACIOPHY_SLEEP_CTRL_TX_CLAMP_OV, 3));
	udelay(10);

	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_BIG_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_SMALL_OV, 3));
	udelay(10);
	mask32(atcphy->regs.core + ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV,
	       FIELD_PREP(ACIOPHY_CFG0_RX_CLAMP_OV, 3));
	udelay(10);
}

static void atcphy_configure_post_tunable_t8122(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	if (atcphy_modes[mode].pipehandler_state != ATCPHY_PIPEHANDLER_STATE_USB3)
		return;
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(10);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	udelay(10);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(10);
	core_set32(atcphy, AUS_COMMON_SHIM_BLK_BIAS_REG, AUS_COMMON_SHIM_BLK_BIAS_REG_BGBIAS_OV);
	udelay(10);
}

/*
 * DisplayPort over USB4/Thunderbolt. The host router's DP IN adapter takes its
 * pixel clock from the ATC's AUSPLL; ordinary Type-C DP sets it up with the lanes, a
 * tunnel needs it on its own while the PHY stays in USB4 mode: wake the PHY blocks,
 * enable DPTX PCLK1 with a per-rate selector, program a fixed AUSPLL descriptor and
 * run APB commands 0 then 0x2000. Taken from aurora-silicon/linux (pull/64,
 * atc_tunnel_start_t602x, from Oliver Lukschander's t6020 j416s tunnel clock patch).
 */
struct atc_tunnel_saved_reg {
	u32 reg;
	u32 mask;
};

static const struct atc_tunnel_saved_reg atc_tunnel_regs[] = {
	{ ACIOPHY_CFG0, 0x0003ffff },
	{ ACIOPHY_SLEEP_CTRL, 0x00000fff },
	{ ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, 0x0000207c },
	{ AUSPLL_FREQ_CFG, 0x00000003 },
	{ AUSPLL_FREQ_DESC_A, 0xffffffff },
	{ AUSPLL_FREQ_DESC_B, 0x0fffffff },
	{ AUSPLL_FREQ_DESC_C, 0x007fffff },
	{ AUSPLL_CLKOUT_DIV, 0x001f0000 },
	{ AUSPLL_CLKOUT_DTC_VREG, 0x00000080 },
	{ AUSPLL_BGR, 0x00000001 },
	{ AUSPLL_CLKOUT_MASTER, 0x00000054 },
	{ AUSPLL_APB_CMD_OVERRIDE, 0x1ffffff9 },
};

static int atc_tunnel_command(struct apple_atcphy *atcphy, u32 command)
{
	u32 value;
	int ret;

	core_mask32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_CMD,
		    FIELD_PREP(AUSPLL_APB_CMD_OVERRIDE_CMD, command) |
		    AUSPLL_APB_CMD_OVERRIDE_REQ | AUSPLL_APB_CMD_OVERRIDE_UNK28);
	ret = readl_poll_timeout(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE, value,
				 value & AUSPLL_APB_CMD_OVERRIDE_ACK, 10, 10000);
	core_clear32(atcphy, AUSPLL_APB_CMD_OVERRIDE, AUSPLL_APB_CMD_OVERRIDE_REQ);
	return ret;
}

static void atc_tunnel_restore(struct apple_atcphy *atcphy)
{
	u32 value;
	int i, ret;

	lockdep_assert_held(&atcphy->lock);
	atcphy->tunnel_users = 0;
	atcphy->tunnel_slept = 0;
	atcphy->tunnel_dpin_rate[0] = 0;
	atcphy->tunnel_dpin_rate[1] = 0;
	if (!atcphy->tunnel_saved)
		return;
	/* output drivers off, then power the PLL down (command 3) so the lock drops */
	core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
		     DPTX_PCLK1_ENABLE | DPTX_PCLK2_ENABLE);
	core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(2) | BIT(4) | BIT(6));
	ret = atc_tunnel_command(atcphy, 3);
	if (ret)
		dev_warn(atcphy->dev, "DP tunnel clock: AUSPLL power-down not acked\n");
	for (i = ARRAY_SIZE(atc_tunnel_regs) - 1; i >= 0; i--)
		core_mask32(atcphy, atc_tunnel_regs[i].reg, atc_tunnel_regs[i].mask,
			    atcphy->tunnel_saved_regs[i] & atc_tunnel_regs[i].mask);
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, value,
				 !(value & ACIOPHY_AUSPLL_LOCK), 10, 10000);
	if (ret)
		dev_warn(atcphy->dev, "DP tunnel clock: AUSPLL lock still set (%#x)\n", value);
	atcphy->tunnel_saved = false;
	atcphy->tunnel_attempted = false;
}

static int atc_tunnel_rate_selector(u8 rate)
{
	switch (rate) {
	case 0x06:
		return 4;
	case 0x0a:
		return 3;
	case 0x14:
		return 1;
	case 0x1e:
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * Bring the tunnel PLL up with its fixed descriptor. The rate is not part of
 * it: each DP IN adapter selects its own on PCLK1 or PCLK2.
 */
static int atc_tunnel_start(struct apple_atcphy *atcphy)
{
	u32 value, gates, outputs, command, status;
	unsigned int i;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (atcphy->tunnel_saved)
		return 0;
	if (atcphy->tunnel_attempted)
		return -EALREADY;

	gates = readl(atcphy->regs.core + ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0);
	outputs = readl(atcphy->regs.core + AUSPLL_CLKOUT_MASTER);
	command = readl(atcphy->regs.core + AUSPLL_APB_CMD_OVERRIDE);
	status = readl(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT);
	dev_dbg(atcphy->dev,
		"DP tunnel clock preflight: +7000=%08x +2200=%08x +2000=%08x +7044=%08x\n",
		gates, outputs, command, status);
	/* refuse a PLL somebody else runs; 0xe001 is TX_DP_CTRL0 before the first request */
	if (outputs & 0x54 || command & AUSPLL_APB_CMD_OVERRIDE_REQ ||
	    status & ACIOPHY_AUSPLL_LOCK)
		return -EBUSY;
	if ((gates & (DPTX_PCLK1_ENABLE | DPTX_PCLK2_ENABLE | DPRX_PCLK_ENABLE)) &&
	    gates != 0x0000e001)
		return -EBUSY;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_CMN_SHM_STS_REG0, value,
				 value & ACIOPHY_CMN_SHM_STS_REG0_CMD_READY, 10, 10000);
	if (ret)
		return ret;
	atcphy->tunnel_attempted = true;
	for (i = 0; i < ARRAY_SIZE(atc_tunnel_regs); i++)
		atcphy->tunnel_saved_regs[i] = readl(atcphy->regs.core + atc_tunnel_regs[i].reg);
	atcphy->tunnel_saved = true;

	/* wake the common clock blocks without touching the lane mux */
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_SMALL_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_BIG_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_COMMON_CLAMP_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, 0x30);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, 0xc0);
	udelay(2);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, 0x03);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, 0x0c);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_SLEEP_CTRL, 0x300);
	core_set32(atcphy, ACIOPHY_SLEEP_CTRL, 0xc00);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, 0xc00);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_BIG_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_CFG0, 0xc0);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_SMALL_OV);
	udelay(2);
	core_clear32(atcphy, ACIOPHY_CFG0, 0xc000);
	core_set32(atcphy, ACIOPHY_CFG0, ACIOPHY_CFG0_RX_CLAMP_OV);
	udelay(2);
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, BIT(2));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, BIT(3));

	/* the fixed tunnel clock descriptor */
	core_clear32(atcphy, AUSPLL_FREQ_CFG, AUSPLL_FREQ_REFCLK);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_A, 0xffffffff,
		    0x21c | (8 << 14) | (3 << 18) | (8 << 22) | (7 << 26));
	core_mask32(atcphy, AUSPLL_FREQ_DESC_B, 0x0fffffff, 0);
	core_mask32(atcphy, AUSPLL_FREQ_DESC_C, 0x007fffff,
		    (5 << 9) | (1 << 14) | (5 << 16) | (2 << 20) | BIT(22));
	core_mask32(atcphy, AUSPLL_CLKOUT_DIV, AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI,
		    FIELD_PREP(AUSPLL_CLKOUT_PLLA_REFBUFCLK_DI, 1));
	core_set32(atcphy, AUSPLL_CLKOUT_DTC_VREG, AUSPLL_DTC_VREG_BYPASS);
	core_set32(atcphy, AUSPLL_BGR, AUSPLL_BGR_CTRL_AVAIL);
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(2));
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(4));
	core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(6));
	ret = atc_tunnel_command(atcphy, 0);
	if (ret)
		goto restore;
	ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT, value,
				 value & ACIOPHY_AUSPLL_LOCK, 10, 10000);
	if (ret)
		goto restore;
	ret = atc_tunnel_command(atcphy, 0x2000);
	if (ret)
		goto restore;
	return 0;
restore:
	dev_warn(atcphy->dev, "DP tunnel clock failed to lock: %d\n", ret);
	atc_tunnel_restore(atcphy);
	return ret;
}

/* Stop one DP IN adapter's pixel clock; atcphy->lock held. */
static void atc_tunnel_stop(struct apple_atcphy *atcphy, unsigned int dpin)
{
	if (atcphy->tunnel_users & BIT(dpin)) {
		/* dpin1 needs PCLK1 gated on too, see atc_tunnel_set() */
		if (dpin == 1)
			core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				     DPTX_PCLK2_ENABLE);
		if (!(atcphy->tunnel_users & ~BIT(dpin)))
			core_clear32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0,
				     DPTX_PCLK1_ENABLE);
	}
	atcphy->tunnel_users &= ~BIT(dpin);
	atcphy->tunnel_dpin_rate[dpin] = 0;
	/*
	 * Gate the PLL outputs but keep the descriptor across DPMS: the PLL stays
	 * locked with its outputs gated. A PHY mode change powers it down.
	 */
	if (!atcphy->tunnel_users && atcphy->tunnel_saved)
		core_clear32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(2) | BIT(4) | BIT(6));
}

/* Run one DP IN adapter's pixel clock at @rate; atcphy->lock held. */
static int atc_tunnel_set(struct apple_atcphy *atcphy, unsigned int dpin, u8 rate)
{
	int selector, ret = 0;
	u32 value;

	selector = atc_tunnel_rate_selector(rate);
	if (selector < 0)
		return selector;
	/* the first SetLinkRate after system sleep: cycle it as DPMS off/on does */
	if (atcphy->tunnel_slept & BIT(dpin)) {
		atcphy->tunnel_slept &= ~BIT(dpin);
		atc_tunnel_stop(atcphy, dpin);
	}
	if (atcphy->tunnel_dpin_rate[dpin] == rate)
		return 0;
	if (!atcphy->tunnel_users) {
		if (!atcphy->tunnel_saved) {
			ret = atc_tunnel_start(atcphy);
		} else {
			/* still locked from before DPMS: just ungate its outputs */
			core_set32(atcphy, AUSPLL_CLKOUT_MASTER, BIT(2) | BIT(4) | BIT(6));
			ret = readl_poll_timeout(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT,
						 value, value & ACIOPHY_AUSPLL_LOCK, 10, 10000);
			if (ret)
				core_clear32(atcphy, AUSPLL_CLKOUT_MASTER,
					     BIT(2) | BIT(4) | BIT(6));
		}
		if (ret)
			return ret;
	}
	/*
	 * dpin0 runs on PCLK1. dpin1 runs on PCLK2 but also needs PCLK1 gated on
	 * (found on J414s by aurora-silicon/linux #46); PCLK1 takes dpin1's rate
	 * while dpin0 is idle.
	 */
	if (dpin == 0 || !(atcphy->tunnel_users & BIT(0)))
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_SELECT,
			    FIELD_PREP(DPTX_PCLK1_SELECT, selector));
	core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK1_ENABLE);
	if (dpin == 1) {
		core_mask32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_SELECT,
			    FIELD_PREP(DPTX_PCLK2_SELECT, selector));
		core_set32(atcphy, ACIOPHY_LANE_DP_CFG_BLK_TX_DP_CTRL0, DPTX_PCLK2_ENABLE);
	}
	atcphy->tunnel_dpin_rate[dpin] = rate;
	atcphy->tunnel_users |= BIT(dpin);
	dev_dbg(atcphy->dev, "DP tunnel clock dpin%u rate %#x running (+7044=%08x)\n",
		dpin, rate, readl(atcphy->regs.core + ACIOPHY_DP_PCLK_STAT));
	return 0;
}

/**
 * apple_atc_dp_tunnel_rate() - Run the pixel clock of a DP tunnel from this port
 * @phy: the port's ATC PHY
 * @dpin: the host router DP IN adapter of this port the tunnel uses (0 or 1)
 * @rate: DP link rate code (DP_LINK_BW_*) or 0 to stop the clock
 */
int apple_atc_dp_tunnel_rate(struct phy *phy, unsigned int dpin, u8 rate)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (dpin > 1)
		return -EINVAL;
	guard(mutex)(&atcphy->lock);
	if (!rate) {
		atc_tunnel_stop(atcphy, dpin);
		return 0;
	}
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB4 && atcphy->mode != APPLE_ATCPHY_MODE_TBT)
		return -EBUSY;
	return atc_tunnel_set(atcphy, dpin, rate);
}
EXPORT_SYMBOL_GPL(apple_atc_dp_tunnel_rate);
/*
 * Bench (usbdump): the USB2 PHY, PIPE handler, PHY power and usb-drd reg 5 words, logged at a mode set and around the
 * cut-restore, to diff a port whose device doesn't enumerate after a wake against the state after boot.
 */
static bool usb_regdump = true;
module_param(usb_regdump, bool, 0644);
MODULE_PARM_DESC(usb_regdump, "bench: log the USB2 PHY / PIPE / power / drd5 words at a mode set and around a wake");

static void atcphy_regdump(struct apple_atcphy *atcphy, const char *when)
{
	void __iomem *u = atcphy->regs.usb2phy, *ph = atcphy->regs.pipehandler;
	u32 d0 = 0, d10 = 0, d14 = 0;

	if (!usb_regdump || !u || !ph)
		return;
	if (atcphy->res.pipehandler) {
		void __iomem *drd5 = ioremap_np(atcphy->res.pipehandler->start - 0x4000, 0x20);

		if (drd5) {
			d0 = readl(drd5);
			d10 = readl(drd5 + 0x10);
			d14 = readl(drd5 + 0x14);
			iounmap(drd5);
		}
	}
	dev_info(atcphy->dev,
		 "usbdump %s: mode %d u2 usbctl %#x ctl %#x sig %#x misctune %#x | ph ovr %#x ovrv %#x mux %#x lock %#x/%#x aon %#x nonsel %#x | pwr ctrl %#x stat %#x misc %#x | drd5 %#x %#x %#x\n",
		 when, atcphy->mode, readl(u + USB2PHY_USBCTL), readl(u + USB2PHY_CTL), readl(u + USB2PHY_SIG),
		 readl(u + USB2PHY_MISCTUNE), readl(ph + PIPEHANDLER_OVERRIDE), readl(ph + PIPEHANDLER_OVERRIDE_VALUES),
		 readl(ph + PIPEHANDLER_MUX_CTRL), readl(ph + PIPEHANDLER_LOCK_REQ), readl(ph + PIPEHANDLER_LOCK_ACK),
		 readl(ph + PIPEHANDLER_AON_GEN), readl(ph + PIPEHANDLER_NONSELECTED_OVERRIDE),
		 readl(atcphy->regs.core + ATCPHY_POWER_CTRL), readl(atcphy->regs.core + ATCPHY_POWER_STAT),
		 readl(atcphy->regs.core + ATCPHY_MISC), d0, d10, d14);
}

/* Bench: the first 16 words of the USB2 PHY and of the PIPE handler, to diff a dead USB2 line against a live one */
static void atcphy_regdump_wide(struct apple_atcphy *atcphy)
{
	void __iomem *u = atcphy->regs.usb2phy, *ph = atcphy->regs.pipehandler;
	u32 w[16];
	int i;

	if (!u || !ph)
		return;
	for (i = 0; i < 16; i++)
		w[i] = readl(u + 4 * i);
	dev_info(atcphy->dev, "usbdump wide u2: %*ph\n", (int)sizeof(w), w);
	for (i = 0; i < 16; i++)
		w[i] = readl(ph + 4 * i);
	dev_info(atcphy->dev, "usbdump wide ph: %*ph\n", (int)sizeof(w), w);
}

static int atcphy_crumb_index(struct device *dev);

/* Bench: write anything to usbdump_now to log every probed port's words now (atc0..3) */
static struct apple_atcphy *atcphy_dump_ports[4];

static int atcphy_usbdump_now_set(const char *val, const struct kernel_param *kp)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(atcphy_dump_ports); i++) {
		struct apple_atcphy *atcphy = READ_ONCE(atcphy_dump_ports[i]);

		if (!atcphy)
			continue;
		guard(mutex)(&atcphy->lock);
		if (atcphy->mode != APPLE_ATCPHY_MODE_OFF) {
			atcphy_regdump(atcphy, "now");
			atcphy_regdump_wide(atcphy);
		}
	}
	return 0;
}

static const struct kernel_param_ops atcphy_usbdump_now_ops = {
	.set = atcphy_usbdump_now_set,
};
module_param_cb(usbdump_now, &atcphy_usbdump_now_ops, NULL, 0200);

static void atcphy_dump_port_remove(void *data)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(atcphy_dump_ports); i++)
		if (atcphy_dump_ports[i] == data)
			WRITE_ONCE(atcphy_dump_ports[i], NULL);
}
MODULE_PARM_DESC(usbdump_now, "bench: write to log the usbdump words of every powered port now");

static int __atcphy_configure(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	int ret = 0;
	u32 reg;

	lockdep_assert_held(&atcphy->lock);
	/* a mode change may power the PHY down: drop a tunnel clock first */
	atc_tunnel_restore(atcphy);

	if (mode == APPLE_ATCPHY_MODE_OFF) {
		ret = atcphy_power_off(atcphy);
		atcphy->mode = mode;
		return ret;
	}

	ret = atcphy_power_on(atcphy);
	if (ret)
		return ret;

	atcphy_apply_tunables(atcphy, mode);
	atcphy->hw->configure_post_tunable(atcphy, mode);

	/* Setup AUX channel if DP altmode is requested */
	if (atcphy_modes[mode].enable_dp_aux)
		atcphy_enable_dp_aux(atcphy);

	/* Enable clocks and configure lanes */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8103) {
		core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_PCLK_EN);
		core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_REFCLK_EN);
	}
	atcphy_configure_lanes(atcphy, mode);

	/* Take the USB3 PHY out of reset */
	core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
	/*
	 * NOTE: Not what macos does, it takes the phy out of reset right before writing to ACIOPHY_CFG0_COMMON_SMALL
	 * does lane configuration with phy out of reset, and the poll is right after AUS_COMMON_SHIM_BLK_BIAS_REG
	 * write. Does not seem to matter, but if something does not work, consider re-ordering things to macos order.
	 */
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122 &&
	    atcphy_modes[mode].pipehandler_state == ATCPHY_PIPEHANDLER_STATE_USB3) {
		ret = readl_poll_timeout(atcphy->regs.core + AUS_COMMON_DIG_RCAL1, reg,
					 (reg & AUS_COMMON_DIG_RCAL1_ALL_CODES_DONE), 10, 100000);
		if (ret) {
			dev_err(atcphy->dev, "Failed to wait for RCAL1 done\n");
			return ret;
		}
	}

	atcphy->mode = mode;

	return 0;
}

static int atcphy_configure(struct apple_atcphy *atcphy, enum atcphy_mode mode)
{
	int ret = __atcphy_configure(atcphy, mode);

	if (!ret && mode != APPLE_ATCPHY_MODE_OFF)
		atcphy_regdump(atcphy, "mode set");
	return ret;
}

/*
 * Bench (usb2_sig_trace): the USB2 PHY's SIG word (0xc1700f working, 0x41700f with the Dell's hub
 * lost after a wake, 12-04) as each set_mode call from dwc3's core re-init enters and leaves:
 * USB2 set_mode's "before" follows the reset deassert and dwc3_core_init(), USB3 set_mode's
 * follows PRTCAP host and SUSPHY. Read-only.
 */
static bool usb2_sig_trace = true;
module_param(usb2_sig_trace, bool, 0644);
MODULE_PARM_DESC(usb2_sig_trace, "bench: log the USB2 PHY SIG word around each USB2/USB3 set_mode call");

static void atcphy_sig_trace(struct apple_atcphy *atcphy, const char *when, int mode, int submode)
{
	if (usb2_sig_trace && atcphy->regs.usb2phy)
		dev_info(atcphy->dev, "sigtrace %s mode %d sub %#x: sig %#x\n", when, mode, submode,
			 readl(atcphy->regs.usb2phy + USB2PHY_SIG));
}

/*
 * Bench (usb2_repower_wake): candidate fixes for the Dell's USB2 line lost after a wake (12-04), one per
 * sigtrace reading. The restore at resume_early powers the USB2 PHY before dwc3 re-inits its core; if a
 * later step drops the line (SIG 0x41700f), power the USB2 PHY off and on again after that step, once per
 * wake, before xHCI starts: 1 = at the USB2 host set_mode (after the reset deassert and dwc3_core_init),
 * 2 = at the USB3 set_mode (after PRTCAP host and SUSPHY). 0 = off. Not checked against macOS (its wake
 * writes no SIG and runs no USB2 power-off).
 */
static int usb2_repower_wake;
module_param(usb2_repower_wake, int, 0644);
MODULE_PARM_DESC(usb2_repower_wake, "bench: after a power cut, re-power the USB2 PHY once at 1 = the USB2 host set_mode, 2 = the USB3 set_mode; 0 = off");

static void atcphy_usb2_power_off(struct apple_atcphy *atcphy);
static void atcphy_usb2_power_on(struct apple_atcphy *atcphy);

static void atcphy_usb2_repower_wake(struct apple_atcphy *atcphy, int at)
{
	u32 before;

	if (usb2_repower_wake != at || !atcphy->usb2_after_cut || !atcphy->usb2_host)
		return;
	atcphy->usb2_after_cut = false;
	if (atcphy->keep2_skip_usb2_on) {
		dev_info(atcphy->dev, "usb2 repower at %d: skipped, keep2 holds the USB2 PHY\n", at);
		return;
	}
	before = readl(atcphy->regs.usb2phy + USB2PHY_SIG);
	atcphy_usb2_power_off(atcphy);
	udelay(100);
	atcphy_usb2_power_on(atcphy);
	dev_info(atcphy->dev, "usb2 repower at %d: sig %#x -> %#x\n", at, before,
		 readl(atcphy->regs.usb2phy + USB2PHY_SIG));
}

static int __atcphy_usb2_set_mode(struct apple_atcphy *atcphy, enum phy_mode mode, int submode);

static int atcphy_usb2_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&atcphy->lock);
	atcphy_sig_trace(atcphy, "u2 set_mode before", mode, submode);
	ret = __atcphy_usb2_set_mode(atcphy, mode, submode);
	if (!ret && mode == PHY_MODE_USB_HOST && !submode)
		atcphy_usb2_repower_wake(atcphy, 1);
	atcphy_sig_trace(atcphy, "u2 set_mode after", mode, submode);
	return ret;
}

static int __atcphy_usb2_set_mode(struct apple_atcphy *atcphy, enum phy_mode mode, int submode)
{

	switch (mode) {
	case PHY_MODE_USB_HOST:
		if (submode == (ATC_USB2_KEEP2 | ATC_KEEP2_ASK))
			return s2r_assume_cut && atcphy->hw->restore_after_pd_off && atcphy->res.pipehandler &&
			       atcphy_keep2_port(atcphy) && atcphy_keep2_mode(atcphy) ? 0 : -EOPNOTSUPP;
		if ((submode & ~(ATC_KEEP2_A | ATC_KEEP2_B | ATC_KEEP2_C)) == ATC_USB2_KEEP2) {
			/* bench keep2: dwc3-apple's arms for this sleep (see atcphy_keep2_enter) */
			if (!s2r_assume_cut || !atcphy->hw->restore_after_pd_off || !atcphy->res.pipehandler ||
			    !atcphy_keep2_port(atcphy) || !atcphy_keep2_mode(atcphy)) {
				atcphy->keep2_req = 0;
				return -EOPNOTSUPP;
			}
			/* arm C rides on dwc3-apple's arm B (keep2=2), switched here: modules-only on NixOS */
			if (keep2_c && (submode & ATC_KEEP2_B))
				submode |= ATC_KEEP2_C;
			if ((submode & ATC_KEEP2_B) && !atcphy->pwrctl) {
				atcphy->pwrctl = ioremap_np(atcphy->res.pipehandler->start -
							    ATC_PWRCTL_FROM_PIPEHANDLER, 0x20);
				if (!atcphy->pwrctl)
					return -ENOMEM;
			}
			atcphy->keep2_req = submode & (ATC_KEEP2_A | ATC_KEEP2_B | ATC_KEEP2_C);
			return 0;
		}
		atcphy->usb2_host = true;
		set32(atcphy->regs.usb2phy + USB2PHY_SIG, USB2PHY_SIG_HOST);
		break;
	case PHY_MODE_USB_DEVICE:
		atcphy->keep2_req = 0;
		atcphy->usb2_host = false;
		clear32(atcphy->regs.usb2phy + USB2PHY_SIG, USB2PHY_SIG_HOST);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct phy_ops apple_atc_usb2_phy_ops = {
	.owner = THIS_MODULE,
	.set_mode = atcphy_usb2_set_mode,
};

static int atcphy_usb3_power_off(struct phy *phy)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&atcphy->lock);

	ret = atcphy_configure_pipehandler_dummy(atcphy);
	if (ret)
		dev_warn(atcphy->dev, "Failed to switch pipe to dummy: %d", ret);

	atcphy->pipehandler_up = false;

	/*
	 * dwc3 can tear its host down while a DisplayPort alt mode link is up,
	 * e.g. when a monitor's built-in hub re-enumerates after a hot-plug.
	 * Powering the PHY off then cuts the DP lanes under DCP, which reports a
	 * DPTX FIFO error and drops the display. The Type-C mux turns the PHY off
	 * when the alt mode actually ends, so leave a DP mode alone here.
	 */
	if (atcphy_modes[atcphy->mode].enable_dp_aux)
		return 0;

	/*
	 * dwc3-apple's sleep_stop powers USB3 off for a suspend to RAM: the PIPE is
	 * parked, the mode the Type-C mux selected stays, and resume_early restores it
	 * after the cut (or it was kept), so dwc3's restart finds USB3 or USB4 again,
	 * and a USB4 link and its tunnels aren't taken down for the sleep (rv-crossbar).
	 */
	if (atcphy->sleep_keep_mode) {
		atcphy->sleep_kept_off = atcphy->mode != APPLE_ATCPHY_MODE_OFF;
		return 0;
	}

	if (atcphy->mode != APPLE_ATCPHY_MODE_OFF)
		atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);

	return 0;
}

static int atcphy_usb3_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	guard(mutex)(&atcphy->lock);
	atcphy_sig_trace(atcphy, "u3 set_mode before", mode, submode);
	if (mode == PHY_MODE_USB_HOST)
		atcphy_usb2_repower_wake(atcphy, 2);

	/*
	 * We may get multiple calls to set_mode (for host mode e.g. at least one from the dwc3 glue
	 * driver and then another one from the generic xhci code) but must only configure the
	 * PIPE handler once.
	 */
	if (atcphy->pipehandler_up)
		return 0;

	switch (mode) {
	case PHY_MODE_USB_HOST:
		return atcphy_configure_pipehandler(atcphy, true);
	case PHY_MODE_USB_DEVICE:
		return atcphy_configure_pipehandler(atcphy, false);
	default:
		return -EINVAL;
	}
}

static const struct phy_ops apple_atc_usb3_phy_ops = {
	.owner = THIS_MODULE,
	.power_off = atcphy_usb3_power_off,
	.set_mode = atcphy_usb3_set_mode,
};

static int atcphy_dpphy_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	/* Nothing to do here since the setup already happened in mux_set */
	if (mode == PHY_MODE_DP && submode == 0)
		return 0;
	return -EINVAL;
}

static int atcphy_dpphy_validate(struct phy *phy, enum phy_mode mode, int submode,
				 union phy_configure_opts *opts_)
{
	struct phy_configure_opts_dp *opts = &opts_->dp;
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);

	if (mode != PHY_MODE_DP)
		return -EINVAL;
	if (submode != 0)
		return -EINVAL;

	switch (atcphy->mode) {
	case APPLE_ATCPHY_MODE_USB3_DP:
		opts->lanes = 2;
		break;
	case APPLE_ATCPHY_MODE_DP:
		opts->lanes = 4;
		break;
	default:
		opts->lanes = 0;
	}

	return 0;
}

static int atcphy_dpphy_configure(struct phy *phy, union phy_configure_opts *opts_)
{
	struct phy_configure_opts_dp *opts = &opts_->dp;
	struct apple_atcphy *atcphy = phy_get_drvdata(phy);
	enum atcphy_dp_link_rate link_rate;

	if (opts->set_voltages)
		return -EINVAL;
	if (opts->set_lanes)
		return -EINVAL;

	if (opts->set_rate) {
		switch (opts->link_rate) {
		case 1620:
			link_rate = ATCPHY_DP_LINK_RATE_RBR;
			break;
		case 2700:
			link_rate = ATCPHY_DP_LINK_RATE_HBR;
			break;
		case 5400:
			link_rate = ATCPHY_DP_LINK_RATE_HBR2;
			break;
		case 8100:
			link_rate = ATCPHY_DP_LINK_RATE_HBR3;
			break;
		case 0:
			return 0;
		default:
			dev_err(atcphy->dev, "Unsupported link rate: %d\n", opts->link_rate);
			return -EINVAL;
		}

		return atcphy_dp_configure(atcphy, link_rate);
	}

	return 0;
}

static const struct phy_ops apple_atc_dp_phy_ops = {
	.owner = THIS_MODULE,
	.configure = atcphy_dpphy_configure,
	.validate = atcphy_dpphy_validate,
	.set_mode = atcphy_dpphy_set_mode,
};

static struct phy *atcphy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	switch (args->args[0]) {
	case PHY_TYPE_USB2:
		return atcphy->phys.usb2;
	case PHY_TYPE_USB3:
		return atcphy->phys.usb3;
	case PHY_TYPE_DP:
		return atcphy->phys.dp;
	}
	return ERR_PTR(-ENODEV);
}

static int atcphy_probe_phy(struct apple_atcphy *atcphy)
{
	struct {
		struct phy **phy;
		const struct phy_ops *ops;
	} phys[] = {
		{ &atcphy->phys.usb2, &apple_atc_usb2_phy_ops },
		{ &atcphy->phys.usb3, &apple_atc_usb3_phy_ops },
		{ &atcphy->phys.dp, &apple_atc_dp_phy_ops },
	};

	for (int i = 0; i < ARRAY_SIZE(phys); i++) {
		*phys[i].phy = devm_phy_create(atcphy->dev, NULL, phys[i].ops);
		if (IS_ERR(*phys[i].phy))
			return PTR_ERR(*phys[i].phy);
		phy_set_drvdata(*phys[i].phy, atcphy);
	}

	atcphy->phy_provider = devm_of_phy_provider_register(atcphy->dev, atcphy_xlate);
	if (IS_ERR(atcphy->phy_provider))
		return PTR_ERR(atcphy->phy_provider);
	return 0;
}

static void _atcphy_dwc3_reset_assert(struct apple_atcphy *atcphy)
{
	lockdep_assert_held(&atcphy->lock);

	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
	      PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
}

static int atcphy_dwc3_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);
	int ret;

	guard(mutex)(&atcphy->lock);

	_atcphy_dwc3_reset_assert(atcphy);
	atcphy->keep2_req = 0;
	atcphy->keep2_faulted = false;

	if (atcphy->pipehandler_up) {
		ret = atcphy_configure_pipehandler_dummy(atcphy);
		if (ret)
			dev_warn(atcphy->dev, "Failed to switch PIPE to dummy: %d\n", ret);
		else
			atcphy->pipehandler_up = false;
	}

	atcphy_usb2_power_off(atcphy);

	return 0;
}

static int atcphy_dwc3_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);

	guard(mutex)(&atcphy->lock);

	clear32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN,
		PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	set32(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);

	return 0;
}

/* dwc3-apple's sleep_keep_hcd: a core this PHY's restore (or a power cut) put in reset */
static int atcphy_dwc3_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct apple_atcphy *atcphy = container_of(rcdev, struct apple_atcphy, rcdev);

	guard(mutex)(&atcphy->lock);

	/* keep2: no D0_ON after D3, still SLEEP: the core may be unpowered, keep dwc3 away */
	if (atcphy->keep2_faulted)
		return -EIO;
	return !(readl(atcphy->regs.pipehandler + PIPEHANDLER_AON_GEN) &
		 PIPEHANDLER_AON_GEN_DWC3_RESET_N);
}

static const struct reset_control_ops atcphy_dwc3_reset_ops = {
	.assert = atcphy_dwc3_reset_assert,
	.deassert = atcphy_dwc3_reset_deassert,
	.status = atcphy_dwc3_reset_status,
};

static int atcphy_reset_xlate(struct reset_controller_dev *rcdev,
			      const struct of_phandle_args *reset_spec)
{
	return 0;
}

static int atcphy_probe_rcdev(struct apple_atcphy *atcphy)
{
	atcphy->rcdev.owner = THIS_MODULE;
	atcphy->rcdev.nr_resets = 1;
	atcphy->rcdev.ops = &atcphy_dwc3_reset_ops;
	atcphy->rcdev.of_node = atcphy->dev->of_node;
	atcphy->rcdev.of_reset_n_cells = 0;
	atcphy->rcdev.of_xlate = atcphy_reset_xlate;

	return devm_reset_controller_register(atcphy->dev, &atcphy->rcdev);
}

static int atcphy_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	struct apple_atcphy *atcphy = typec_switch_get_drvdata(sw);

	guard(mutex)(&atcphy->lock);

	switch (orientation) {
	case TYPEC_ORIENTATION_NONE:
		break;
	case TYPEC_ORIENTATION_NORMAL:
		atcphy->swap_lanes = false;
		break;
	case TYPEC_ORIENTATION_REVERSE:
		atcphy->swap_lanes = true;
		break;
	}

	return 0;
}

static void atcphy_typec_switch_unregister(void *data)
{
	typec_switch_unregister(data);
}

static int atcphy_probe_switch(struct apple_atcphy *atcphy)
{
	struct typec_switch_dev *sw;
	struct typec_switch_desc sw_desc = {
		.drvdata = atcphy,
		.fwnode = atcphy->dev->fwnode,
		.set = atcphy_sw_set,
	};

	sw = typec_switch_register(atcphy->dev, &sw_desc);
	if (IS_ERR(sw))
		return PTR_ERR(sw);

	return devm_add_action_or_reset(atcphy->dev, atcphy_typec_switch_unregister, sw);
}

static int atcphy_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct apple_atcphy *atcphy = typec_mux_get_drvdata(mux);
	enum atcphy_mode target_mode;

	guard(mutex)(&atcphy->lock);

	if (state->mode == TYPEC_STATE_SAFE) {
		target_mode = APPLE_ATCPHY_MODE_OFF;
	} else if (state->mode == TYPEC_STATE_USB) {
		target_mode = APPLE_ATCPHY_MODE_USB3;
	} else if (!state->alt && state->mode == TYPEC_MODE_USB4) {
		struct enter_usb_data *data = state->data;
		u32 eudo_usb_mode = FIELD_GET(EUDO_USB_MODE_MASK, data->eudo);

		switch (eudo_usb_mode) {
		case EUDO_USB_MODE_USB2:
			target_mode = APPLE_ATCPHY_MODE_USB2;
			break;
		case EUDO_USB_MODE_USB3:
			target_mode = APPLE_ATCPHY_MODE_USB3;
			break;
		case EUDO_USB_MODE_USB4:
			target_mode = APPLE_ATCPHY_MODE_USB4;
			break;
		default:
			dev_warn(atcphy->dev, "Unsupported EUDO USB mode: 0x%x.\n", eudo_usb_mode);
			target_mode = APPLE_ATCPHY_MODE_OFF;
		}
	} else if (state->alt && state->alt->svid == USB_TYPEC_TBT_SID) {
		target_mode = APPLE_ATCPHY_MODE_TBT;
	} else if (state->alt && state->alt->svid == USB_TYPEC_DP_SID) {
		switch (state->mode) {
		case TYPEC_DP_STATE_C:
		case TYPEC_DP_STATE_E:
			target_mode = APPLE_ATCPHY_MODE_DP;
			break;
		case TYPEC_DP_STATE_D:
			target_mode = APPLE_ATCPHY_MODE_USB3_DP;
			break;
		default:
			dev_err(atcphy->dev,
				"Unsupported DP pin assignment: 0x%lx, your connected device will not work.\n",
				state->mode);
			target_mode = APPLE_ATCPHY_MODE_OFF;
		}
	} else if (state->alt) {
		dev_err(atcphy->dev,
			"Unknown alternate mode SVID: 0x%x, your connected device will not work.\n",
			state->alt->svid);
		target_mode = APPLE_ATCPHY_MODE_OFF;
	} else {
		dev_err(atcphy->dev, "Unknown mode: 0x%lx, your connected device will not work.\n",
			state->mode);
		target_mode = APPLE_ATCPHY_MODE_OFF;
	}

	if (atcphy->mode == target_mode)
		return 0;

	/*
	 * If the pipehandler is still/already up here there's a bug somewhere so make sure to
	 * complain loudly. We can still try to switch modes and hope for the best though,
	 * in the worst case the hardware will fall back to USB2-only.
	 */
	WARN_ON_ONCE(atcphy->pipehandler_up);
	return atcphy_configure(atcphy, target_mode);
}

static void atcphy_typec_mux_unregister(void *data)
{
	typec_mux_unregister(data);
}

static int atcphy_probe_mux(struct apple_atcphy *atcphy)
{
	struct typec_mux_dev *mux;
	struct typec_mux_desc mux_desc = {
		.drvdata = atcphy,
		.fwnode = atcphy->dev->fwnode,
		.set = atcphy_mux_set,
	};

	mux = typec_mux_register(atcphy->dev, &mux_desc);
	if (IS_ERR(mux))
		return PTR_ERR(mux);

	return devm_add_action_or_reset(atcphy->dev, atcphy_typec_mux_unregister, mux);
}

static int atcphy_load_tunables(struct apple_atcphy *atcphy)
{
	size_t tunable_count;
	struct {
		const char *dt_name;
		struct apple_tunable **tunable;
		struct resource *res;
	} tunables[] = {
		{ "apple,tunable-axi2af", &atcphy->tunables.axi2af, atcphy->res.axi2af },
		{ "apple,tunable-common-a", &atcphy->tunables.common[0], atcphy->res.core },
		{ "apple,tunable-common-b", &atcphy->tunables.common[1], atcphy->res.core },
		{ "apple,tunable-lane0-usb", &atcphy->tunables.lane_usb3[0], atcphy->res.core },
		{ "apple,tunable-lane1-usb", &atcphy->tunables.lane_usb3[1], atcphy->res.core },
		{ "apple,tunable-lane0-cio", &atcphy->tunables.lane_usb4[0], atcphy->res.core },
		{ "apple,tunable-lane1-cio", &atcphy->tunables.lane_usb4[1], atcphy->res.core },
		{ "apple,tunable-lane0-dp", &atcphy->tunables.lane_dp[0], atcphy->res.core },
		{ "apple,tunable-lane1-dp", &atcphy->tunables.lane_dp[1], atcphy->res.core },
	};
	if (atcphy->hw->gen == ATCPHY_GENERATION_T8122) {
		tunable_count = ARRAY_SIZE(tunables) - 2;
		atcphy->tunables.lane_dp[0] = NULL;
		atcphy->tunables.lane_dp[1] = NULL;
	} else
		tunable_count = ARRAY_SIZE(tunables);

	for (size_t i = 0; i < tunable_count; i++) {
		*tunables[i].tunable = devm_apple_tunable_parse(
			atcphy->dev, atcphy->np, tunables[i].dt_name, tunables[i].res);
		if (IS_ERR(*tunables[i].tunable)) {
			dev_err(atcphy->dev, "Failed to read tunable %s: %ld\n",
				tunables[i].dt_name, PTR_ERR(*tunables[i].tunable));
			return PTR_ERR(*tunables[i].tunable);
		}
	}

	/* only passed on by newer loaders */
	atcphy->tunables.cio_top = devm_apple_tunable_parse(atcphy->dev, atcphy->np,
							    "apple,tunable-cio-top",
							    atcphy->res.core);
	if (PTR_ERR_OR_ZERO(atcphy->tunables.cio_top) == -ENOENT) {
		atcphy->tunables.cio_top = NULL;
	} else if (IS_ERR(atcphy->tunables.cio_top)) {
		dev_err(atcphy->dev, "Failed to read tunable apple,tunable-cio-top: %ld\n",
			PTR_ERR(atcphy->tunables.cio_top));
		return PTR_ERR(atcphy->tunables.cio_top);
	}

	return 0;
}

static int atcphy_map_resources(struct platform_device *pdev, struct apple_atcphy *atcphy)
{
	struct {
		const char *name;
		void __iomem **addr;
		struct resource **res;
	} resources[] = {
		{ "core", &atcphy->regs.core, &atcphy->res.core },
		{ "lpdptx", &atcphy->regs.lpdptx, NULL },
		{ "axi2af", &atcphy->regs.axi2af, &atcphy->res.axi2af },
		{ "usb2phy", &atcphy->regs.usb2phy, NULL },
		{ "pipehandler", &atcphy->regs.pipehandler, &atcphy->res.pipehandler },
	};
	struct resource *res;
	void __iomem *addr;

	for (int i = 0; i < ARRAY_SIZE(resources); i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, resources[i].name);
		addr = devm_ioremap_resource(&pdev->dev, res);
		if (IS_ERR(addr))
			return dev_err_probe(atcphy->dev, PTR_ERR(addr),
					     "Unable to map %s regs", resources[i].name);

		*resources[i].addr = addr;
		if (resources[i].res)
			*resources[i].res = res;
	}

	return 0;
}

static int atcphy_probe_finalize(struct apple_atcphy *atcphy)
{
	int ret;

	guard(mutex)(&atcphy->lock);

	/* Reset dwc3 on probe, let dwc3 (consumer) deassert it */
	_atcphy_dwc3_reset_assert(atcphy);

	/* Reset atcphy to clear any state potentially left by the bootloader */
	atcphy_usb2_power_off(atcphy);
	atcphy_power_off(atcphy);
	atcphy_setup_pipehandler(atcphy);

	ret = atcphy_probe_rcdev(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing rcdev failed");
	ret = atcphy_probe_mux(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing mux failed");
	ret = atcphy_probe_switch(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing switch failed");
	ret = atcphy_probe_phy(atcphy);
	if (ret)
		return dev_err_probe(atcphy->dev, ret, "Probing phy failed");

	return 0;
}

/*
 * Paired with dwc3_apple.sleep_stop (rv-crossbar, batch 7): the restore asserts
 * the dwc3 reset, and dwc3-apple, which stopped the controller before the sleep,
 * starts it again in its role at PM_POST_SUSPEND, which sets the PIPE up. Or
 * with dwc3_apple.sleep_keep_hcd instead: the host stays registered, and
 * dwc3-apple finds the reset asserted (the reset's status) before xHCI resumes,
 * takes the core out of it and sets it up again, which sets the PIPE up. One of
 * the two with it, or neither. With it on, a resume restores only after a real
 * cut, told by the dummy-PHY bit park_dummy_phy keeps set having reset to 0.
 */
module_param(s2r_assume_cut, bool, 0444);
MODULE_PARM_DESC(s2r_assume_cut, "Restore the PHY after a suspend to RAM whose power cut reset it (with dwc3_apple.sleep_stop or sleep_keep_hcd)");
static bool drd5_restore = true;
module_param(drd5_restore, bool, 0444);
MODULE_PARM_DESC(drd5_restore, "bench: write the usb-drd's reg 5 after a real wake as macOS does");

/*
 * Ahead of dwc3-apple's sleep notifier (priority): the mode is kept before dwc3 stops,
 * and released before it starts again. Before the freezer the sleep's real target isn't
 * known yet (pm_suspend_target_state is set after these notifiers), so this goes by what
 * "mem" means now, as dwc3-apple's does.
 */
static int atcphy_pm_notify(struct notifier_block *nb, unsigned long action, void *unused)
{
	struct apple_atcphy *atcphy = container_of(nb, struct apple_atcphy, pm_nb);

	guard(mutex)(&atcphy->lock);
	if (action == PM_SUSPEND_PREPARE && !pm_suspend_default_s2idle()) {
		atcphy->sleep_keep_mode = true;
	} else if (action == PM_POST_SUSPEND) {
		atcphy->sleep_keep_mode = false;
		/*
		 * A sleep refused before suspend_late (MTP's .prepare, 12-16 and 12-19 on NixOS) cut
		 * nothing and resume_early restored nothing: the PHY kept its mode under dwc3's stop and
		 * reset, and dwc3's restart over it failed its xHCI reset (-110) until a replug set the
		 * mode again. Do what the replug does, before dwc3's restart (this notifier runs first).
		 */
		if (atcphy->sleep_kept_off && atcphy->mode != APPLE_ATCPHY_MODE_OFF) {
			enum atcphy_mode mode = atcphy->mode;
			int ret;

			atcphy_configure(atcphy, APPLE_ATCPHY_MODE_OFF);
			ret = atcphy_configure(atcphy, mode);
			dev_info(atcphy->dev, "s2r: no cut restored, mode %d set again for dwc3's restart: %d\n",
				 mode, ret);
		}
		atcphy->sleep_kept_off = false;
	}
	return NOTIFY_DONE;
}

static void atcphy_pm_notifier_remove(void *data)
{
	struct apple_atcphy *atcphy = data;

	unregister_pm_notifier(&atcphy->pm_nb);
}

static int atcphy_probe(struct platform_device *pdev)
{
	struct apple_atcphy *atcphy;
	struct device *dev = &pdev->dev;
	int ret;

	atcphy = devm_kzalloc(&pdev->dev, sizeof(*atcphy), GFP_KERNEL);
	if (!atcphy)
		return -ENOMEM;

	atcphy->hw = of_device_get_match_data(&pdev->dev);
	if (!atcphy->hw)
		return -EINVAL;

	atcphy->dev = dev;
	atcphy->np = dev->of_node;
	mutex_init(&atcphy->lock);
	platform_set_drvdata(pdev, atcphy);

	ret = atcphy_map_resources(pdev, atcphy);
	if (ret)
		return ret;
	ret = atcphy_load_tunables(atcphy);
	if (ret)
		return ret;

	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	atcphy->pipehandler_up = false;

	ret = atcphy_crumb_index(dev);
	if (ret >= 0) {
		WRITE_ONCE(atcphy_dump_ports[ret], atcphy);
		ret = devm_add_action_or_reset(dev, atcphy_dump_port_remove, atcphy);
		if (ret)
			return ret;
	}

	if (s2r_assume_cut && atcphy->hw->restore_after_pd_off) {
		atcphy->pm_nb.notifier_call = atcphy_pm_notify;
		atcphy->pm_nb.priority = INT_MAX;
		ret = register_pm_notifier(&atcphy->pm_nb);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, atcphy_pm_notifier_remove, atcphy);
		if (ret)
			return ret;
	}

	return atcphy_probe_finalize(atcphy);
}

static const struct atcphy_hw atcphy_hw_t8103 = {
	.gen = ATCPHY_GENERATION_T8103,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8103,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8103,
	.configure_post_tunable = atcphy_configure_post_tunable_t8103,
};

/* T6020/T6021: the T8103 layout, with the dummy PHY kept on and a restore after a power cut (native5) */
static const struct atcphy_hw atcphy_hw_t6020 = {
	.gen = ATCPHY_GENERATION_T8103,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8103,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8103,
	.configure_post_tunable = atcphy_configure_post_tunable_t8103,
	.park_dummy_phy = true,
	.restore_after_pd_off = true,
};

static const struct atcphy_hw atcphy_hw_t8122 = {
	.gen = ATCPHY_GENERATION_T8122,
	.aciophy_lane_mode = ACIOPHY_LANE_MODE_T8122,
	.aciophy_crossbar = ACIOPHY_CROSSBAR_T8122,
	.configure_post_tunable = atcphy_configure_post_tunable_t8122,
};

static const struct of_device_id atcphy_match[] = {
	{ .compatible = "apple,t6020-atcphy", .data = &atcphy_hw_t6020 },
	{ .compatible = "apple,t8103-atcphy", .data = &atcphy_hw_t8103 },
	{ .compatible = "apple,t8122-atcphy", .data = &atcphy_hw_t8122 },
	{},
};
MODULE_DEVICE_TABLE(of, atcphy_match);

/*
 * A DP tunnel's pixel clock does not come back from system sleep by itself,
 * but its rate stays cached, so the SetLinkRate that DCP sends on resume found
 * it "running" and left the sink dark until a DPMS cycle. Note which ones ran
 * and let that SetLinkRate cycle them. Touching the PLL here instead made DCP
 * skip the link training on resume altogether.
 */

/* Bench crumbs only: atcN from the t602x die-0 base (0x703000000 + N * 0x400000000), or -1 */
static int atcphy_crumb_index(struct device *dev)
{
	struct resource *r = platform_get_resource(to_platform_device(dev), IORESOURCE_MEM, 0);
	u64 n;

	if (!r || r->start < 0x400000000ULL)
		return -1;
	n = (r->start >> 34) - 1;
	return n < 4 ? n : -1;
}

/*
 * bench keep2 (dwc3_apple.keep2; Tanabota notes/sleep/m2pro-73-usb-keep2.md): the entry as macOS 13
 * on t6020, after xHCI's halt and save (CSS, in its suspend, before every suspend_late). Arm B:
 * D3 asked for at the usb-drd's power control, VDD_OFF awaited and cleared, the wake events
 * armed, SLEEP awaited (macOS: CFG 0x131, CLEAR 2, ENABLE 0xc). Both arms: the core held in
 * reset (AON_GEN 0) and the USB2 PHY suspended, not powered off (MISCTUNE refclk gate, CTL 0),
 * in macOS's order. A D3 that fails asks D0 again and leaves the entry as sleep_keep_hcd's.
 */
static void atcphy_keep2_d0_request(struct apple_atcphy *atcphy)
{
	writel(0, atcphy->pwrctl + ATC_PWRCTL_ENABLE);
	writel(readl(atcphy->pwrctl + ATC_PWRCTL_CFG) & ~ATC_PWRCTL_CFG_STATE_REQ,
	       atcphy->pwrctl + ATC_PWRCTL_CFG);
}

static void atcphy_pwrctl_probe(struct device *dev, const char *when);

/*
 * Arm D (bench, j416s die 0, atc2 only): macOS lowers atc2_usb itself at the keep2 entry (W-d
 * 218624.368 pmgr[1]+0xd8 0x03f0, right after USB2 CTL 0) and raises it at the wake before the
 * +0x18 window (0x0, 0xf, 0x1000000f). Linux leaves it on under a gated atc2_common
 * (tanabota m2pro-73-usb-keep2-wake-table.md 11-29 13:23).
 */
static bool keep2_d;
module_param(keep2_d, bool, 0644);
MODULE_PARM_DESC(keep2_d, "bench: with keep2_c, lower atc2_usb at the keep2 entry and raise it at the wake, as macOS");

/* atcN_usb's PS word, pmgr[1] +0xc8 + 8 * N (atc2_usb +0xd8 in W-d) */
#define KEEP2_D_PS_USB(n)	(0x29e2800c8ULL + 8 * (n))
#define KEEP2_D_ACTUAL(v)	(((v) >> 4) & 0xf)

static bool atcphy_keep2_d_mine(struct apple_atcphy *atcphy)
{
	return keep2_d && keep2_c && atcphy_keep2_port(atcphy);
}

/* true when atc2_usb is up (or arm D is not in play): pwrctl and the PHY may be read */
static bool atcphy_keep2_d_up(struct apple_atcphy *atcphy)
{
	void __iomem *ps;
	u32 v;

	if (!atcphy_keep2_d_mine(atcphy))
		return true;
	ps = ioremap_np(KEEP2_D_PS_USB(atcphy_atc_index(atcphy)), 4);
	if (!ps)
		return false;
	v = readl(ps);
	iounmap(ps);
	return KEEP2_D_ACTUAL(v) == 0xf;
}

static void atcphy_keep2_d_lower(struct apple_atcphy *atcphy)
{
	void __iomem *ps;
	u32 v, cur;
	int ret;

	if (!atcphy_keep2_d_mine(atcphy))
		return;
	ps = ioremap_np(KEEP2_D_PS_USB(atcphy_atc_index(atcphy)), 4);
	if (!ps)
		return;
	v = readl(ps);
	/* macOS writes 0x03f0: target 0, AUTO off, the history bits written to clear them */
	writel((v & ~(GENMASK(3, 0) | BIT(11) | BIT(28) | BIT(31))) | BIT(8) | BIT(9), ps);
	ret = readl_poll_timeout_atomic(ps, cur, KEEP2_D_ACTUAL(cur) == 0, 1, 1000);
	dev_info(atcphy->dev, "keep2: D: atc%d_usb lowered at the entry: %#x -> %#x (%d)\n", atcphy_atc_index(atcphy), v, cur, ret);
	iounmap(ps);
}

static void atcphy_keep2_d_raise(struct apple_atcphy *atcphy)
{
	void __iomem *ps;
	u32 v, cur;
	int ret = 0;

	if (!atcphy_keep2_d_mine(atcphy))
		return;
	ps = ioremap_np(KEEP2_D_PS_USB(atcphy_atc_index(atcphy)), 4);
	if (!ps)
		return;
	v = readl(ps);
	cur = v;
	if (KEEP2_D_ACTUAL(v) != 0xf || !(v & BIT(28))) {
		u32 base = v & ~(GENMASK(3, 0) | BIT(8) | BIT(9) | BIT(11) | BIT(28) | BIT(31));

		/* macOS: 0x0, 0xf, 0x1000000f */
		writel(base, ps);
		writel(base | 0xf, ps);
		ret = readl_poll_timeout_atomic(ps, cur, KEEP2_D_ACTUAL(cur) == 0xf, 1, 1000);
		writel(base | 0xf | BIT(28), ps);
		cur = readl(ps);
	}
	dev_info(atcphy->dev, "keep2: D: atc%d_usb at the wake: %#x -> %#x (%d)\n", atcphy_atc_index(atcphy), v, cur, ret);
	iounmap(ps);
}

/*
 * macOS 13's PHY core power-down inside the +0x18 window at the entry, write for write, the same
 * in W-d (USB2), W-e (USB3) and W-g (tanabota m2pro-73-usb-keep2-wake-table.md 11-29).
 */
static const struct { u32 off, val; } atcphy_keep2_mac_off[] = {
	{ ATCPHY_MISC, 0x7 },
	{ ACIOPHY_CFG0, 0x11833fff }, { ACIOPHY_CFG0, 0x11833ffe }, { ACIOPHY_CFG0, 0x11833ffa },
	{ ACIOPHY_SLEEP_CTRL, 0x15570fff }, { ACIOPHY_SLEEP_CTRL, 0x15570ffd },
	{ ACIOPHY_SLEEP_CTRL, 0x15570ffc }, { ACIOPHY_SLEEP_CTRL, 0x15550fdc },
	{ ACIOPHY_SLEEP_CTRL, 0x15550fcc },
	{ ACIOPHY_CFG0, 0x1183fffa }, { ACIOPHY_CFG0, 0x1183ff7a }, { ACIOPHY_CFG0, 0x1183ff3a },
	{ ACIOPHY_CFG0, 0x1083f73a }, { ACIOPHY_CFG0, 0x1083f33a },
	{ ATCPHY_POWER_CTRL, 0xb }, { ATCPHY_POWER_CTRL, 0xf }, { ATCPHY_POWER_CTRL, 0x7 },
	{ ATCPHY_POWER_CTRL, 0x5 },
};

static void atcphy_keep2_mac_power_off(struct apple_atcphy *atcphy)
{
	void __iomem *c = atcphy->regs.core;
	int i;

	dev_info(atcphy->dev, "keep2: C mac: before misc %#x cfg0 %#x sleep %#x power %#x\n",
		 readl(c + ATCPHY_MISC), readl(c + ACIOPHY_CFG0), readl(c + ACIOPHY_SLEEP_CTRL),
		 readl(c + ATCPHY_POWER_CTRL));
	for (i = 0; i < ARRAY_SIZE(atcphy_keep2_mac_off); i++) {
		writel(atcphy_keep2_mac_off[i].val, c + atcphy_keep2_mac_off[i].off);
		udelay(4);
	}
	/* macOS: POWER_CTRL 0x4 1.27 ms after 0x5, +0x18 0 1.3 ms later */
	usleep_range(1270, 1400);
	writel(0x4, c + ATCPHY_POWER_CTRL);
	usleep_range(1300, 1400);
}

#define KEEP2_D_NDARTS 2

/* the port's two dwc3 DARTs: dwc3_N_dart_0/1 at 0x702f00000/0x702f80000 + N * 0x400000000 */
static struct device *atcphy_keep2_d_find_dart(struct apple_atcphy *atcphy, int i, char *name, size_t len)
{
	snprintf(name, len, "%llx.iommu",
		 ((7ULL + 4 * atcphy_atc_index(atcphy)) << 32) | (i ? 0x02f80000 : 0x02f00000));
	return bus_find_device_by_name(&platform_bus_type, NULL, name);
}

/*
 * Arm D, the port's two dwc3 DARTs (bench 12-01 ka3-ka6, aurora d9b438c4ca41 for T8140; not
 * checked against macOS: W-d didn't trace them): their own noirq restore is written while the
 * power control still holds the port in D3 and the block drops it before D0 (every stream TCR
 * 0x1, TTBR without VALID), so xHCI's CRS met "NO TTBR" and timed out. Held at the entry
 * (saved, their own sleep callbacks skip), written back by the PHY once D0 is in.
 */
static void atcphy_keep2_d_dart(struct apple_atcphy *atcphy, bool hold, bool lost)
{
	int i, ret;

	if (!atcphy_keep2_d_mine(atcphy))
		return;
	for (i = 0; i < KEEP2_D_NDARTS; i++) {
		struct device *dart;

		char name[32];

		if (!hold && !atcphy->keep2_d_held[i])
			continue;
		dart = atcphy_keep2_d_find_dart(atcphy, i, name, sizeof(name));
		if (!dart) {
			dev_warn(atcphy->dev, "keep2: D: %s not found\n", name);
			continue;
		}
		if (hold) {
			ret = apple_dart_sleep_hold(dart);
			atcphy->keep2_d_held[i] = !ret;
			dev_info(atcphy->dev, "keep2: D: %s held for the sleep (%d)\n", name, ret);
		} else {
			apple_dart_sleep_restore_lost(dart, lost);
			atcphy->keep2_d_held[i] = false;
			dev_info(atcphy->dev, "keep2: D: %s %s after D0\n", name,
				 lost ? "written back" : "released");
		}
		put_device(dart);
	}
}

static int atcphy_keep2_enter(struct apple_atcphy *atcphy, u8 bits)
{
	void __iomem *u = atcphy->regs.usb2phy, *ph = atcphy->regs.pipehandler;
	u32 cfg = 0, events = 0, status = 0;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	if (!(readl(ph + PIPEHANDLER_AON_GEN) & PIPEHANDLER_AON_GEN_DWC3_RESET_N)) {
		dev_info(atcphy->dev, "keep2: off: the core is in reset at the entry\n");
		return -ENODEV;
	}
	if (bits & ATC_KEEP2_B)
		atcphy_keep2_d_dart(atcphy, true, false);
	atcphy_regdump(atcphy, "keep2 entry");
	if (bits & ATC_KEEP2_B) {
		cfg = readl(atcphy->pwrctl + ATC_PWRCTL_CFG);
		writel(cfg | ATC_PWRCTL_CFG_STATE_REQ, atcphy->pwrctl + ATC_PWRCTL_CFG);
		ret = readl_poll_timeout(atcphy->pwrctl + ATC_PWRCTL_EVENTS, events,
					 events & ATC_PWRCTL_EVENT_VDD_OFF, 100, ATC_PWRCTL_TIMEOUT_US);
		if (!ret) {
			writel(ATC_PWRCTL_EVENT_VDD_OFF, atcphy->pwrctl + ATC_PWRCTL_CLEAR);
			writel(ATC_PWRCTL_EVENT_WAKE, atcphy->pwrctl + ATC_PWRCTL_ENABLE);
			/*
			 * arm C: macOS W-d/W-e set +0x18 right after ENABLE 0xc, power the PHY core
			 * down inside it (POWER_CTRL 0xb, 0xf, 0x7, 0x5, 0x4), then clear it (~2.7 ms)
			 */
			if (bits & ATC_KEEP2_C) {
				int pret;

				writel(1, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
				if (keep2_c_mac) {
					atcphy_keep2_mac_power_off(atcphy);
					pret = 0;
				} else {
					pret = atcphy_power_off(atcphy);
					usleep_range(1000, 1200);
				}
				atcphy_pwrctl_probe(atcphy->dev, "entry window, before close");
				writel(0, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
				atcphy_pwrctl_probe(atcphy->dev, "entry window closed");
				dev_info(atcphy->dev, "keep2: C: PHY core powered down inside the +0x18 window (%s, %d)\n",
					 keep2_c_mac ? "macOS writes" : "atcphy_power_off", pret);
			}
			ret = readl_poll_timeout(atcphy->pwrctl + ATC_PWRCTL_STATUS, status,
						 status & ATC_PWRCTL_STATUS_SLEEP, 100,
						 ATC_PWRCTL_TIMEOUT_US);
		}
		if (ret) {
			dev_warn(atcphy->dev, "keep2: fail: no D3 (cfg %#x, events %#x, status %#x): D0 again, sleep_keep_hcd's entry\n",
				 cfg, events, status);
			atcphy_keep2_d0_request(atcphy);
			return ret;
		}
	}
	/* macOS: AON_GEN 0, then usb2phy MISCTUNE 0x408c0813, CTL 0 */
	clear32(ph + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
	set32(u + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);
	clear32(u + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	dev_info(atcphy->dev, "keep2: entry, arm %s: %s, core in reset, USB2 PHY suspended (ctl %#x misctune %#x)\n",
		 bits & ATC_KEEP2_C ? "C" : bits & ATC_KEEP2_B ? "B" : "A",
		 bits & ATC_KEEP2_B ? "D3 (pwrctl cfg, events, status below)" : "no D3",
		 readl(u + USB2PHY_CTL), readl(u + USB2PHY_MISCTUNE));
	if (bits & ATC_KEEP2_B)
		dev_info(atcphy->dev, "keep2: D3: cfg %#x -> %#x, events %#x, status %#x\n", cfg,
			 readl(atcphy->pwrctl + ATC_PWRCTL_CFG), events, status);
	return 0;
}

/*
 * The wake, in resume_early (before dwc3-apple's pre_host_resume). Arm B: ENABLE 0, D0 asked
 * for; a power control reading all zeros lost its state. Both: the USB2 PHY given back (CTL
 * APB reset released, MISCTUNE refclk gate off; MISCTUNE without the gate = its registers
 * lost); after a real cut the PHY core restored in its mode without the USB2 power cycle;
 * the core's reset released (AON_GEN 1); arm B: D0_ON awaited (no D0_ON and still SLEEP:
 * unpowered, -ENODEV). CLEAR 0xd at complete, after the xHCI restore, as macOS. A non-zero
 * return other than -ENODEV falls back to the sleep_keep_hcd restore.
 */
static int atcphy_keep2_wake(struct apple_atcphy *atcphy, u8 bits)
{
	void __iomem *u = atcphy->regs.usb2phy, *ph = atcphy->regs.pipehandler;
	bool cut = pm_resume_via_firmware();
	u32 cfg = 0, status = 0, events = 0, misc;
	enum atcphy_mode mode = atcphy->mode;
	int ret;

	lockdep_assert_held(&atcphy->lock);
	atcphy_keep2_d_raise(atcphy);
	atcphy_regdump(atcphy, "keep2 wake");
	if (bits & ATC_KEEP2_B) {
		cfg = readl(atcphy->pwrctl + ATC_PWRCTL_CFG);
		status = readl(atcphy->pwrctl + ATC_PWRCTL_STATUS);
		events = readl(atcphy->pwrctl + ATC_PWRCTL_EVENTS);
		if (!(bits & ATC_KEEP2_C))
			atcphy_keep2_d0_request(atcphy);
		if (!cfg && !status && !events) {
			dev_info(atcphy->dev, "keep2: fallback: the power control lost its state\n");
			return -ENODATA;
		}
	}
	misc = readl(u + USB2PHY_MISCTUNE);
	if (!(misc & USB2PHY_MISCTUNE_REFCLK_GATE_OFF)) {
		dev_info(atcphy->dev, "keep2: fallback: the USB2 PHY lost its registers (ctl %#x misctune %#x)\n",
			 readl(u + USB2PHY_CTL), misc);
		return -ENODATA;
	}
	/* macOS: CTL 0x4, MISCTUNE 0x8c0813; no USBCTL or SIG store */
	set32(u + USB2PHY_CTL, USB2PHY_CTL_APB_RESET_N);
	clear32(u + USB2PHY_MISCTUNE, USB2PHY_MISCTUNE_REFCLK_GATE_OFF);

	/*
	 * Arm C, macOS's order (W-c/W-d/W-e, a device on the port): RESTORE 1 right after the USB2
	 * PHY, the PHY core powered up inside it, RESTORE 0, then ENABLE 0 and D0, then the core's
	 * reset released, then CLEAR 0xd before xHCI.
	 */
	/* the PHY core comes back inside the window (macOS W-c/W-d/W-e: POWER_CTRL up within it) */
	if (bits & ATC_KEEP2_C) {
		u32 r1c;

		writel(1, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
		/* probe: macOS W-g read D3 only inside this window (+0x18 1, +0x1c 1) */
		atcphy_pwrctl_probe(atcphy->dev, "window open");
		readl_poll_timeout(atcphy->pwrctl + 0x1c, r1c, r1c & 1, 50, 5000);
		atcphy_pwrctl_probe(atcphy->dev, "window, +0x1c polled");
	}

	if (cut && (bits & ATC_KEEP2_C) && keep2_c_phy) {
		/* macOS W-c/W-d/W-e: POWER_CTRL up only, no tunables, no PIPE mux/lock, no mode set */
		atcphy->keep2_skip_usb2_on = true;
		ret = atcphy_power_on(atcphy);
		atcphy->keep2_skip_usb2_on = false;
		if (!ret && mode != APPLE_ATCPHY_MODE_OFF) {
			/*
			 * macOS: tunables and lanes, then MISC 0x7 -> 0x5 right before PHY_RESET_N.
			 * MISC bit 1 is set by our entry replay of macOS's power-down (MISC 0x7),
			 * survives the cut and holds the SS lanes off: the
			 * port is RxDetect at the wake and the device is lost (bench 0 of 5 without
			 * the clear, 6 of 6 with it, both orientations).
			 */
			atcphy_apply_tunables(atcphy, mode);
			atcphy->hw->configure_post_tunable(atcphy, mode);
			/*
			 * As atcphy_configure(): a DP mode needs AUX back, or DCP's EDID read after
			 * the wake gets no modes; it also forgets the link rate, so DCP's SetLinkRate
			 * to the rate it had before the cut is applied instead of skipped.
			 */
			if (atcphy_modes[mode].enable_dp_aux)
				atcphy_enable_dp_aux(atcphy);
			if (atcphy->hw->gen == ATCPHY_GENERATION_T8103) {
				core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_PCLK_EN);
				core_set32(atcphy, CIO3PLL_CLK_CTRL, CIO3PLL_CLK_REFCLK_EN);
			}
			atcphy_configure_lanes(atcphy, mode);
			core_set32(atcphy, ATCPHY_MISC, BIT(1));
			core_clear32(atcphy, ATCPHY_MISC, BIT(1));
			core_set32(atcphy, ATCPHY_POWER_CTRL, ATCPHY_POWER_PHY_RESET_N);
		}
		dev_info(atcphy->dev, "keep2: C(a): PHY up, lanes set, MISC %#x, mode %d kept, PIPE untouched (%d)\n",
			 readl(atcphy->regs.core + ATCPHY_MISC), mode, ret);
		if (ret) {
			writel(0, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
			return ret;
		}
	} else if (cut) {
		/* as the sleep_keep_hcd restore, with the core held in reset since the entry */
		atc_tunnel_restore(atcphy);
		ret = atcphy_power_off(atcphy);
		if (ret)
			dev_warn(atcphy->dev, "keep2: PHY did not power down after the power cut: %d\n", ret);
		atcphy->mode = APPLE_ATCPHY_MODE_OFF;
		ret = __atcphy_configure_pipehandler_dummy(atcphy, true);
		atcphy->pipehandler_up = false;
		if (ret) {
			dev_warn(atcphy->dev, "keep2: fallback: the PIPE didn't park after the cut: %d\n", ret);
			atcphy->mode = mode;
			if (bits & ATC_KEEP2_C)
				writel(0, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
			return ret;
		}
		if (mode != APPLE_ATCPHY_MODE_OFF) {
			atcphy->keep2_skip_usb2_on = true;
			ret = atcphy_configure(atcphy, mode);
			atcphy->keep2_skip_usb2_on = false;
			if (ret) {
				dev_warn(atcphy->dev, "keep2: fallback: mode %d not restored after the cut: %d\n",
					 mode, ret);
				atcphy->mode = mode;
				if (bits & ATC_KEEP2_C)
					writel(0, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
				return ret;
			}
		}
	}

	if (bits & ATC_KEEP2_C) {
		usleep_range(1000, 1200);
		atcphy_pwrctl_probe(atcphy->dev, "window, PHY up");
		writel(0, atcphy->pwrctl + ATC_PWRCTL_RESTORE);
		atcphy_keep2_d0_request(atcphy);
		dev_info(atcphy->dev, "keep2: C: PHY back inside the +0x18 window, D0 asked (cfg %#x status %#x events %#x)\n",
			 readl(atcphy->pwrctl + ATC_PWRCTL_CFG),
			 readl(atcphy->pwrctl + ATC_PWRCTL_STATUS),
			 readl(atcphy->pwrctl + ATC_PWRCTL_EVENTS));
	}

	clear32(ph + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_FORCE_CLAMP_EN);
	set32(ph + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);

	if (bits & ATC_KEEP2_B) {
		ret = readl_poll_timeout(atcphy->pwrctl + ATC_PWRCTL_EVENTS, events,
					 events & ATC_PWRCTL_EVENT_D0_ON, 100, ATC_PWRCTL_TIMEOUT_US);
		if (bits & ATC_KEEP2_C) {
			writel(0xd, atcphy->pwrctl + ATC_PWRCTL_CLEAR);
			atcphy->keep2_clear = false;
		} else {
			atcphy->keep2_clear = true;
		}
		if (ret) {
			status = readl(atcphy->pwrctl + ATC_PWRCTL_STATUS);
			if (status & ATC_PWRCTL_STATUS_SLEEP) {
				dev_err(atcphy->dev, "keep2: fail: no D0_ON and still SLEEP (events %#x status %#x): the core may be unpowered, dwc3 kept away\n",
					events, status);
				clear32(ph + PIPEHANDLER_AON_GEN, PIPEHANDLER_AON_GEN_DWC3_RESET_N);
				atcphy->keep2_faulted = true;
				return -ENODEV;
			}
			dev_warn(atcphy->dev, "keep2: no D0_ON but out of SLEEP (events %#x status %#x)\n",
				 events, status);
		}
	}
	dev_info(atcphy->dev, "keep2: wake, arm %s: %s, USB2 PHY given back, PHY %s, core out of reset\n",
		 bits & ATC_KEEP2_C ? "C" : bits & ATC_KEEP2_B ? "B" : "A",
		 bits & ATC_KEEP2_B ? "D0 (pwrctl before: cfg, status, events below)" : "no D0",
		 cut ? "restored after the cut" : "as it was (no real wake)");
	if (bits & ATC_KEEP2_B)
		dev_info(atcphy->dev, "keep2: D0: before cfg %#x status %#x, events now %#x\n", cfg,
			 status, events);
	atcphy_regdump(atcphy, "keep2 wake, after");
	return 0;
}

static int __atcphy_suspend_late(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	guard(mutex)(&atcphy->lock);
	atcphy->tunnel_slept = atcphy->tunnel_users;
	/*
	 * A suspend to RAM with a real power cut resets the PHY while genpd still
	 * has its domain on: assume the cut, and let the resume restore the PHY
	 * (native5 a409fdb6, found by JJRPF, Aurora-DeepIdle R59Q).
	 */
	if (s2r_assume_cut && atcphy->hw->restore_after_pd_off &&
	    pm_suspend_target_state == PM_SUSPEND_MEM)
		atcphy->pd_was_off = true;
	if (atcphy->pd_was_off && atcphy->keep2_req) {
		if (!atcphy_keep2_enter(atcphy, atcphy->keep2_req)) {
			atcphy->keep2_slept = atcphy->keep2_req;
			/* its usb_aon (the power control's domain) stays on through the commit, as macOS */
			if (atcphy->res.pipehandler)
				apple_sleep_usb_aon_keep(((atcphy->res.pipehandler->start >> 32) - 7) / 4, true);
		} else {
			/* the entry as today: the DARTs' own sleep callbacks take them again */
			atcphy_keep2_d_dart(atcphy, false, false);
		}
	}
	atcphy->keep2_req = 0;
	return 0;
}

/*
 * The block came back at its reset values while the driver still tracks the
 * mode the Type-C mux selected: first the baseline probe sets (the USB
 * controller in reset, USB2 and the PHY off, the PIPE parked on the dummy
 * backend), then the tracked mode again, which applies the tunables and sets
 * the lanes up (aurora's atcphy_restore_after_pd_off, by function). A DP main
 * link or tunnel pixel clock does not survive; their users set them up again.
 */
static int atcphy_suspend_late(struct device *dev)
{
	int n = atcphy_crumb_index(dev), ret;

	if (n >= 0)
		apple_spmi_boot_crumb(ATC_CRUMB_SUSPEND_IN + n);
	ret = __atcphy_suspend_late(dev);
	if (n >= 0)
		apple_spmi_boot_crumb(atc_crumb_suspend_out(n));
	return ret;
}

static int atcphy_resume_early(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);
	enum atcphy_mode mode;
	int ret;

	guard(mutex)(&atcphy->lock);
	atcphy->keep2_req = 0;
	if (!atcphy->pd_was_off)
		return 0;
	atcphy->pd_was_off = false;
	if (atcphy->keep2_slept) {
		u8 bits = atcphy->keep2_slept;

		atcphy->keep2_slept = 0;
		if (atcphy->res.pipehandler)
			apple_sleep_usb_aon_keep(((atcphy->res.pipehandler->start >> 32) - 7) / 4, false);
		ret = atcphy_keep2_wake(atcphy, bits);
		/* -ENODEV: the port may be unpowered, its DARTs stay held until a replug */
		if (ret != -ENODEV)
			atcphy_keep2_d_dart(atcphy, false, pm_resume_via_firmware());
		if (!ret)
			return 0;
		if (ret != -ENODEV)
			dev_info(dev, "keep2: fallback: sleep_keep_hcd's restore (%d)\n", ret);
		/* The entry changed the block: restore it even after an aborted sleep */
		goto restore;
	}
	/*
	 * A refused or aborted entry left the block as it was: nothing to restore. Not read from the PIPE's dummy-PHY
	 * bit: its register keeps its value across a real cut (macOS sets it at boot and never again, Tanabota
	 * notes/sleep/usbc-partner-trace-read.md), so the bit said "aborted" after every real wake and the restore never
	 * ran: the USB2 PHY stayed off and a device on the port didn't enumerate again until a replug.
	 */
	if (!pm_resume_via_firmware()) {
		dev_info(dev, "s2r: no real wake, the block as it was\n");
		return 0;
	}
restore:
	atcphy->sleep_kept_off = false;
	mode = atcphy->mode;
	atcphy_regdump(atcphy, "wake, before the restore");

	/*
	 * The tunnel PLL's teardown while the PHY is still powered: configure's own
	 * runs after the power-off below, and its command 3 and lock poll would time
	 * out against a powered-off PHY (rv-crossbar B7.2). It is left nothing to do.
	 */
	atc_tunnel_restore(atcphy);
	_atcphy_dwc3_reset_assert(atcphy);
	atcphy_usb2_power_off(atcphy);
	ret = atcphy_power_off(atcphy);
	if (ret)
		dev_warn(dev, "PHY did not power down after the power cut: %d\n", ret);
	atcphy->mode = APPLE_ATCPHY_MODE_OFF;
	ret = __atcphy_configure_pipehandler_dummy(atcphy, true);
	if (ret)
		dev_warn(dev, "Failed to park the PIPE after the power cut: %d\n", ret);
	atcphy->pipehandler_up = false;

	/*
	 * Bench (ssps, drd5): the usb-drd's ADT reg 5, 16 KiB below the PIPE handler and not in the DT. macOS writes
	 * +0x10 = 0, +0x0 = 0x101 at the wake before dwc3 leaves reset, +0x14 = 0xd after the xHCI restore (0x131, 2,
	 * 0xc at the entry; Tanabota notes/sleep/usbc-partner-trace-read.md); Linux never did. Read, then written.
	 */
	if (drd5_restore && atcphy->res.pipehandler) {
		void __iomem *drd5 = ioremap_np(atcphy->res.pipehandler->start - 0x4000, 0x20);

		if (drd5) {
			u32 c0 = readl(drd5), c10 = readl(drd5 + 0x10), c14 = readl(drd5 + 0x14);

			writel(0, drd5 + 0x10);
			writel(0x101, drd5);
			atcphy->drd5 = drd5;
			dev_info(dev, "s2r: drd5 after the cut +0x0 %#x +0x10 %#x +0x14 %#x, written as macOS\n",
				 c0, c10, c14);
		}
	}

	if (mode == APPLE_ATCPHY_MODE_OFF)
		return 0;
	ret = atcphy_configure(atcphy, mode);
	if (ret)
		dev_warn(dev, "Failed to restore mode %d after the power cut: %d\n", mode, ret);
	else
		dev_info(dev, "s2r: restored mode %d after the power cut\n", mode);
	atcphy->usb2_after_cut = !ret;
	atcphy_regdump(atcphy, "wake, after the restore");
	return 0;
}

static int atcphy_aon_index(struct apple_atcphy *atcphy)
{
	return ((atcphy->res.pipehandler->start >> 32) - 7) / 4;
}

/*
 * keep2 arm C: the usb_aon keep has to be known before sleep-seq's pd385 rows, which run before
 * any suspend_late (11-28 NixOS: "atc2_usb_aon off" ran at 132.983, keep2's entry at 133.028, and
 * the power control and the dwc3 core came back at reset values). Ask at .prepare for a port in a
 * USB mode; resume_early or complete gives it back.
 */
static void atcphy_keep2_d_link(struct apple_atcphy *atcphy, bool on);

static int atcphy_prepare(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	guard(mutex)(&atcphy->lock);
	atcphy->keep2_aon = false;
	if (!keep2_c || !s2r_assume_cut || !atcphy->res.pipehandler ||
	    pm_suspend_target_state != PM_SUSPEND_MEM || !atcphy_keep2_port(atcphy))
		return 0;
	if (atcphy->mode != APPLE_ATCPHY_MODE_USB2 && atcphy->mode != APPLE_ATCPHY_MODE_USB3 &&
	    atcphy->mode != APPLE_ATCPHY_MODE_USB3_DP)
		return 0;
	apple_sleep_usb_aon_keep(atcphy_aon_index(atcphy), true);
	atcphy->keep2_aon = true;
	dev_info(dev, "keep2: C: usb_aon %d kept from prepare (mode %d)\n", atcphy_aon_index(atcphy),
		 atcphy->mode);
	if (atcphy_keep2_d_mine(atcphy))
		atcphy_keep2_d_link(atcphy, true);
	return 0;
}

/* After every device resumed (the xHCI restored): macOS's last drd5 store, +0x14 = 0xd */
static void atcphy_complete(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	guard(mutex)(&atcphy->lock);
	atcphy->usb2_after_cut = false;
	if (atcphy->keep2_aon) {
		atcphy->keep2_aon = false;
		apple_sleep_usb_aon_keep(atcphy_aon_index(atcphy), false);
		if (atcphy_keep2_d_mine(atcphy))
			atcphy_keep2_d_link(atcphy, false);
	}
	if (atcphy->mode != APPLE_ATCPHY_MODE_OFF)
		atcphy_regdump(atcphy, "complete");
	if (atcphy->keep2_clear) {
		/* keep2 arm B: macOS's last power control store, after the xHCI restore */
		atcphy->keep2_clear = false;
		writel(ATC_PWRCTL_EVENT_D0_ON | ATC_PWRCTL_EVENT_WAKE, atcphy->pwrctl + ATC_PWRCTL_CLEAR);
		dev_info(dev, "keep2: complete: power control events cleared (0xd), events now %#x\n",
			 readl(atcphy->pwrctl + ATC_PWRCTL_EVENTS));
	}
	if (!atcphy->drd5)
		return;
	writel(0xd, atcphy->drd5 + 0x14);
	iounmap(atcphy->drd5);
	atcphy->drd5 = NULL;
}

/*
 * Bench probe (11-28, macOS W-g): macOS's pwrctl keeps CFG 0x131 / STATUS 0x101133 across the cut, ours reads
 * reset values at resume_early. Read it at the last point before the sleep and the first after it.
 */
static void atcphy_pwrctl_probe(struct device *dev, const char *when)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	if (!atcphy->pwrctl || !keep2_c)
		return;
	if (!atcphy_keep2_d_up(atcphy)) {
		dev_info(dev, "keep2: pwrctl at %s: skipped, atc2_usb is down (arm D)\n", when);
		return;
	}
	dev_info(dev, "keep2: pwrctl at %s: cfg %#x status %#x events %#x enable %#x +0x18 %#x +0x1c %#x\n", when,
		 readl(atcphy->pwrctl + ATC_PWRCTL_CFG), readl(atcphy->pwrctl + ATC_PWRCTL_STATUS),
		 readl(atcphy->pwrctl + ATC_PWRCTL_EVENTS), readl(atcphy->pwrctl + ATC_PWRCTL_ENABLE),
		 readl(atcphy->pwrctl + ATC_PWRCTL_RESTORE), readl(atcphy->pwrctl + 0x1c));
}

/*
 * bench (j416s die 0, atc2 only): the raw PMGR words of atc2_usb_aon, atc2_usb and atc2_common
 * with their history bits (8 WAS_PWRGATED, 9 WAS_CLKGATED). suspend_noirq clears usb_aon's history
 * (writing the bits clears them; macOS does not do this), so resume_noirq shows whether usb_aon was
 * power-gated across the cut (tanabota m2pro-73-usb-keep2-wake-table.md 11-29).
 */
static bool keep2_ps_probe;
module_param(keep2_ps_probe, bool, 0644);
MODULE_PARM_DESC(keep2_ps_probe, "bench: log atc2's PS words around the cut, clearing usb_aon's history first");

#define KEEP2_PS_AON	0x29e2800a0ULL
#define KEEP2_PS_USB	0x29e2800d8ULL
#define KEEP2_PS_COMMON	0x28e080238ULL

static void atcphy_ps_probe(struct device *dev, const char *when, bool clear_aon)
{
	void __iomem *aon, *usb, *com;

	if (!keep2_ps_probe || !keep2_c || strncmp(dev_name(dev), "f03000000.", 10))
		return;
	aon = ioremap_np(KEEP2_PS_AON, 4);
	usb = ioremap_np(KEEP2_PS_USB, 4);
	com = ioremap_np(KEEP2_PS_COMMON, 4);
	if (aon && usb && com) {
		dev_info(dev, "keep2: PS at %s: usb_aon %#x usb %#x common %#x\n", when,
			 readl(aon), readl(usb), readl(com));
		if (clear_aon) {
			u32 v = readl(aon);

			/* the same target, AUTO kept; only the history bits written to clear them */
			writel((v & ~(BIT(11) | BIT(31))) | BIT(8) | BIT(9), aon);
			dev_info(dev, "keep2: PS usb_aon history cleared: %#x -> %#x\n", v, readl(aon));
		}
	}
	if (com)
		iounmap(com);
	if (usb)
		iounmap(usb);
	if (aon)
		iounmap(aon);
}

/*
 * Arm D: the dwc3_2 DARTs sit in atc2_usb and save/restore their registers in noirq. Make them
 * consumers of this PHY for the sleep, so they suspend before atc2_usb is lowered here and resume
 * after it is raised (the first arm D lowered it at suspend_late: the DART save read a gated page,
 * 11-29 14:41, no wake).
 */
static void atcphy_keep2_d_link(struct apple_atcphy *atcphy, bool on)
{
	int i;

	for (i = 0; i < KEEP2_D_NDARTS; i++) {
		struct device *dart;
		char name[32];

		if (!on) {
			if (atcphy->keep2_d_links[i])
				device_link_del(atcphy->keep2_d_links[i]);
			atcphy->keep2_d_links[i] = NULL;
			continue;
		}
		dart = atcphy_keep2_d_find_dart(atcphy, i, name, sizeof(name));
		if (!dart) {
			dev_warn(atcphy->dev, "keep2: D: %s not found\n", name);
			continue;
		}
		atcphy->keep2_d_links[i] = device_link_add(dart, atcphy->dev, DL_FLAG_STATELESS);
		dev_info(atcphy->dev, "keep2: D: %s ordered after the PHY for the sleep (%s)\n",
			 name, atcphy->keep2_d_links[i] ? "linked" : "link failed");
		put_device(dart);
	}
}

static int atcphy_suspend_noirq(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	atcphy_pwrctl_probe(dev, "suspend_noirq");
	atcphy_ps_probe(dev, "suspend_noirq", true);
	if (atcphy->keep2_aon)
		atcphy_keep2_d_lower(atcphy);
	return 0;
}

static int atcphy_resume_noirq(struct device *dev)
{
	struct apple_atcphy *atcphy = dev_get_drvdata(dev);

	atcphy_ps_probe(dev, "resume_noirq", false);
	if (atcphy->keep2_aon)
		atcphy_keep2_d_raise(atcphy);
	atcphy_pwrctl_probe(dev, "resume_noirq");
	return 0;
}

static const struct dev_pm_ops atcphy_pm_ops = {
	.prepare = atcphy_prepare,
	.complete = atcphy_complete,
	LATE_SYSTEM_SLEEP_PM_OPS(atcphy_suspend_late, atcphy_resume_early)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(atcphy_suspend_noirq, atcphy_resume_noirq)
};

static struct platform_driver atcphy_driver = {
	.driver = {
		.name = "phy-apple-atc",
		.of_match_table = atcphy_match,
		.pm = pm_sleep_ptr(&atcphy_pm_ops),
	},
	.probe = atcphy_probe,
};
module_platform_driver(atcphy_driver);

MODULE_AUTHOR("Sven Peter <sven@kernel.org>");
MODULE_DESCRIPTION("Apple Type-C PHY driver");
MODULE_LICENSE("GPL");
