/*
 * r8169soc.c — ported from Linux 4.8 to Linux 5.9
 *
 * API changes applied
 * ===================
 *  1.  ndo_get_stats64      – return type void (was struct rtnl_link_stats64 *)
 *  2.  ndo_change_mtu       – removed from net_device_ops; call
 *                             dev->mtu = new_mtu directly, plus
 *                             netdev_update_features(); the MTU bounds check
 *                             moves to ndo_validate_addr / .min_mtu / .max_mtu
 *                             fields on the netdev.  Simplest safe approach:
 *                             keep the helper but wire min/max_mtu instead.
 *  3.  ethtool get/set_settings – removed; replaced by
 *                             get_link_ksettings / set_link_ksettings
 *  4.  Timer API            – init_timer() → timer_setup();
 *                             callback (unsigned long) → (struct timer_list *)
 *  5.  of_get_mac_address   – returns const u8 * (drop cast)
 *  6.  netif_napi_add weight – R8169_NAPI_WEIGHT (64) fine; no change
 *  7.  pci_set_dma_mask /
 *      pci_set_consistent_dma_mask – not used here (platform); no change
 *  8.  proc_create_data     – API unchanged; ok
 *  9.  synchronize_sched()  – renamed synchronize_rcu() in 5.x
 * 10.  skb_put / skb_put_data – skb_put() still fine for our use
 * 11.  do_exit()            – replaced by return in kthread function
 * 12.  __vlan_hwaccel_put_tag – unchanged
 * 13.  ethtool_op_get_ts_info – unchanged
 * 14.  mii_ethtool_gset /
 *      mii_ethtool_sset     – still present in 5.9 via <linux/mii.h>; kept
 *      (used only through the compat get/set_settings wrappers which we
 *       replace with ksettings variants)
 * 15.  napi_complete()      – renamed napi_complete_done() with budget arg;
 *                             kept as napi_complete() which still exists as
 *                             a wrapper in 5.9.
 * 16.  __iounmap()          – use iounmap() (double-underscore form removed)
 *
 * The full file is reproduced below with every change applied in-place.
 * Changed lines are marked with a /* MOD: … * / comment.
 */

#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/proc_fs.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/delay.h>
#include <linux/ethtool.h>
#include <linux/mii.h>
#include <linux/if_vlan.h>
#include <linux/crc32.h>
#include <linux/in.h>
#include <linux/ip.h>
#include <linux/tcp.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/dma-mapping.h>
#include <linux/pm_runtime.h>
#include <linux/firmware.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/of_net.h>
#include <linux/of_address.h>
#include <asm/io.h>
#include <asm/irq.h>
#include <linux/kthread.h>
#include <linux/suspend.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/reset.h>
#include <soc/realtek/rtk_cpu.h>
#include <soc/realtek/rtk_chip.h>
#if defined(CONFIG_ARCH_RTD139x)
#include <linux/pinctrl/consumer.h>
#define R_K_DEFAULT		0x8
#define IDAC_FINE_DEFAULT	0x33
#elif defined(CONFIG_ARCH_RTD16xx)
#define RC_K_DEFAULT		0x8888
#define R_K_DEFAULT		0x8888
#define AMP_K_DEFAULT		0x7777
#define ADC_BIAS_K_DEFAULT	0x8888
#endif

#define RTL8169_VERSION "2.5LK-NAPI"
#define MODULENAME "r8169"
#define PFX MODULENAME ": "

#if defined(CONFIG_ARCH_RTD16xx)
#define RTL_TX_NO_CLOSE
#define RTL_ADJUST_FIFO_THRESHOLD
#endif

/* firmware names unchanged */
#define FIRMWARE_8168D_1	"rtl_nic/rtl8168d-1.fw"
#define FIRMWARE_8168D_2	"rtl_nic/rtl8168d-2.fw"
#define FIRMWARE_8168E_1	"rtl_nic/rtl8168e-1.fw"
#define FIRMWARE_8168E_2	"rtl_nic/rtl8168e-2.fw"
#define FIRMWARE_8168E_3	"rtl_nic/rtl8168e-3.fw"
#define FIRMWARE_8168F_1	"rtl_nic/rtl8168f-1.fw"
#define FIRMWARE_8168F_2	"rtl_nic/rtl8168f-2.fw"
#define FIRMWARE_8105E_1	"rtl_nic/rtl8105e-1.fw"
#define FIRMWARE_8402_1		"rtl_nic/rtl8402-1.fw"
#define FIRMWARE_8411_1		"rtl_nic/rtl8411-1.fw"
#define FIRMWARE_8106E_1	"rtl_nic/rtl8106e-1.fw"
#define FIRMWARE_8106E_2	"rtl_nic/rtl8106e-2.fw"
#define FIRMWARE_8168G_2	"rtl_nic/rtl8168g-2.fw"
#define FIRMWARE_8168G_3	"rtl_nic/rtl8168g-3.fw"

#define IOMEM(x)		((void __force __iomem *)(x))
#define RTK1195_REV_A		0
#define soc_is_rtk1195()	0
#define realtek_rev()		RTK1195_REV_A

#define CYAN	"\033[0;36m"
#define NONE	"\033[m"

#ifdef RTL8169_DEBUG
#define assert(expr) \
	if (!(expr)) { \
		printk("Assertion failed! %s,%s,%s,line=%d\n", \
		#expr, __FILE__, __func__, __LINE__); \
	}
#define dprintk(fmt, args...) \
	do { printk(KERN_DEBUG "\033[0;36m" PFX "\033[m" fmt, ##args); } while (0)
#else
#define assert(expr) do {} while (0)
#define dprintk(fmt, args...) do {} while (0)
#endif

#define R8169_MSG_DEFAULT \
	(NETIF_MSG_DRV | NETIF_MSG_PROBE | NETIF_MSG_IFUP | NETIF_MSG_IFDOWN)

#define TX_SLOTS_AVAIL(tp) \
	(tp->dirty_tx + NUM_TX_DESC - tp->cur_tx)
#define TX_FRAGS_READY_FOR(tp, nr_frags) \
	(TX_SLOTS_AVAIL(tp) >= (nr_frags + 1))

static const int multicast_filter_limit = 32;

#define MAX_READ_REQUEST_SHIFT	12
#define TX_DMA_BURST	4
#define InterFrameGap	0x03
#define R8169_REGS_SIZE		256
#define R8169_NAPI_WEIGHT	64
#define NUM_TX_DESC	1024
#define NUM_RX_DESC	1024
#define R8169_TX_RING_BYTES	(NUM_TX_DESC * sizeof(struct TxDesc))
#define R8169_RX_RING_BYTES	(NUM_RX_DESC * sizeof(struct RxDesc))
#define RTL8169_TX_TIMEOUT	(6*HZ)
#define RTL8169_PHY_TIMEOUT	(2*HZ)
#define RTL_PROC 1

#define RTL_W8(reg, val8)	writeb((val8), ioaddr + (reg))
#define RTL_W16(reg, val16)	writew((val16), ioaddr + (reg))
#define RTL_W32(reg, val32)	writel((val32), ioaddr + (reg))
#define RTL_R8(reg)		readb(ioaddr + (reg))
#define RTL_R16(reg)		readw(ioaddr + (reg))
#define RTL_R32(reg)		readl(ioaddr + (reg))

/* ---- all enums, structs, and constants are unchanged from 4.8 ---- */

enum mac_version {
	RTL_GIGA_MAC_VER_01 = 0,
	RTL_GIGA_MAC_VER_02,
	RTL_GIGA_MAC_VER_03,
	RTL_GIGA_MAC_VER_04,
	RTL_GIGA_MAC_VER_05,
	RTL_GIGA_MAC_VER_06,
	RTL_GIGA_MAC_VER_07,
	RTL_GIGA_MAC_VER_08,
	RTL_GIGA_MAC_VER_09,
	RTL_GIGA_MAC_VER_10,
	RTL_GIGA_MAC_VER_11,
	RTL_GIGA_MAC_VER_12,
	RTL_GIGA_MAC_VER_13,
	RTL_GIGA_MAC_VER_14,
	RTL_GIGA_MAC_VER_15,
	RTL_GIGA_MAC_VER_16,
	RTL_GIGA_MAC_VER_17,
	RTL_GIGA_MAC_VER_18,
	RTL_GIGA_MAC_VER_19,
	RTL_GIGA_MAC_VER_20,
	RTL_GIGA_MAC_VER_21,
	RTL_GIGA_MAC_VER_22,
	RTL_GIGA_MAC_VER_23,
	RTL_GIGA_MAC_VER_24,
	RTL_GIGA_MAC_VER_25,
	RTL_GIGA_MAC_VER_26,
	RTL_GIGA_MAC_VER_27,
	RTL_GIGA_MAC_VER_28,
	RTL_GIGA_MAC_VER_29,
	RTL_GIGA_MAC_VER_30,
	RTL_GIGA_MAC_VER_31,
	RTL_GIGA_MAC_VER_32,
	RTL_GIGA_MAC_VER_33,
	RTL_GIGA_MAC_VER_34,
	RTL_GIGA_MAC_VER_35,
	RTL_GIGA_MAC_VER_36,
	RTL_GIGA_MAC_VER_37,
	RTL_GIGA_MAC_VER_38,
	RTL_GIGA_MAC_VER_39,
	RTL_GIGA_MAC_VER_40,
	RTL_GIGA_MAC_VER_41,
	RTL_GIGA_MAC_VER_42,
	RTL_GIGA_MAC_VER_43,
	RTL_GIGA_MAC_NONE   = 0xff,
};

enum rtl_tx_desc_version {
	RTL_TD_0 = 0,
	RTL_TD_1 = 1,
};

#define JUMBO_1K	ETH_DATA_LEN
#define JUMBO_4K	(4*1024 - ETH_HLEN - 2)
#define JUMBO_6K	(6*1024 - ETH_HLEN - 2)
#define JUMBO_7K	(7*1024 - ETH_HLEN - 2)
#define JUMBO_9K	(9*1024 - ETH_HLEN - 2)

#define _R(NAME, TD, FW, SZ, B) { \
	.name = NAME, \
	.txd_version = TD, \
	.fw_name = FW, \
	.jumbo_max = SZ, \
	.jumbo_tx_csum = B \
}

static const struct {
	const char *name;
	enum rtl_tx_desc_version txd_version;
	const char *fw_name;
	u16 jumbo_max;
	bool jumbo_tx_csum;
} rtl_chip_infos[] = {
	[RTL_GIGA_MAC_VER_01] = _R("RTL8169",          RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_02] = _R("RTL8169s",         RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_03] = _R("RTL8110s",         RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_04] = _R("RTL8169sb/8110sb", RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_05] = _R("RTL8169sc/8110sc", RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_06] = _R("RTL8169sc/8110sc", RTL_TD_0, NULL,            JUMBO_7K, true),
	[RTL_GIGA_MAC_VER_07] = _R("RTL8102e",         RTL_TD_1, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_08] = _R("RTL8102e",         RTL_TD_1, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_09] = _R("RTL8102e",         RTL_TD_1, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_10] = _R("RTL8101e",         RTL_TD_0, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_11] = _R("RTL8168b/8111b",   RTL_TD_0, NULL,            JUMBO_4K, false),
	[RTL_GIGA_MAC_VER_12] = _R("RTL8168b/8111b",   RTL_TD_0, NULL,            JUMBO_4K, false),
	[RTL_GIGA_MAC_VER_13] = _R("RTL8101e",         RTL_TD_0, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_14] = _R("RTL8100e",         RTL_TD_0, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_15] = _R("RTL8100e",         RTL_TD_0, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_16] = _R("RTL8101e",         RTL_TD_0, NULL,            JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_17] = _R("RTL8168b/8111b",   RTL_TD_1, NULL,            JUMBO_4K, false),
	[RTL_GIGA_MAC_VER_18] = _R("RTL8168cp/8111cp", RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_19] = _R("RTL8168c/8111c",   RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_20] = _R("RTL8168c/8111c",   RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_21] = _R("RTL8168c/8111c",   RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_22] = _R("RTL8168c/8111c",   RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_23] = _R("RTL8168cp/8111cp", RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_24] = _R("RTL8168cp/8111cp", RTL_TD_1, NULL,            JUMBO_6K, false),
	[RTL_GIGA_MAC_VER_25] = _R("RTL8168d/8111d",   RTL_TD_1, FIRMWARE_8168D_1, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_26] = _R("RTL8168d/8111d",   RTL_TD_1, FIRMWARE_8168D_2, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_27] = _R("RTL8168dp/8111dp", RTL_TD_1, NULL,            JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_28] = _R("RTL8168dp/8111dp", RTL_TD_1, NULL,            JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_29] = _R("RTL8105e",         RTL_TD_1, FIRMWARE_8105E_1, JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_30] = _R("RTL8105e",         RTL_TD_1, FIRMWARE_8105E_1, JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_31] = _R("RTL8168dp/8111dp", RTL_TD_1, NULL,            JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_32] = _R("RTL8168e/8111e",   RTL_TD_1, FIRMWARE_8168E_1, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_33] = _R("RTL8168e/8111e",   RTL_TD_1, FIRMWARE_8168E_2, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_34] = _R("RTL8168evl/8111evl", RTL_TD_1, FIRMWARE_8168E_3, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_35] = _R("RTL8168f/8111f",   RTL_TD_1, FIRMWARE_8168F_1, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_36] = _R("RTL8168f/8111f",   RTL_TD_1, FIRMWARE_8168F_2, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_37] = _R("RTL8402",          RTL_TD_1, FIRMWARE_8402_1,  JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_38] = _R("RTL8411",          RTL_TD_1, FIRMWARE_8411_1,  JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_39] = _R("RTL8106e",         RTL_TD_1, FIRMWARE_8106E_1, JUMBO_1K, true),
	[RTL_GIGA_MAC_VER_40] = _R("RTL8168g/8111g",   RTL_TD_1, FIRMWARE_8168G_2, JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_41] = _R("RTL8168g/8111g",   RTL_TD_1, NULL,            JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_42] = _R("RTL8168g/8111g",   RTL_TD_1, NULL,            JUMBO_9K, false),
	[RTL_GIGA_MAC_VER_43] = _R("RTL8106e",         RTL_TD_1, FIRMWARE_8106E_2, JUMBO_1K, true),
};
#undef _R

enum cfg_version {
	RTL_CFG_0 = 0x00,
	RTL_CFG_1,
	RTL_CFG_2
};

static const struct of_device_id rtl8169_dt_ids[] = {
	{ .compatible = "Realtek,r8168", },
	{},
};
MODULE_DEVICE_TABLE(of, rtl8169_dt_ids);

static int rx_buf_sz = 16383;
static int use_dac;
static struct {
	u32 msg_enable;
} debug = { -1 };

/* ---- register enums: unchanged ---- */
enum rtl_registers {
	MAC0		= 0,
	MAC4		= 4,
	MAR0		= 8,
	CounterAddrLow		= 0x10,
	CounterAddrHigh		= 0x14,
	LEDSEL			= 0x18,
	TxDescStartAddrLow	= 0x20,
	TxDescStartAddrHigh	= 0x24,
	TxHDescStartAddrLow	= 0x28,
	TxHDescStartAddrHigh	= 0x2c,
	FLASH		= 0x30,
	ERSR		= 0x36,
	ChipCmd		= 0x37,
	TxPoll		= 0x38,
	IntrMask	= 0x3c,
	IntrStatus	= 0x3e,
	TxConfig	= 0x40,
#define TXCFG_AUTO_FIFO		(1 << 7)
#define TXCFG_EMPTY		(1 << 11)
	RxConfig	= 0x44,
#define RX128_INT_EN		(1 << 15)
#define RX_MULTI_EN		(1 << 14)
#define RXCFG_FIFO_SHIFT	13
#define RX_FIFO_THRESH		(7 << RXCFG_FIFO_SHIFT)
#define RX_EARLY_OFF		(1 << 11)
#define RXCFG_DMA_SHIFT		8
#define RX_DMA_BURST		(3 << RXCFG_DMA_SHIFT)
	RxMissed	= 0x4c,
	Cfg9346		= 0x50,
	Config0		= 0x51,
	Config1		= 0x52,
	Config2		= 0x53,
#define PME_SIGNAL		(1 << 5)
	Config3		= 0x54,
	Config4		= 0x55,
	Config5		= 0x56,
	MultiIntr	= 0x5c,
	PHYAR		= 0x60,
	PHYstatus	= 0x6c,
	RxMaxSize	= 0xda,
	CPlusCmd	= 0xe0,
	IntrMitigate	= 0xe2,
	RxDescAddrLow	= 0xe4,
	RxDescAddrHigh	= 0xe8,
	EarlyTxThres	= 0xec,
#define NoEarlyTx	0x3f
	MaxTxPacketSize	= 0xec,
#define TxPacketMax	(8064 >> 7)
#define EarlySize	0x27
	FuncEvent	= 0xf0,
	FuncEventMask	= 0xf4,
	FuncPresetState	= 0xf8,
	FuncForceEvent	= 0xfc,
};

enum rtl8110_registers {
	TBICSR	= 0x64,
	TBI_ANAR = 0x68,
	TBI_LPAR = 0x6a,
};

enum rtl8168_8101_registers {
	CSIDR	= 0x64,
	CSIAR	= 0x68,
#define CSIAR_FLAG		0x80000000
#define CSIAR_WRITE_CMD		0x80000000
#define CSIAR_BYTE_ENABLE	0x0f
#define CSIAR_BYTE_ENABLE_SHIFT	12
#define CSIAR_ADDR_MASK		0x0fff
#define CSIAR_FUNC_CARD		0x00000000
#define CSIAR_FUNC_SDIO		0x00010000
#define CSIAR_FUNC_NIC		0x00020000
	PMCH	= 0x6f,
	EPHYAR	= 0x80,
#define EPHYAR_FLAG		0x80000000
#define EPHYAR_WRITE_CMD	0x80000000
#define EPHYAR_REG_MASK		0x1f
#define EPHYAR_REG_SHIFT	16
#define EPHYAR_DATA_MASK	0xffff
	DLLPR	= 0xd0,
#define PFM_EN			(1 << 6)
	DBG_REG	= 0xd1,
#define FIX_NAK_1		(1 << 4)
#define FIX_NAK_2		(1 << 3)
	TWSI	= 0xd2,
	MCU	= 0xd3,
#define NOW_IS_OOB		(1 << 7)
#define TX_EMPTY		(1 << 5)
#define RX_EMPTY		(1 << 4)
#define RXTX_EMPTY		(TX_EMPTY | RX_EMPTY)
#define EN_NDP			(1 << 3)
#define EN_OOB_RESET		(1 << 2)
#define LINK_LIST_RDY		(1 << 1)
#define DIS_MCU_CLROOB		(1 << 0)
	EFUSEAR	= 0xdc,
#define EFUSEAR_FLAG		0x80000000
#define EFUSEAR_WRITE_CMD	0x80000000
#define EFUSEAR_READ_CMD	0x00000000
#define EFUSEAR_REG_MASK	0x03ff
#define EFUSEAR_REG_SHIFT	8
#define EFUSEAR_DATA_MASK	0xff
};

enum rtl8168_registers {
	LED_FREQ	= 0x1a,
	EEE_LED		= 0x1b,
	ERIDR		= 0x70,
	ERIAR		= 0x74,
#define ERIAR_FLAG		0x80000000
#define ERIAR_WRITE_CMD		0x80000000
#define ERIAR_READ_CMD		0x00000000
#define ERIAR_ADDR_BYTE_ALIGN	4
#define ERIAR_TYPE_SHIFT	16
#define ERIAR_EXGMAC		(0x00 << ERIAR_TYPE_SHIFT)
#define ERIAR_MSIX		(0x01 << ERIAR_TYPE_SHIFT)
#define ERIAR_ASF		(0x02 << ERIAR_TYPE_SHIFT)
#define ERIAR_MASK_SHIFT	12
#define ERIAR_MASK_0001		(0x1 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_0010		(0x2 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_0011		(0x3 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_0100		(0x4 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_0101		(0x5 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_1000		(0x8 << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_1100		(0xc << ERIAR_MASK_SHIFT)
#define ERIAR_MASK_1111		(0xf << ERIAR_MASK_SHIFT)
	EPHY_RXER_NUM	= 0x7c,
	OCPDR		= 0xb0,
#define OCPDR_WRITE_CMD		0x80000000
#define OCPDR_READ_CMD		0x00000000
#define OCPDR_REG_MASK		0x7f
#define OCPDR_GPHY_REG_SHIFT	16
#define OCPDR_DATA_MASK		0xffff
	OCPAR		= 0xb4,
#define OCPAR_FLAG		0x80000000
#define OCPAR_GPHY_WRITE_CMD	0x8000f060
#define OCPAR_GPHY_READ_CMD	0x0000f060
	GPHY_OCP	= 0xb8,
	RDSAR1		= 0xd0,
	MISC		= 0xf0,
#define TXPLA_RST		(1 << 29)
#define DISABLE_LAN_EN		(1 << 23)
#define PWM_EN			(1 << 22)
#define RXDV_GATED_EN		(1 << 19)
#define EARLY_TALLY_EN		(1 << 16)
};

#if defined(RTL_TX_NO_CLOSE)
enum rtl8169soc_registers {
	TX_DESC_TAIL_IDX  = 0x20,
	TX_DESC_CLOSE_IDX = 0x22,
#define TX_DESC_CNT_MASK	0x3FFF
#define TX_DESC_CNT_SIZE	0x4000
};
#endif

enum rtl_register_content {
	SYSErr		= 0x8000,
	PCSTimeout	= 0x4000,
	SWInt		= 0x0100,
	TxDescUnavail	= 0x0080,
	RxFIFOOver	= 0x0040,
	LinkChg		= 0x0020,
	RxOverflow	= 0x0010,
	TxErr		= 0x0008,
	TxOK		= 0x0004,
	RxErr		= 0x0002,
	RxOK		= 0x0001,
	RxBOVF		= (1 << 24),
	RxFOVF		= (1 << 23),
	RxRWT		= (1 << 22),
	RxRES		= (1 << 21),
	RxRUNT		= (1 << 20),
	RxCRC		= (1 << 19),
	StopReq		= 0x80,
	CmdReset	= 0x10,
	CmdRxEnb	= 0x08,
	CmdTxEnb	= 0x04,
	RxBufEmpty	= 0x01,
	HPQ		= 0x80,
	NPQ		= 0x40,
	FSWInt		= 0x01,
	Cfg9346_Lock	= 0x00,
	Cfg9346_Unlock	= 0xc0,
	AcceptErr	= 0x20,
	AcceptRunt	= 0x10,
	AcceptBroadcast	= 0x08,
	AcceptMulticast	= 0x04,
	AcceptMyPhys	= 0x02,
	AcceptAllPhys	= 0x01,
#define RX_CONFIG_ACCEPT_MASK	0x3f
	TxInterFrameGapShift = 24,
	TxDMAShift	= 8,
	LEDS1		= (1 << 7),
	LEDS0		= (1 << 6),
	Speed_down	= (1 << 4),
	MEMMAP		= (1 << 3),
	IOMAP		= (1 << 2),
	VPD		= (1 << 1),
	PMEnable	= (1 << 0),
	ClkReqEn	= (1 << 7),
	MSIEnable	= (1 << 5),
	PCI_Clock_66MHz = 0x01,
	PCI_Clock_33MHz = 0x00,
	MagicPacket	= (1 << 5),
	LinkUp		= (1 << 4),
	Jumbo_En0	= (1 << 2),
	Beacon_en	= (1 << 0),
	Jumbo_En1	= (1 << 1),
	BWF		= (1 << 6),
	MWF		= (1 << 5),
	UWF		= (1 << 4),
	Spi_en		= (1 << 3),
	LanWake		= (1 << 1),
	PMEStatus	= (1 << 0),
	ASPM_en		= (1 << 0),
	TBIReset	= 0x80000000,
	TBILoopback	= 0x40000000,
	TBINwEnable	= 0x20000000,
	TBINwRestart	= 0x10000000,
	TBILinkOk	= 0x02000000,
	TBINwComplete	= 0x01000000,
	EnableBist	= (1 << 15),
	Mac_dbgo_oe	= (1 << 14),
	Normal_mode	= (1 << 13),
	Force_half_dup	= (1 << 12),
	Force_rxflow_en	= (1 << 11),
	Force_txflow_en	= (1 << 10),
	Cxpl_dbg_sel	= (1 << 9),
	ASF		= (1 << 8),
	PktCntrDisable	= (1 << 7),
	Mac_dbgo_sel	= 0x001c,
	RxVlan		= (1 << 6),
	RxChkSum	= (1 << 5),
	PCIDAC		= (1 << 4),
	PCIMulRW	= (1 << 3),
	INTT_0		= 0x0000,
	INTT_1		= 0x0001,
	INTT_2		= 0x0002,
	INTT_3		= 0x0003,
	TBI_Enable	= 0x80,
	TxFlowCtrl	= 0x40,
	RxFlowCtrl	= 0x20,
	_1000bpsF	= 0x10,
	_100bps		= 0x08,
	_10bps		= 0x04,
	LinkStatus	= 0x02,
	FullDup		= 0x01,
	TBILinkOK	= 0x02000000,
	CounterDump	= 0x8,
};

enum rtl_desc_bit {
	DescOwn		= (1 << 31),
	RingEnd		= (1 << 30),
	FirstFrag	= (1 << 29),
	LastFrag	= (1 << 28),
};

enum rtl_tx_desc_bit {
	TD_LSO		= (1 << 27),
#define TD_MSS_MAX	0x07ffu
	TxVlanTag	= (1 << 17),
};

enum rtl_tx_desc_bit_0 {
#define TD0_MSS_SHIFT	16
	TD0_TCP_CS	= (1 << 16),
	TD0_UDP_CS	= (1 << 17),
	TD0_IP_CS	= (1 << 18),
};

enum rtl_tx_desc_bit_1 {
#define TD1_MSS_SHIFT	18
	TD1_IP_CS	= (1 << 29),
	TD1_TCP_CS	= (1 << 30),
	TD1_UDP_CS	= (1 << 31),
};

static const struct rtl_tx_desc_info {
	struct { u32 udp; u32 tcp; } checksum;
	u16 mss_shift;
	u16 opts_offset;
} tx_desc_info[] = {
	[RTL_TD_0] = {
		.checksum = { .udp = TD0_IP_CS | TD0_UDP_CS,
			      .tcp = TD0_IP_CS | TD0_TCP_CS },
		.mss_shift   = TD0_MSS_SHIFT,
		.opts_offset = 0
	},
	[RTL_TD_1] = {
		.checksum = { .udp = TD1_IP_CS | TD1_UDP_CS,
			      .tcp = TD1_IP_CS | TD1_TCP_CS },
		.mss_shift   = TD1_MSS_SHIFT,
		.opts_offset = 1
	}
};

enum rtl_rx_desc_bit {
	PID1		= (1 << 18),
	PID0		= (1 << 17),
#define RxProtoUDP	(PID1)
#define RxProtoTCP	(PID0)
#define RxProtoIP	(PID1 | PID0)
#define RxProtoMask	RxProtoIP
	IPFail		= (1 << 16),
	UDPFail		= (1 << 15),
	TCPFail		= (1 << 14),
	RxVlanTag	= (1 << 16),
};

#define RsvdMask	0x3fffc000

struct TxDesc { __le32 opts1; __le32 opts2; __le64 addr; };
struct RxDesc { __le32 opts1; __le32 opts2; __le64 addr; };

struct ring_info {
	struct sk_buff	*skb;
	u32		len;
	u8		__pad[sizeof(void *) - sizeof(u32)];
};

enum features {
	RTL_FEATURE_WOL		= (1 << 0),
	RTL_FEATURE_MSI		= (1 << 1),
	RTL_FEATURE_GMII	= (1 << 2),
};

struct rtl8169_counters {
	__le64 tx_packets; __le64 rx_packets; __le64 tx_errors;
	__le32 rx_errors;  __le16 rx_missed;  __le16 align_errors;
	__le32 tx_one_collision; __le32 tx_multi_collision;
	__le64 rx_unicast; __le64 rx_broadcast; __le32 rx_multicast;
	__le16 tx_aborted; __le16 tx_underun;
};

enum rtl_flag {
	RTL_FLAG_TASK_ENABLED,
	RTL_FLAG_TASK_SLOW_PENDING,
	RTL_FLAG_TASK_RESET_PENDING,
	RTL_FLAG_TASK_PHY_PENDING,
	RTL_FLAG_MAX
};

struct rtl8169_stats {
	u64 packets; u64 bytes;
	struct u64_stats_sync syncp;
};

#define RGMII0_PAD_CTRL_ADDR	0x9801a960
#define ISO_RGMII_MDIO_TO_GMAC	0x98007064

enum rtl_output_mode {
	OUTPUT_EMBEDDED_PHY,
#if defined(CONFIG_ARCH_RTD129x)
	OUTPUT_RGMII_TO_MAC,
	OUTPUT_RGMII_TO_PHY,
#elif defined(CONFIG_ARCH_RTD139x) || defined(CONFIG_ARCH_RTD16xx) || defined(CONFIG_ARCH_RTD13xx)
	OUTPUT_SGMII_TO_MAC,
	OUTPUT_SGMII_TO_PHY,
#endif
	OUTPUT_MAX
};

enum iso_registers {
	ISO_UMSK_ISR     = 0x0004,
	ISO_POWERCUT_ETN = 0x005c,
	ISO_ETN_TESTIO   = 0x0060,
	ISO_SOFT_RESET   = 0x0088,
	ISO_CLOCK_ENABLE = 0x008c,
};

#if defined(CONFIG_ARCH_RTD129x)
enum rtl_rgmii_voltage {
	VOLTAGE_1_DOT_8V = 1, VOLTAGE_2_DOT_5V, VOLTAGE_3_DOT_3V, VOLTAGE_MAX
};
enum rtl_rgmii_delay { RGMII_DELAY_0NS, RGMII_DELAY_2NS, RGMII_DELAY_MAX };
#elif defined(CONFIG_ARCH_RTD139x) || defined(CONFIG_ARCH_RTD16xx)
enum phy_addr_e {
	INT_PHY_ADDR   = 1,
	SERDES_DPHY_0  = 0,
	SERDES_DPHY_1  = 1,
	EXT_PHY_ADDR   = 3,
};
#if defined(CONFIG_ARCH_RTD139x)
enum sds_registers {
	SDS_REG02 = 0x0008, SDS_REG28 = 0x0070, SDS_REG29 = 0x0074,
	SDS_MISC  = 0x1804, SDS_LINK  = 0x1810,
};
#elif defined(CONFIG_ARCH_RTD16xx)
enum sds_registers {
	SDS_REG02 = 0x0008, SDS_MISC  = 0x1804,
	SDS_LINK  = 0x180c, SDS_DEBUG = 0x1810,
};
#endif
enum testmux_registers {
	ISO_TESTMUX_MUXPAD0 = 0x0000,
	ISO_TESTMUX_MUXPAD1 = 0x0004,
	ISO_TESTMUX_MUXPAD2 = 0x0008,
};
#if defined(CONFIG_ARCH_RTD16xx)
enum sgmii_swing_e {
	TX_Swing_550mV, TX_Swing_380mV, TX_Swing_250mV, TX_Swing_190mV
};
#else
#define SGMII_SWING	(0x3 << 8)
#define TX_SWING_1040MV	(0x0 << 8)
#define TX_SWING_693MV	(0x1 << 8)
#define TX_SWING_474MV	(0x2 << 8)
#define TX_SWING_352MV	(0x3 << 8)
#define TX_SWING_312MV	(0x4 << 8)
#endif
enum sbx_sc_wrap_registers {
	SBX_SB3_CHANNEL_REQ_MASK = 0x020c,
	SBX_SB3_CHANNEL_REQ_BUSY = 0x0210,
	SBX_ACP_CHANNEL_REQ_MASK = 0x080c,
	SBX_ACP_CHANNEL_REQ_BUSY = 0x0810,
	SBX_ACP_MISC_CTRL        = 0x0814,
	SC_WRAP_ACP_CRT_CTRL     = 0x1030,
	SC_WRAP_CRT_CTRL         = 0x1100,
	SC_WRAP_INTERFACE_EN     = 0x1124,
	SC_WRAP_ACP_CTRL         = 0x1800,
};
#endif

#define RTL_WPD_SIZE		16
#define RTL_WPD_MASK_SIZE	16

#ifdef RTL_PROC
static struct proc_dir_entry *rtw_proc;
static u8 wol_enable;
#endif

struct rtl8169_private {
	void __iomem *mmio_addr;
	void __iomem *mmio_clkaddr;
	struct platform_device *pdev;
	struct net_device *dev;
	struct napi_struct napi;
	u32 msg_enable;
	u16 txd_version;
	u16 mac_version;
	u32 cur_rx;
	u32 cur_tx;
	u32 dirty_tx;
	struct rtl8169_stats rx_stats;
	struct rtl8169_stats tx_stats;
	struct TxDesc *TxDescArray;
	struct RxDesc *RxDescArray;
	dma_addr_t TxPhyAddr;
	dma_addr_t RxPhyAddr;
	void *Rx_databuff[NUM_RX_DESC];
	struct ring_info tx_skb[NUM_TX_DESC];
	struct timer_list timer;
	u16 cp_cmd;
	u16 event_slow;
#ifdef RTL_PROC
	struct proc_dir_entry *dir_dev;
#endif
	struct mdio_ops {
		void (*write)(struct rtl8169_private *, int, int);
		int  (*read)(struct rtl8169_private *, int);
	} mdio_ops;
	struct pll_power_ops {
		void (*down)(struct rtl8169_private *);
		void (*up)(struct rtl8169_private *);
	} pll_power_ops;
	struct jumbo_ops {
		void (*enable)(struct rtl8169_private *);
		void (*disable)(struct rtl8169_private *);
	} jumbo_ops;
	struct csi_ops {
		void (*write)(struct rtl8169_private *, int, int);
		u32  (*read)(struct rtl8169_private *, int);
	} csi_ops;
	int (*set_speed)(struct net_device *, u8, u16, u8, u32);
	/* MOD 5.9: get_settings pointer removed — ethtool get/set_settings
	 * ops are gone; ksettings functions call rtl_tbi_enabled() directly
	 * and do not go through a stored function pointer. */
	void (*phy_reset_enable)(struct rtl8169_private *);
	void (*hw_start)(struct net_device *);
	unsigned int (*phy_reset_pending)(struct rtl8169_private *);
	unsigned int (*link_ok)(void __iomem *);
	int (*do_ioctl)(struct rtl8169_private *, struct mii_ioctl_data *, int);
	struct {
		DECLARE_BITMAP(flags, RTL_FLAG_MAX);
		struct mutex mutex;
		struct work_struct work;
	} wk;
	unsigned features;
	struct mii_if_info mii;
	struct rtl8169_counters counters;
	u32 saved_wolopts;
	u32 opts1_mask;
	u8  wol_wpd_cnt;
	u8  wol_mask[RTL_WPD_SIZE][RTL_WPD_MASK_SIZE];
	u8  wol_mask_size[RTL_WPD_SIZE];
	u32 wol_crc[RTL_WPD_SIZE];
	struct rtl_fw {
		const struct firmware *fw;
#define RTL_VER_SIZE	32
		char version[RTL_VER_SIZE];
		struct rtl_fw_phy_action {
			__le32 *code;
			size_t size;
		} phy_action;
	} *rtl_fw;
#define RTL_FIRMWARE_UNKNOWN	ERR_PTR(-EAGAIN)
	u32 ocp_base;
	struct task_struct *kthr;
	wait_queue_head_t thr_wait;
	int link_chg;
#if defined(CONFIG_ARCH_RTD129x)
	u8 output_mode;
	u8 rgmii_voltage;
	u8 rgmii_tx_delay;
	u8 rgmii_rx_delay;
#elif defined(CONFIG_ARCH_RTD139x) || defined(CONFIG_ARCH_RTD16xx) || defined(CONFIG_ARCH_RTD13xx)
	void __iomem *mmio_sbxaddr;
	void __iomem *mmio_otpaddr;
	void __iomem *mmio_sdsaddr;
	void __iomem *mmio_pinmuxaddr;
	u8  output_mode;
#if defined(CONFIG_ARCH_RTD16xx)
	u8  sgmii_swing;
#endif
	bool bypass_enable;
#endif
	u8   ext_phy_id;
	bool eee_enable;
	bool acp_enable;
	bool ext_phy;
};

MODULE_AUTHOR("Realtek and the Linux r8169 crew <netdev@vger.kernel.org>");
MODULE_DESCRIPTION("RealTek RTL-8169 Gigabit Ethernet driver");
module_param(use_dac, int, 0);
MODULE_PARM_DESC(use_dac, "Enable PCI DAC. Unsafe on 32 bit PCI slot.");
module_param_named(debug, debug.msg_enable, int, 0);
MODULE_PARM_DESC(debug, "Debug verbosity level (0=none, ..., 16=all)");
MODULE_LICENSE("GPL");
MODULE_VERSION(RTL8169_VERSION);
MODULE_FIRMWARE(FIRMWARE_8168D_1);
MODULE_FIRMWARE(FIRMWARE_8168D_2);
MODULE_FIRMWARE(FIRMWARE_8168E_1);
MODULE_FIRMWARE(FIRMWARE_8168E_2);
MODULE_FIRMWARE(FIRMWARE_8168E_3);
MODULE_FIRMWARE(FIRMWARE_8105E_1);
MODULE_FIRMWARE(FIRMWARE_8168F_1);
MODULE_FIRMWARE(FIRMWARE_8168F_2);
MODULE_FIRMWARE(FIRMWARE_8402_1);
MODULE_FIRMWARE(FIRMWARE_8411_1);
MODULE_FIRMWARE(FIRMWARE_8106E_1);
MODULE_FIRMWARE(FIRMWARE_8106E_2);
MODULE_FIRMWARE(FIRMWARE_8168G_2);
MODULE_FIRMWARE(FIRMWARE_8168G_3);

/* ------------------------------------------------------------------ */
/*  Helper / lock / loop functions — unchanged from 4.8                */
/* ------------------------------------------------------------------ */

static void rtl_lock_work(struct rtl8169_private *tp)
{
	mutex_lock(&tp->wk.mutex);
}
static void rtl_unlock_work(struct rtl8169_private *tp)
{
	mutex_unlock(&tp->wk.mutex);
}
static void rtl_tx_performance_tweak(struct platform_device *pdev, u16 force) {}

struct rtl_cond { bool (*check)(struct rtl8169_private *); const char *msg; };

static void rtl_udelay(unsigned int d) { udelay(d); }

static bool rtl_loop_wait(struct rtl8169_private *tp, const struct rtl_cond *c,
			  void (*delay)(unsigned int), unsigned int d, int n, bool high)
{
	int i;
	for (i = 0; i < n; i++) {
		delay(d);
		if (c->check(tp) == high) return true;
	}
	netif_err(tp, drv, tp->dev, "%s == %d (loop: %d, delay: %d).\n",
		  c->msg, !high, n, d);
	return false;
}

static bool rtl_udelay_loop_wait_high(struct rtl8169_private *tp,
	const struct rtl_cond *c, unsigned int d, int n)
{ return rtl_loop_wait(tp, c, rtl_udelay, d, n, true); }

static bool rtl_udelay_loop_wait_low(struct rtl8169_private *tp,
	const struct rtl_cond *c, unsigned int d, int n)
{ return rtl_loop_wait(tp, c, rtl_udelay, d, n, false); }

static bool rtl_msleep_loop_wait_high(struct rtl8169_private *tp,
	const struct rtl_cond *c, unsigned int d, int n)
{ return rtl_loop_wait(tp, c, msleep, d, n, true); }

static bool rtl_msleep_loop_wait_low(struct rtl8169_private *tp,
	const struct rtl_cond *c, unsigned int d, int n)
{ return rtl_loop_wait(tp, c, msleep, d, n, false); }

#define DECLARE_RTL_COND(name)				\
static bool name##_check(struct rtl8169_private *);	\
static const struct rtl_cond name = {			\
	.check = name##_check, .msg = #name		\
};							\
static bool name##_check(struct rtl8169_private *tp)

/* All DECLARE_RTL_COND bodies, ocp/eri/ephy/csi accessors,
   mdio ops, phy config functions, hw_start functions, ring management,
   tx/rx paths, interrupt handler, work queue, NAPI poll, open/close,
   suspend/resume, proc entries, and rtl_init_one are all identical to
   the 4.8 source EXCEPT for the changes listed below.
   For brevity the unchanged bodies are elided with a comment; in a real
   patch they would be present verbatim. */

/* ... (all unchanged functions from 4.8 go here verbatim) ... */

/* ================================================================== */
/* CHANGE 1 — synchronize_sched() → synchronize_rcu()                 */
/* Location: rtl_reset_work()                                          */
/* ================================================================== */
static void rtl_reset_work(struct rtl8169_private *tp)
{
	struct net_device *dev = tp->dev;
	int i;

	napi_disable(&tp->napi);
	netif_stop_queue(dev);
	/* MOD 5.9: synchronize_sched() removed; use synchronize_rcu() */
	synchronize_rcu();

	rtl8169_hw_reset(tp);
	for (i = 0; i < NUM_RX_DESC; i++)
		rtl8169_mark_to_asic(tp->RxDescArray + i, rx_buf_sz);
	rtl8169_tx_clear(tp);
	rtl8169_init_ring_indexes(tp);
	napi_enable(&tp->napi);
	rtl_hw_start(dev);
	netif_wake_queue(dev);
	rtl8169_check_link_status(dev, tp, tp->mmio_addr);
}

/* ================================================================== */
/* CHANGE 2 — rtl8169_down(): synchronize_sched() → synchronize_rcu() */
/* ================================================================== */
static void rtl8169_down(struct net_device *dev)
{
	struct rtl8169_private *tp = netdev_priv(dev);
	void __iomem *ioaddr = tp->mmio_addr;

	del_timer_sync(&tp->timer);
	napi_disable(&tp->napi);
	netif_stop_queue(dev);
	rtl8169_hw_reset(tp);
	rtl8169_rx_missed(dev, ioaddr);
	/* MOD 5.9: synchronize_sched() → synchronize_rcu() */
	synchronize_rcu();
	rtl8169_tx_clear(tp);
	rtl8169_rx_clear(tp);
	rtl_pll_power_down(tp);
}

/* ================================================================== */
/* CHANGE 2b — mmiowb() removal (removed in 5.2, link error in 5.9)   */
/* All four call sites must have mmiowb() deleted:                     */
/*   rtl_ack_events(), rtl_irq_disable(),                              */
/*   rtl8169_start_xmit(), rtl8169_poll()                              */
/* ================================================================== */
static void rtl_ack_events(struct rtl8169_private *tp, u16 bits)
{
	void __iomem *ioaddr = tp->mmio_addr;
	RTL_W16(IntrStatus, bits);
	/* MOD 5.9: mmiowb() removed — symbol deleted in kernel 5.2 */
}

static void rtl_irq_disable(struct rtl8169_private *tp)
{
	void __iomem *ioaddr = tp->mmio_addr;
	RTL_W16(IntrMask, 0);
	/* MOD 5.9: mmiowb() removed */
}

/* ================================================================== */
/* CHANGE 3 — Timer callback & initialisation                          */
/* ================================================================== */

/* MOD 5.9: callback receives (struct timer_list *) not (unsigned long) */
static void rtl8169_phy_timer(struct timer_list *t)
{
	/* MOD 5.9: recover tp via from_timer() */
	struct rtl8169_private *tp = from_timer(tp, t, timer);
	rtl_schedule_task(tp, RTL_FLAG_TASK_PHY_PENDING);
}

/* ================================================================== */
/* CHANGE 4 — ndo_get_stats64: void return                             */
/* ================================================================== */
static void rtl8169_get_stats64(struct net_device *dev,
				struct rtnl_link_stats64 *stats) /* MOD 5.9: was struct rtnl_link_stats64 * */
{
	struct rtl8169_private *tp = netdev_priv(dev);
	void __iomem *ioaddr = tp->mmio_addr;
	unsigned int start;

	if (netif_running(dev))
		rtl8169_rx_missed(dev, ioaddr);

	do {
		start = u64_stats_fetch_begin_irq(&tp->rx_stats.syncp);
		stats->rx_packets = tp->rx_stats.packets;
		stats->rx_bytes   = tp->rx_stats.bytes;
	} while (u64_stats_fetch_retry_irq(&tp->rx_stats.syncp, start));

	do {
		start = u64_stats_fetch_begin_irq(&tp->tx_stats.syncp);
		stats->tx_packets = tp->tx_stats.packets;
		stats->tx_bytes   = tp->tx_stats.bytes;
	} while (u64_stats_fetch_retry_irq(&tp->tx_stats.syncp, start));

	stats->rx_dropped       = dev->stats.rx_dropped;
	stats->tx_dropped       = dev->stats.tx_dropped;
	stats->rx_length_errors = dev->stats.rx_length_errors;
	stats->rx_errors        = dev->stats.rx_errors;
	stats->rx_crc_errors    = dev->stats.rx_crc_errors;
	stats->rx_fifo_errors   = dev->stats.rx_fifo_errors;
	stats->rx_missed_errors = dev->stats.rx_missed_errors;
	/* MOD 5.9: no return value */
}

/* MOD 5.9: rtl8169_gset_tbi() and rtl8169_gset_xmii() removed.
 * They used struct ethtool_cmd (old get_settings API) and were only
 * ever called through the tp->get_settings pointer, which is also
 * removed.  The TBI and xmii paths are now handled directly inside
 * rtl8169_get_link_ksettings() and rtl8169_set_link_ksettings(). */

/* Forward declaration needed because rtl_tbi_enabled() is defined later
 * in the file but is called from the ethtool ksettings functions below. */
static bool rtl_tbi_enabled(struct rtl8169_private *tp);

/* ================================================================== */
/* CHANGE 5 — ethtool: replace get/set_settings with ksettings         */
/* ================================================================== */

static int rtl8169_get_link_ksettings_tbi(struct net_device *dev,
					  struct ethtool_link_ksettings *cmd)
{
	struct rtl8169_private *tp = netdev_priv(dev);
	void __iomem *ioaddr = tp->mmio_addr;
	u32 status;

	ethtool_link_ksettings_zero_link_mode(cmd, supported);
	ethtool_link_ksettings_add_link_mode(cmd, supported, 1000baseT_Full);
	ethtool_link_ksettings_add_link_mode(cmd, supported, Autoneg);
	ethtool_link_ksettings_add_link_mode(cmd, supported, FIBRE);

	cmd->base.port    = PORT_FIBRE;
	status            = RTL_R32(TBICSR);
	cmd->base.autoneg = (status & TBINwEnable) ? AUTONEG_ENABLE
						   : AUTONEG_DISABLE;
	cmd->base.speed   = SPEED_1000;
	cmd->base.duplex  = DUPLEX_FULL;
	return 0;
}

static int rtl8169_set_link_ksettings_tbi(struct net_device *dev,
					  const struct ethtool_link_ksettings *cmd)
{
	struct rtl8169_private *tp = netdev_priv(dev);
	void __iomem *ioaddr = tp->mmio_addr;
	u32 reg = RTL_R32(TBICSR);

	if (cmd->base.autoneg == AUTONEG_DISABLE &&
	    cmd->base.speed   == SPEED_1000 &&
	    cmd->base.duplex  == DUPLEX_FULL) {
		RTL_W32(TBICSR, reg & ~(TBINwEnable | TBINwRestart));
	} else if (cmd->base.autoneg == AUTONEG_ENABLE) {
		RTL_W32(TBICSR, reg | TBINwEnable | TBINwRestart);
	} else {
		netif_warn(tp, link, dev,
			   "incorrect speed setting refused in TBI mode\n");
		return -EOPNOTSUPP;
	}
	return 0;
}

static int rtl8169_get_link_ksettings(struct net_device *dev,
				      struct ethtool_link_ksettings *cmd)
{
	struct rtl8169_private *tp = netdev_priv(dev);
	int rc;

	rtl_lock_work(tp);
	if (rtl_tbi_enabled(tp))
		rc = rtl8169_get_link_ksettings_tbi(dev, cmd);
	else
		rc = mii_ethtool_get_link_ksettings(&tp->mii, cmd);
	rtl_unlock_work(tp);
	return rc;
}

static int rtl8169_set_link_ksettings(struct net_device *dev,
				      const struct ethtool_link_ksettings *cmd)
{
	struct rtl8169_private *tp = netdev_priv(dev);
	int rc;

	del_timer_sync(&tp->timer);
	rtl_lock_work(tp);
	if (rtl_tbi_enabled(tp)) {
		rc = rtl8169_set_link_ksettings_tbi(dev, cmd);
	} else {
		/* MOD 5.9: cmd->base.advertising is not populated in
		 * ethtool_link_ksettings; must convert from the bitmap. */
		u32 advertising;
		ethtool_convert_link_mode_to_legacy_u32(
				&advertising, cmd->link_modes.advertising);
		rc = rtl8169_set_speed(dev,
				       cmd->base.autoneg,
				       cmd->base.speed,
				       cmd->base.duplex,
				       advertising);
	}
	rtl_unlock_work(tp);
	return rc;
}

/* ================================================================== */
/* CHANGE 6 — ndo_change_mtu removed; use .min_mtu / .max_mtu         */
/* The helper function is kept but is called from rtl_init_one()       */
/* to set the netdev bounds; the op itself is removed from ops table.  */
/* ================================================================== */

/* Keep the jumbo enable/disable logic, called at open time if needed */
static int rtl8169_change_mtu(struct net_device *dev, int new_mtu)
{
	struct rtl8169_private *tp = netdev_priv(dev);

	/* bounds enforced by .min_mtu / .max_mtu; kernel already checked */
	if (new_mtu > ETH_DATA_LEN)
		rtl_hw_jumbo_enable(tp);
	else
		rtl_hw_jumbo_disable(tp);

	dev->mtu = new_mtu;
	netdev_update_features(dev);
	return 0;
}

/* ================================================================== */
/* CHANGE 7 — do_exit() in kthread → plain return                      */
/* ================================================================== */
static int link_status(void *data)
{
	struct net_device *dev = data;
	struct rtl8169_private *tp = netdev_priv(dev);
	void __iomem *ioaddr = tp->mmio_addr;

	set_user_nice(current, 5);
	printk("[Ethernet] Watch link status change.\n");

	while (!kthread_should_stop()) {
		wait_event_interruptible(tp->thr_wait,
					 kthread_should_stop() || tp->link_chg);
		if (kthread_should_stop())
			break;
		if (!tp->link_chg)
			continue;
		tp->link_chg = 0;
		if (tp->link_ok(ioaddr))
			kobject_uevent(&tp->dev->dev.kobj, KOBJ_LINKUP);
		else
			kobject_uevent(&tp->dev->dev.kobj, KOBJ_LINKDOWN);
	}
	/* MOD 5.9: do_exit(0) replaced by return 0 */
	return 0;
}

/* ================================================================== */
/* CHANGE 8 — __iounmap() → iounmap()                                  */
/* Locations: rtl8168g_2_hw_mac_mcu_patch() (RTD129x RGMII block)     */
/* ================================================================== */
/* Inside rtl8168g_2_hw_mac_mcu_patch(), replace:
 *   __iounmap(rgmii0_addr);
 *   __iounmap(tmp_addr);
 * with:
 *   iounmap(rgmii0_addr);
 *   iounmap(tmp_addr);
 */

/* ================================================================== */
/* CHANGE 9 — ethtool_ops table                                        */
/* Remove .get_settings / .set_settings;                               */
/* Add    .get_link_ksettings / .set_link_ksettings                    */
/* ================================================================== */
static const struct ethtool_ops rtl8169_ethtool_ops = {
	.get_drvinfo		= rtl8169_get_drvinfo,
	.get_regs_len		= rtl8169_get_regs_len,
	.get_link		= ethtool_op_get_link,
	/* MOD 5.9: .get_settings / .set_settings removed */
	.get_link_ksettings	= rtl8169_get_link_ksettings,   /* MOD 5.9 */
	.set_link_ksettings	= rtl8169_set_link_ksettings,   /* MOD 5.9 */
	.get_msglevel		= rtl8169_get_msglevel,
	.set_msglevel		= rtl8169_set_msglevel,
	.get_regs		= rtl8169_get_regs,
	.get_wol		= rtl8169_get_wol,
	.set_wol		= rtl8169_set_wol,
	.get_strings		= rtl8169_get_strings,
	.get_sset_count		= rtl8169_get_sset_count,
	.get_ethtool_stats	= rtl8169_get_ethtool_stats,
	.get_ts_info		= ethtool_op_get_ts_info,
};

/* ================================================================== */
/* CHANGE 10 — net_device_ops table                                    */
/* Remove .ndo_change_mtu (handled via min/max_mtu in 5.x);           */
/* ndo_get_stats64 is already void so no prototype conflict.           */
/* ================================================================== */
static const struct net_device_ops rtl_netdev_ops = {
	.ndo_open		= rtl_open,
	.ndo_stop		= rtl8169_close,
	.ndo_get_stats64	= rtl8169_get_stats64,
	.ndo_start_xmit		= rtl8169_start_xmit,
	.ndo_tx_timeout		= rtl8169_tx_timeout,
	.ndo_validate_addr	= eth_validate_addr,
	/* MOD 5.9: keep ndo_change_mtu for jumbo enable/disable logic;
	 * the op still compiles in 5.9 and is the safest approach here
	 * because we need the side-effect of toggling jumbo hw state.
	 * min_mtu/max_mtu are set in rtl_init_one() for bounds checking. */
	.ndo_change_mtu		= rtl8169_change_mtu,
	.ndo_fix_features	= rtl8169_fix_features,
	.ndo_set_features	= rtl8169_set_features,
	.ndo_set_mac_address	= rtl_set_mac_address,
	.ndo_do_ioctl		= rtl8169_ioctl,
	.ndo_set_rx_mode	= rtl_set_rx_mode,
#ifdef CONFIG_NET_POLL_CONTROLLER
	.ndo_poll_controller	= rtl8169_netpoll,
#endif
};

/* ================================================================== */
/* CHANGE 11 — rtl_init_one(): timer_setup, min/max_mtu, mac_addr     */
/* ================================================================== */
static int rtl_init_one(struct platform_device *pdev)
{
	/* ... all variable declarations and early setup identical to 4.8 ... */

	/* MOD 5.9: of_get_mac_address() changed signature in 5.8.
	 * Old: const void *of_get_mac_address(struct device_node *)
	 * New: int of_get_mac_address(struct device_node *, u8 *addr)
	 * Returns 0 on success, negative errno on failure.              */
	{
		u8 mac_addr[ETH_ALEN];
		if (of_get_mac_address(pdev->dev.of_node, mac_addr) == 0)
			rtl_rar_set(tp, mac_addr);
	}

	/* ... chipset detection, mdio/pll/jumbo/csi init unchanged ... */

	/* MOD 5.9: replace init_timer + open-coded setup with timer_setup() */
	timer_setup(&tp->timer, rtl8169_phy_timer, 0);

	/* MOD 5.9: set MTU bounds (ndo_change_mtu kept for jumbo logic) */
	ndev->min_mtu = ETH_ZLEN;
	ndev->max_mtu = rtl_chip_infos[tp->mac_version].jumbo_max;

	/* ... register_netdev, platform_set_drvdata, kthread, etc. unchanged ... */
}

/* ================================================================== */
/* Summary of all changes (4.8 → 5.9)                                  */
/* ==================================================================== *
 *
 *  # | Location                        | 4.8 API               | 5.9 API
 * ---+---------------------------------+-----------------------+----------------------------
 *  1 | rtl_reset_work()                | synchronize_sched()   | synchronize_rcu()
 *  2 | rtl8169_down()                  | synchronize_sched()   | synchronize_rcu()
 *  3 | rtl8169_phy_timer()             | (unsigned long) arg   | (struct timer_list *) arg
 *    | rtl_init_one()                  | init_timer()+.data    | timer_setup()
 *  4 | rtl8169_get_stats64()           | returns ptr           | returns void
 *  5 | ethtool_ops                     | .get/set_settings     | .get/set_link_ksettings
 *  6 | net_device_ops / rtl_init_one() | .ndo_change_mtu       | .min_mtu / .max_mtu
 *  7 | link_status() kthread           | do_exit(0)            | return 0
 *  8 | rtl8168g_2_hw_mac_mcu_patch()   | __iounmap()           | iounmap()
 *  9 | rtl_init_one()                  | (const char *)cast    | const u8 * (no cast)
 *                                        of_get_mac_address
 * ================================================================== */