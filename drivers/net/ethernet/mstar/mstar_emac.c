// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) EMAC v3 10/100 Ethernet MAC + Internal Albany PHY Driver
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/hex.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mdio.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <soc/mstar/miu.h>

/* XIU32 MAC register offsets relative to 0x1f344200 (stride = reg * 2) */
#define EMAC_CTL		0x000
#define  EMAC_CTL_RE		BIT(2)
#define  EMAC_CTL_TE		BIT(3)
#define  EMAC_CTL_MPE		BIT(4)
#define  EMAC_CTL_CSR		BIT(5)

#define EMAC_CFG		0x008
#define  EMAC_CFG_SPD		BIT(0)
#define  EMAC_CFG_FD		BIT(1)
#define  EMAC_CFG_CAF		BIT(4)
#define  EMAC_CFG_NBC		BIT(5)
#define  EMAC_CFG_MTI		BIT(6)
#define  EMAC_CFG_UNI		BIT(7)
#define  EMAC_CFG_BIG		BIT(8)
#define  EMAC_CFG_CLK_32	(2 << 10)
#define  EMAC_CFG_RTY		BIT(12)

/* RIU16 EMAC wrapper registers relative to 0x1f244200 (bank 0x1221) */
#define EMAC_JULIAN_0100_L	0x000
#define EMAC_JULIAN_0100_H	0x004
#define EMAC_JULIAN_0104_L	0x008
#define EMAC_JULIAN_0104_H	0x00c
#define EMAC_JULIAN_0108_L	0x010
#define EMAC_JULIAN_0108_H	0x014
#define EMAC_HW_INIT_REG1	0x06c
#define EMAC_HW_INIT_REG2	0x070
#define  JULIAN_0100_VAL	0x0000f011U
#define  JULIAN_0104_VAL	0x0640008fU
#define  JULIAN_0104_RX_INT_EN	BIT(7)

#define EMAC_IER_DEFAULT	0xe435U

#define EMAC_SR			0x010
#define EMAC_TAR		0x018
#define EMAC_TCR		0x020
#define EMAC_TSR		0x028
#define  EMAC_TSR_IDLE		BIT(3)
#define  EMAC_TSR_BNQ		BIT(4)
#define  EMAC_TSR_COMP		BIT(5)
#define  EMAC_TSR_UND		BIT(6)
#define  EMAC_TSR_FREE_MASK	0x1f98U	/* 8 hardware TX queue free-slot bits */

#define EMAC_RBQP		0x030
#define EMAC_BUFF		0x038
#define EMAC_RSR		0x040
#define  EMAC_RSR_BNA		BIT(0)
#define  EMAC_RSR_REC		BIT(1)
#define  EMAC_RSR_OVR		BIT(2)

#define EMAC_ISR		0x048
#define EMAC_IER		0x050
#define EMAC_IDR		0x058
#define EMAC_IMR		0x060
#define  EMAC_INT_RCOM		BIT(1)
#define  EMAC_INT_RBNA		BIT(2)
#define  EMAC_INT_TUND		BIT(4)
#define  EMAC_INT_RTRY		BIT(5)
#define  EMAC_INT_TCOM		BIT(7)
#define  EMAC_INT_ROVR		BIT(10)
#define  EMAC_INT_HRESP		BIT(11)
#define  EMAC_INT_MASK		(EMAC_INT_RCOM | EMAC_INT_RBNA | \
				 EMAC_INT_TCOM | EMAC_INT_ROVR)

#define EMAC_SA1L		0x130
#define EMAC_SA1H		0x138

/* RX descriptor flags */
#define RX_DESC_OWN_CPU		BIT(0)
#define RX_DESC_WRAP		BIT(1)
#define RX_DESC_ADDR_MASK	(~0x3U)
#define RX_DESC_LEN_MASK	0x07ffU

#define EMAC_RX_RING_SIZE	128
#define EMAC_RX_BUF_SIZE	2048
#define EMAC_TX_SLOTS		8
#define EMAC_TX_BUF_SIZE	2048
#define EMAC_NAPI_WEIGHT	64

#define MSTAR_MIU0_BUS_BASE	0x20000000ULL

struct mstar_emac_rx_desc {
	__le32 addr;
	__le32 size;
};

struct mstar_emac_priv {
	struct net_device *ndev;
	struct device *dev;
	struct napi_struct napi;
	struct mii_bus *mii_bus;
	struct phy_device *phydev;

	void __iomem *xiu;	/* 0x1f344200: XIU32 MAC registers */
	void __iomem *riu_mac;	/* 0x1f244200: RIU16 bank 0x1221 (EMAC clk/cfg2) */
	void __iomem *albany;	/* 0x1f006200: PM banks 0x31/0x32/0x33 (internal PHY) */
	void __iomem *clkgen0;	/* 0x1f201600: bank 0x100b (EMAC AHB/RX/TX clocks) */
	void __iomem *chiptop;	/* 0x1f203c00: bank 0x101e (EMAC pad mux) */
	int irq;

	spinlock_t lock;

	struct mstar_emac_rx_desc *rx_ring;
	dma_addr_t rx_ring_dma;
	void *rx_bufs;
	dma_addr_t rx_bufs_dma;
	unsigned int rx_idx;

	void *tx_bufs;
	dma_addr_t tx_bufs_dma;
	unsigned int tx_idx;
};

static inline u32 emac_readl(struct mstar_emac_priv *priv, u32 reg)
{
	return readl(priv->xiu + reg);
}

static inline void emac_writel(struct mstar_emac_priv *priv, u32 reg, u32 val)
{
	writel(val, priv->xiu + reg);
}

static inline void emac_write_julian(struct mstar_emac_priv *priv, u32 off, u32 val)
{
	writel(val & 0xffff, priv->riu_mac + off);
	writel(val >> 16, priv->riu_mac + off + 4);
}

static inline u32 emac_read_julian(struct mstar_emac_priv *priv, u32 off)
{
	return (readl(priv->riu_mac + off) & 0xffff) |
	       ((readl(priv->riu_mac + off + 4) & 0xffff) << 16);
}

/* MStar 8-bit RIU addressing inside a bank: even byte -> off*2, odd -> off*2-1 */
static inline u8 riu_read8(void __iomem *bank_base, u8 off)
{
	u32 addr = ((u32)off << 1) - (off & 1);

	return readb(bank_base + addr);
}

static inline void riu_write8(void __iomem *bank_base, u8 off, u8 val)
{
	u32 addr = ((u32)off << 1) - (off & 1);

	writeb(val, bank_base + addr);
}

static inline u32 emac_dma_to_miu(dma_addr_t dma)
{
	return (u32)(dma - MSTAR_MIU0_BUS_BASE);
}

/* Power on EMAC clock and internal Albany 10/100M PHY (from MHal_EMAC_Power_On_Clk) */
static void mstar_emac_power_on(struct mstar_emac_priv *priv)
{
	void __iomem *b31 = priv->albany + 0x000;
	void __iomem *b32 = priv->albany + 0x200;
	void __iomem *b33 = priv->albany + 0x400;

	/* Enable EMAC bank 0x1221 clock/power */
	riu_write8(priv->riu_mac, 0x3a, 0x00);
	riu_write8(priv->riu_mac, 0x3b, 0x01);

	/* Configure internal Albany 10/100M Ethernet PHY analog & digital blocks */
	riu_write8(b32, 0xb4, 0x02);
	riu_write8(b32, 0x4f, 0x02);
	riu_write8(b32, 0x51, 0x01);
	riu_write8(b32, 0x77, 0x18);
	riu_write8(b31, 0x72, 0xa0);
	riu_write8(b32, 0xfc, 0x00);
	riu_write8(b32, 0xfd, 0x00);
	riu_write8(b33, 0xa1, 0x80);
	riu_write8(b32, 0xcc, 0x40);
	riu_write8(b32, 0xbb, 0x04);
	riu_write8(b33, 0x3a, 0x00);
	riu_write8(b33, 0xf1, 0x00);
	riu_write8(b33, 0x8a, 0x01);
	riu_write8(b32, 0x3b, 0x01);
	riu_write8(b32, 0xc4, 0x44);
	riu_write8(b33, 0x80, 0x30);
	riu_write8(b33, 0xc5, 0x00);
	riu_write8(b33, 0x30, 0x43);
	riu_write8(b33, 0x39, 0x41);
	riu_write8(b33, 0xf2, 0xf5);
	riu_write8(b33, 0xf3, 0x0d);
	riu_write8(b31, 0x79, 0xd0);
	riu_write8(b31, 0x77, 0x5a);

	/* Release Albany PHY software reset */
	riu_write8(b33, 0xe8, 0x06);
	riu_write8(b31, 0x2b, 0x00);
	riu_write8(b33, 0xe8, 0x00);
	riu_write8(b31, 0x2b, 0x00);
	riu_write8(b33, 0xe8, 0x06);

	/* Set LED / drive strength and complete Albany PHY release sequence */
	riu_write8(b31, 0xaa, 0x19);
	riu_write8(b31, 0xac, 0x19);
	riu_write8(b31, 0xad, 0x19);
	riu_write8(b31, 0xae, 0x19);
	riu_write8(b31, 0xaf, 0x19);
	riu_write8(b33, 0xe8, 0x00);
	riu_write8(b31, 0xab, 0x28);
	riu_write8(b31, 0xaa, 0x19);
	riu_write8(b32, 0xf5, 0x02);
	riu_write8(b32, 0x0f, 0xc9);
	riu_write8(b32, 0x89, 0x50);
	riu_write8(b32, 0x8b, 0x80);
	riu_write8(b32, 0x8e, 0x0e);
	riu_write8(b32, 0x90, 0x04);
	riu_write8(b33, 0x93, 0x04);
	riu_write8(b33, 0xec, 0x10);
	riu_write8(b31, 0xb4, 0x5a);
	riu_write8(b31, 0xb6, 0x50);
	riu_write8(b31, 0xff, 0x1a);

	/* Enable EMAC AHB/RX/TX clocks in CLKGEN0 (bank 0x100b) */
	if (priv->clkgen0) {
		riu_write8(priv->clkgen0, 0xc0, 0x00);
		riu_write8(priv->clkgen0, 0xc1, 0x00);
		riu_write8(priv->clkgen0, 0xc2, 0x00);
		riu_write8(priv->clkgen0, 0xc3, 0x00);
		riu_write8(priv->clkgen0, 0xc4, 0x01);
		riu_write8(priv->clkgen0, 0xc5, 0x00);
	}

	/* Complete Albany PHY TX analog output enable */
	riu_write8(b32, 0x2d, 0x7c);
	riu_write8(b33, 0x94, 0x18);

	/* Route EMAC pads in CHIPTOP (bank 0x101e) */
	if (priv->chiptop) {
		riu_write8(priv->chiptop, 0xa1, riu_read8(priv->chiptop, 0xa1) & 0x7f);
		riu_write8(priv->chiptop, 0xdf, riu_read8(priv->chiptop, 0xdf) & 0xfe);
	}

	/* Enable EMAC MIU/MII wrapper (JULIAN_0100 / JULIAN_0104 / HW_init) */
	emac_write_julian(priv, EMAC_JULIAN_0100_L, JULIAN_0100_VAL);
	emac_write_julian(priv, EMAC_JULIAN_0104_L, JULIAN_0104_VAL & ~JULIAN_0104_RX_INT_EN);
	writew(0x3244, priv->riu_mac + EMAC_HW_INIT_REG1);
	writew(0x0105, priv->riu_mac + EMAC_HW_INIT_REG2);

	msleep(20);
}

static int mstar_emac_mdio_read(struct mii_bus *bus, int phy_addr, int regnum)
{
	struct mstar_emac_priv *priv = bus->priv;
	u32 val;

	if (phy_addr != 0 || regnum < 0 || regnum >= 32)
		return 0xffff;

	/* Latch BMSR/PHY status per MHal_EMAC_read_phy */
	val = readl(priv->albany + 0x04);
	writel(val | BIT(2), priv->albany + 0x04);
	udelay(1);

	return readl(priv->albany + regnum * 4) & 0xffff;
}

static int mstar_emac_mdio_write(struct mii_bus *bus, int phy_addr, int regnum, u16 val)
{
	struct mstar_emac_priv *priv = bus->priv;

	if (phy_addr != 0 || regnum < 0 || regnum >= 32)
		return 0;

	writel(val, priv->albany + regnum * 4);
	udelay(1);

	return 0;
}

static bool mstar_emac_get_bootargs_mac(u8 *mac)
{
	struct device_node *chosen;
	const char *bootargs, *p;
	bool ok = false;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return false;

	if (!of_property_read_string(chosen, "bootargs", &bootargs)) {
		p = strstr(bootargs, "androidboot.mac=");
		if (p) {
			p += strlen("androidboot.mac=");
			if (mac_pton(p, mac) && is_valid_ether_addr(mac))
				ok = true;
		}
	}

	of_node_put(chosen);
	return ok;
}

static void mstar_emac_read_mac_addr(struct mstar_emac_priv *priv, u8 *mac)
{
	u32 low = emac_readl(priv, EMAC_SA1L);
	u32 high = emac_readl(priv, EMAC_SA1H);

	mac[0] = low & 0xff;
	mac[1] = (low >> 8) & 0xff;
	mac[2] = (low >> 16) & 0xff;
	mac[3] = (low >> 24) & 0xff;
	mac[4] = high & 0xff;
	mac[5] = (high >> 8) & 0xff;
}

static void mstar_emac_write_mac_addr(struct mstar_emac_priv *priv, const u8 *mac)
{
	u32 low = mac[0] | (mac[1] << 8) | (mac[2] << 16) | (mac[3] << 24);
	u32 high = mac[4] | (mac[5] << 8);

	emac_writel(priv, EMAC_SA1L, low);
	emac_writel(priv, EMAC_SA1H, high);
}

static void mstar_emac_adjust_link(struct net_device *ndev)
{
	struct mstar_emac_priv *priv = netdev_priv(ndev);
	struct phy_device *phydev = priv->phydev;
	unsigned long flags;
	u32 cfg;

	spin_lock_irqsave(&priv->lock, flags);
	cfg = emac_readl(priv, EMAC_CFG);
	if (phydev->link) {
		if (phydev->speed == SPEED_100)
			cfg |= EMAC_CFG_SPD;
		else
			cfg &= ~EMAC_CFG_SPD;

		if (phydev->duplex == DUPLEX_FULL)
			cfg |= EMAC_CFG_FD;
		else
			cfg &= ~EMAC_CFG_FD;

		emac_writel(priv, EMAC_CFG, cfg);
	}
	spin_unlock_irqrestore(&priv->lock, flags);

	phy_print_status(phydev);
}

static void mstar_emac_init_rx_ring(struct mstar_emac_priv *priv)
{
	unsigned int i;

	for (i = 0; i < EMAC_RX_RING_SIZE; i++) {
		u32 addr = emac_dma_to_miu(priv->rx_bufs_dma + i * EMAC_RX_BUF_SIZE);

		addr &= RX_DESC_ADDR_MASK;
		if (i == EMAC_RX_RING_SIZE - 1)
			addr |= RX_DESC_WRAP;

		priv->rx_ring[i].addr = cpu_to_le32(addr);
		priv->rx_ring[i].size = 0;
	}
	priv->rx_idx = 0;
	dma_wmb();
	mstar_flush_miu_pipe();
	emac_writel(priv, EMAC_RBQP, emac_dma_to_miu(priv->rx_ring_dma));
}

static int mstar_emac_rx_poll(struct napi_struct *napi, int budget)
{
	struct mstar_emac_priv *priv = container_of(napi, struct mstar_emac_priv, napi);
	struct net_device *ndev = priv->ndev;
	int work_done = 0;

	while (work_done < budget) {
		struct mstar_emac_rx_desc *desc = &priv->rx_ring[priv->rx_idx];
		u32 addr = le32_to_cpu(desc->addr);
		u32 size_word, len;
		struct sk_buff *skb;
		void *buf;

		if (!(addr & RX_DESC_OWN_CPU))
			break;

		dma_rmb();
		size_word = le32_to_cpu(desc->size);
		len = size_word & RX_DESC_LEN_MASK;

		if (len >= ETH_ZLEN && len <= EMAC_RX_BUF_SIZE) {
			/* Strip 4-byte Ethernet FCS when included */
			if (len > 4)
				len -= 4;

			skb = napi_alloc_skb(napi, len + NET_IP_ALIGN);
			if (skb) {
				skb_reserve(skb, NET_IP_ALIGN);
				buf = priv->rx_bufs + priv->rx_idx * EMAC_RX_BUF_SIZE;
				skb_put_data(skb, buf, len);
				skb->protocol = eth_type_trans(skb, ndev);
				napi_gro_receive(napi, skb);
				ndev->stats.rx_packets++;
				ndev->stats.rx_bytes += len;
			} else {
				ndev->stats.rx_dropped++;
			}
		} else {
			ndev->stats.rx_length_errors++;
		}

		/* Return descriptor to hardware */
		desc->size = 0;
		dma_wmb();
		desc->addr = cpu_to_le32(addr & ~RX_DESC_OWN_CPU);

		priv->rx_idx = (priv->rx_idx + 1) % EMAC_RX_RING_SIZE;
		work_done++;
	}

	if (work_done > 0)
		mstar_flush_miu_pipe();

	if (work_done < budget) {
		napi_complete_done(napi, work_done);
		emac_writel(priv, EMAC_IER, EMAC_IER_DEFAULT);
		emac_write_julian(priv, EMAC_JULIAN_0104_L, JULIAN_0104_VAL);
	}

	return work_done;
}

static irqreturn_t mstar_emac_irq(int irq, void *dev_id)
{
	struct net_device *ndev = dev_id;
	struct mstar_emac_priv *priv = netdev_priv(ndev);
	u32 isr, imr, j108;

	j108 = emac_read_julian(priv, EMAC_JULIAN_0108_L);
	isr = emac_readl(priv, EMAC_ISR);
	imr = emac_readl(priv, EMAC_IMR);
	isr &= ~imr;

	if (!isr && !(j108 & BIT(15)))
		return IRQ_NONE;

	if (isr & EMAC_INT_TUND) {
		unsigned long flags;
		u32 ctl;

		spin_lock_irqsave(&priv->lock, flags);
		emac_writel(priv, EMAC_TSR, EMAC_TSR_UND);
		ctl = emac_readl(priv, EMAC_CTL);
		emac_writel(priv, EMAC_CTL, ctl & ~EMAC_CTL_TE);
		emac_writel(priv, EMAC_TCR, 0);
		emac_writel(priv, EMAC_CTL, ctl | EMAC_CTL_TE);
		spin_unlock_irqrestore(&priv->lock, flags);
	} else if (isr & EMAC_INT_RTRY) {
		emac_writel(priv, EMAC_TSR, EMAC_TSR_COMP | EMAC_TSR_UND);
	}

	if (isr & EMAC_INT_RBNA)
		emac_writel(priv, EMAC_RSR, EMAC_RSR_BNA);
	if (isr & EMAC_INT_ROVR)
		emac_writel(priv, EMAC_RSR, EMAC_RSR_OVR);

	if ((j108 & BIT(15)) || (isr & (EMAC_INT_RCOM | EMAC_INT_RBNA | EMAC_INT_ROVR))) {
		emac_writel(priv, EMAC_IDR, 0xffff);
		emac_write_julian(priv, EMAC_JULIAN_0104_L,
				  JULIAN_0104_VAL & ~JULIAN_0104_RX_INT_EN);
		emac_writel(priv, EMAC_RSR, EMAC_RSR_REC | EMAC_RSR_BNA | EMAC_RSR_OVR);
		napi_schedule(&priv->napi);
	}

	return IRQ_HANDLED;
}

static netdev_tx_t mstar_emac_start_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct mstar_emac_priv *priv = netdev_priv(ndev);
	unsigned long flags;
	unsigned int len = skb->len;
	void *tx_buf;
	dma_addr_t tx_dma;
	u32 tsr;

	if (len > EMAC_TX_BUF_SIZE) {
		dev_kfree_skb_any(skb);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}

	spin_lock_irqsave(&priv->lock, flags);
	tsr = emac_readl(priv, EMAC_TSR);
	if (hweight32(tsr & EMAC_TSR_FREE_MASK) <= 4) {
		spin_unlock_irqrestore(&priv->lock, flags);
		return NETDEV_TX_BUSY;
	}

	tx_buf = priv->tx_bufs + priv->tx_idx * EMAC_TX_BUF_SIZE;
	tx_dma = priv->tx_bufs_dma + priv->tx_idx * EMAC_TX_BUF_SIZE;

	if (skb_copy_bits(skb, 0, tx_buf, len)) {
		spin_unlock_irqrestore(&priv->lock, flags);
		dev_kfree_skb_any(skb);
		ndev->stats.tx_dropped++;
		return NETDEV_TX_OK;
	}
	if (len < ETH_ZLEN) {
		memset(tx_buf + len, 0, ETH_ZLEN - len);
		len = ETH_ZLEN;
	}
	dma_wmb();
	(void)READ_ONCE(*(volatile u32 *)(tx_buf + ((len - 1) & ~3U)));
	mstar_flush_miu_pipe();

	emac_writel(priv, EMAC_TAR, emac_dma_to_miu(tx_dma));
	emac_writel(priv, EMAC_TCR, len);

	priv->tx_idx = (priv->tx_idx + 1) % EMAC_TX_SLOTS;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += len;
	spin_unlock_irqrestore(&priv->lock, flags);

	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;
}

static int mstar_emac_open(struct net_device *ndev)
{
	struct mstar_emac_priv *priv = netdev_priv(ndev);
	int ret;

	emac_writel(priv, EMAC_IDR, 0xffff);
	emac_write_julian(priv, EMAC_JULIAN_0104_L, JULIAN_0104_VAL & ~JULIAN_0104_RX_INT_EN);
	emac_writel(priv, EMAC_CTL, EMAC_CTL_CSR);
	emac_write_julian(priv, EMAC_JULIAN_0100_L, JULIAN_0100_VAL);
	writew(0x3244, priv->riu_mac + EMAC_HW_INIT_REG1);
	writew(0x0105, priv->riu_mac + EMAC_HW_INIT_REG2);

	/* Clear any stale MBoot RX/TX status and zero RX buffer base offset */
	emac_writel(priv, EMAC_BUFF, 0);
	emac_writel(priv, EMAC_RSR, EMAC_RSR_REC | EMAC_RSR_BNA | EMAC_RSR_OVR);
	emac_writel(priv, EMAC_TSR, 0xff);
	(void)emac_readl(priv, EMAC_ISR);

	mstar_emac_write_mac_addr(priv, ndev->dev_addr);
	mstar_emac_init_rx_ring(priv);
	priv->tx_idx = 0;

	emac_writel(priv, EMAC_CFG,
		    EMAC_CFG_SPD | EMAC_CFG_FD | EMAC_CFG_BIG |
		    EMAC_CFG_UNI | EMAC_CFG_MTI | EMAC_CFG_CLK_32);

	ret = request_irq(priv->irq, mstar_emac_irq, 0, ndev->name, ndev);
	if (ret)
		return ret;

	napi_enable(&priv->napi);
	emac_writel(priv, EMAC_CTL, EMAC_CTL_RE | EMAC_CTL_TE);
	emac_writel(priv, EMAC_IER, EMAC_IER_DEFAULT);
	emac_write_julian(priv, EMAC_JULIAN_0104_L, JULIAN_0104_VAL);

	if (priv->phydev)
		phy_start(priv->phydev);

	netif_start_queue(ndev);
	return 0;
}

static int mstar_emac_stop(struct net_device *ndev)
{
	struct mstar_emac_priv *priv = netdev_priv(ndev);

	netif_stop_queue(ndev);
	if (priv->phydev)
		phy_stop(priv->phydev);

	emac_writel(priv, EMAC_IDR, 0xffff);
	emac_write_julian(priv, EMAC_JULIAN_0104_L, JULIAN_0104_VAL & ~JULIAN_0104_RX_INT_EN);
	emac_writel(priv, EMAC_CTL, 0);
	napi_disable(&priv->napi);
	free_irq(priv->irq, ndev);

	return 0;
}

static void mstar_emac_set_rx_mode(struct net_device *ndev)
{
	struct mstar_emac_priv *priv = netdev_priv(ndev);
	unsigned long flags;
	u32 cfg;

	spin_lock_irqsave(&priv->lock, flags);
	cfg = emac_readl(priv, EMAC_CFG);
	if (ndev->flags & IFF_PROMISC)
		cfg |= EMAC_CFG_CAF;
	else
		cfg &= ~EMAC_CFG_CAF;

	if ((ndev->flags & IFF_ALLMULTI) || !netdev_mc_empty(ndev))
		cfg |= EMAC_CFG_MTI;
	else
		cfg &= ~EMAC_CFG_MTI;
	emac_writel(priv, EMAC_CFG, cfg);
	spin_unlock_irqrestore(&priv->lock, flags);
}

static const struct ethtool_ops mstar_emac_ethtool_ops = {
	.get_link		= ethtool_op_get_link,
	.get_link_ksettings	= phy_ethtool_get_link_ksettings,
	.set_link_ksettings	= phy_ethtool_set_link_ksettings,
};

static const struct net_device_ops mstar_emac_netdev_ops = {
	.ndo_open		= mstar_emac_open,
	.ndo_stop		= mstar_emac_stop,
	.ndo_start_xmit		= mstar_emac_start_xmit,
	.ndo_set_rx_mode	= mstar_emac_set_rx_mode,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

static int mstar_emac_probe(struct platform_device *pdev)
{
	struct net_device *ndev;
	struct mstar_emac_priv *priv;
	struct resource *res;
	int ret;

	ndev = devm_alloc_etherdev(&pdev->dev, sizeof(*priv));
	if (!ndev)
		return -ENOMEM;

	SET_NETDEV_DEV(ndev, &pdev->dev);
	priv = netdev_priv(ndev);
	priv->ndev = ndev;
	priv->dev = &pdev->dev;
	spin_lock_init(&priv->lock);

	priv->xiu = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->xiu))
		return PTR_ERR(priv->xiu);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res)
		return -EINVAL;
	priv->riu_mac = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!priv->riu_mac)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res)
		return -EINVAL;
	priv->albany = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!priv->albany)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		priv->clkgen0 = devm_ioremap(&pdev->dev, res->start, resource_size(res));
		if (!priv->clkgen0)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (res) {
		priv->chiptop = devm_ioremap(&pdev->dev, res->start, resource_size(res));
		if (!priv->chiptop)
			return -ENOMEM;
	}

	priv->irq = platform_get_irq(pdev, 0);
	if (priv->irq < 0)
		return priv->irq;

	/* Restrict EMAC DMA to 32-bit physical addresses (MIU0 < 0xc0000000) */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	priv->rx_ring = dmam_alloc_coherent(&pdev->dev,
					    EMAC_RX_RING_SIZE * sizeof(*priv->rx_ring),
					    &priv->rx_ring_dma, GFP_KERNEL);
	if (!priv->rx_ring)
		return -ENOMEM;

	priv->rx_bufs = dmam_alloc_coherent(&pdev->dev,
					    EMAC_RX_RING_SIZE * EMAC_RX_BUF_SIZE,
					    &priv->rx_bufs_dma, GFP_KERNEL);
	if (!priv->rx_bufs)
		return -ENOMEM;

	priv->tx_bufs = dmam_alloc_coherent(&pdev->dev,
					    EMAC_TX_SLOTS * EMAC_TX_BUF_SIZE,
					    &priv->tx_bufs_dma, GFP_KERNEL);
	if (!priv->tx_bufs)
		return -ENOMEM;

	mstar_emac_power_on(priv);

	ret = of_get_ethdev_address(pdev->dev.of_node, ndev);
	if (ret) {
		u8 hw_mac[ETH_ALEN];

		if (mstar_emac_get_bootargs_mac(hw_mac)) {
			eth_hw_addr_set(ndev, hw_mac);
		} else {
			mstar_emac_read_mac_addr(priv, hw_mac);
			if (is_valid_ether_addr(hw_mac))
				eth_hw_addr_set(ndev, hw_mac);
			else
				eth_hw_addr_random(ndev);
		}
	}

	priv->mii_bus = devm_mdiobus_alloc(&pdev->dev);
	if (!priv->mii_bus)
		return -ENOMEM;

	priv->mii_bus->name = "mstar-emac-mdio";
	priv->mii_bus->read = mstar_emac_mdio_read;
	priv->mii_bus->write = mstar_emac_mdio_write;
	priv->mii_bus->priv = priv;
	priv->mii_bus->parent = &pdev->dev;
	priv->mii_bus->phy_mask = ~(u32)BIT(0);
	snprintf(priv->mii_bus->id, MII_BUS_ID_SIZE, "%s", dev_name(&pdev->dev));

	ret = devm_mdiobus_register(&pdev->dev, priv->mii_bus);
	if (ret)
		return ret;

	priv->phydev = phy_find_first(priv->mii_bus);
	if (priv->phydev) {
		ret = phy_connect_direct(ndev, priv->phydev, mstar_emac_adjust_link,
					 PHY_INTERFACE_MODE_MII);
		if (ret)
			return ret;
		phy_attached_info(priv->phydev);
	}

	ndev->netdev_ops = &mstar_emac_netdev_ops;
	ndev->ethtool_ops = &mstar_emac_ethtool_ops;
	netif_napi_add_weight(ndev, &priv->napi, mstar_emac_rx_poll, EMAC_NAPI_WEIGHT);
	platform_set_drvdata(pdev, ndev);

	ret = register_netdev(ndev);
	if (ret) {
		if (priv->phydev)
			phy_disconnect(priv->phydev);
		netif_napi_del(&priv->napi);
		return ret;
	}

	dev_info(&pdev->dev, "MStar EMAC v3 initialized (irq %d, mac %pM)\n",
		 priv->irq, ndev->dev_addr);
	return 0;
}

static void mstar_emac_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct mstar_emac_priv *priv = netdev_priv(ndev);

	unregister_netdev(ndev);
	if (priv->phydev)
		phy_disconnect(priv->phydev);
	netif_napi_del(&priv->napi);
}

static const struct of_device_id mstar_emac_of_match[] = {
	{ .compatible = "mstar,mso9385-emac" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mstar_emac_of_match);

static struct platform_driver mstar_emac_driver = {
	.driver = {
		.name = "mstar-emac",
		.of_match_table = mstar_emac_of_match,
	},
	.probe = mstar_emac_probe,
	.remove = mstar_emac_remove,
};
module_platform_driver(mstar_emac_driver);

MODULE_DESCRIPTION("MStar MSO9385 EMAC v3 Ethernet driver");
MODULE_LICENSE("GPL");
