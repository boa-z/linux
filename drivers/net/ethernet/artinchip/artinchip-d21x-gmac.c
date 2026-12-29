// SPDX-License-Identifier: GPL-2.0-only
/* ArtInChip D21x Ethernet MAC, single-queue RMII mode */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/unaligned.h>

#define SYSCFG_RGMII		BIT(0)
#define SYSCFG_RMII_EXTCLK	BIT(1)

#define MAC_CONFIG		0x00
#define MAC_RESET		BIT(0)
#define MAC_SPEED_10		BIT(2)
#define MAC_SPEED_100		GENMASK(2, 1)
#define MAC_FULL_DUPLEX		BIT(4)
#define DMA_CONFIG		0x04
#define DMA_EXT_DESC		BIT(9)
#define DMA_PBL			GENMASK(15, 10)
#define DMA_STATUS		0x0c
#define DMA_IRQ_EN		0x10
#define IRQ_TX			BIT(0)
#define IRQ_RX			BIT(6)
#define IRQ_RX_EMPTY		BIT(7)
#define IRQ_BUS_ERROR		BIT(13)
#define IRQ_ABNORMAL		BIT(15)
#define IRQ_NORMAL		BIT(16)
#define IRQ_EVENTS		(IRQ_TX | IRQ_RX | IRQ_RX_EMPTY | IRQ_BUS_ERROR)
#define IRQ_ALL			(IRQ_EVENTS | IRQ_ABNORMAL | IRQ_NORMAL)
#define MAC_TX			0x1c
#define MAC_RX			0x20
#define MAC_ENABLE		BIT(0)
#define MAC_STRIP_FCS		BIT(1)
#define DMA_TX			0x24
#define DMA_RX			0x28
#define DMA_START		BIT(0)
#define DMA_RX_STORE_FORWARD	BIT(3)
#define DMA_TX_STORE_FORWARD	BIT(5)
#define DMA_TX_POLL		BIT(7)
#define MAC_FILTER		0x40
#define FILTER_PROMISC		BIT(0)
#define FILTER_ALLMULTI		BIT(4)
#define MAC_ADDR_HIGH		0x50
#define MAC_ADDR_LOW		0x54
#define MII_COMMAND		0x90
#define MII_BUSY		BIT(0)
#define MII_WRITE		BIT(1)
#define MII_DIV_26		(3 << 2)
#define MII_REG			GENMASK(10, 6)
#define MII_PHY			GENMASK(15, 11)
#define MII_DATA		0x94
#define TX_BASE			0xb0
#define RX_BASE			0xb4

#define DESC_OWN		BIT(31)
#define DESC_ERROR		BIT(15)
#define TX_END_RING		BIT(21)
#define TX_FIRST		BIT(28)
#define TX_LAST			BIT(29)
#define TX_IRQ			BIT(30)
#define RX_FIRST		BIT(9)
#define RX_LAST			BIT(8)
#define RX_LENGTH		GENMASK(29, 16)
#define RX_END_RING		BIT(15)
#define RING_SIZE		16
#define BUF_SIZE		2048

/* DMA_EXT_DESC selects eight little-endian words per descriptor. */
struct d21x_desc {
	__le32 status;
	__le32 control;
	__le32 addr;
	__le32 reserved[5];
};

struct d21x_ring {
	struct d21x_desc *desc;
	dma_addr_t dma;
	u8 *buf;
	dma_addr_t buf_dma;
};

struct d21x_mac {
	struct net_device *ndev;
	void __iomem *base;
	struct mii_bus *bus;
	struct napi_struct napi;
	struct work_struct restart;
	struct d21x_ring rx, tx;
	unsigned int rx_next, tx_head, tx_tail;
	spinlock_t lock; /* TX indices, link configuration and IRQ rearming */
	u32 config, filter;
	bool active, closing;
};

static int d21x_mdio_wait(struct d21x_mac *mac)
{
	u32 val;

	return readl_poll_timeout(mac->base + MII_COMMAND, val, !(val & MII_BUSY),
				  10, 10000);
}

static int d21x_mdio_xfer(struct mii_bus *bus, int phy, int reg, int data)
{
	struct d21x_mac *mac = bus->priv;
	u32 cmd = FIELD_PREP(MII_PHY, phy) | FIELD_PREP(MII_REG, reg) |
		  MII_DIV_26 | MII_BUSY;
	int ret;

	ret = d21x_mdio_wait(mac);
	if (ret)
		return ret;
	if (data >= 0) {
		writel(data, mac->base + MII_DATA);
		cmd |= MII_WRITE;
	}
	writel(cmd, mac->base + MII_COMMAND);
	ret = d21x_mdio_wait(mac);
	if (ret || data >= 0)
		return ret;
	return readl(mac->base + MII_DATA) & 0xffff;
}

static int d21x_mdio_read(struct mii_bus *bus, int phy, int reg)
{
	return d21x_mdio_xfer(bus, phy, reg, -1);
}

static int d21x_mdio_write(struct mii_bus *bus, int phy, int reg, u16 val)
{
	return d21x_mdio_xfer(bus, phy, reg, val);
}

static void d21x_adjust_link(struct net_device *ndev)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	struct phy_device *phy = ndev->phydev;
	unsigned long flags;

	if (phy->link) {
		spin_lock_irqsave(&mac->lock, flags);
		mac->config = phy->speed == SPEED_100 ? MAC_SPEED_100 : MAC_SPEED_10;
		if (phy->duplex == DUPLEX_FULL)
			mac->config |= MAC_FULL_DUPLEX;
		if (mac->active)
			writel(mac->config, mac->base + MAC_CONFIG);
		spin_unlock_irqrestore(&mac->lock, flags);
	}
	phy_print_status(phy);
}

static void d21x_rx_mode(struct net_device *ndev)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	unsigned long flags;
	u32 filter = 0;

	if (ndev->flags & IFF_PROMISC || !netdev_uc_empty(ndev))
		filter |= FILTER_PROMISC;
	if (ndev->flags & IFF_ALLMULTI || !netdev_mc_empty(ndev))
		filter |= FILTER_ALLMULTI;
	spin_lock_irqsave(&mac->lock, flags);
	mac->filter = filter;
	if (mac->active)
		writel(filter, mac->base + MAC_FILTER);
	spin_unlock_irqrestore(&mac->lock, flags);
}

static int d21x_alloc_ring(struct device *dev, struct d21x_ring *ring)
{
	ring->desc = dmam_alloc_coherent(dev, RING_SIZE * sizeof(*ring->desc),
					 &ring->dma, GFP_KERNEL);
	if (!ring->desc)
		return -ENOMEM;
	ring->buf = dmam_alloc_coherent(dev, RING_SIZE * BUF_SIZE,
					&ring->buf_dma, GFP_KERNEL);
	return ring->buf ? 0 : -ENOMEM;
}

static void d21x_init_ring(struct d21x_ring *ring, bool rx)
{
	unsigned int i;

	memset(ring->desc, 0, RING_SIZE * sizeof(*ring->desc));
	for (i = 0; i < RING_SIZE; i++) {
		struct d21x_desc *d = &ring->desc[i];

		d->addr = cpu_to_le32(ring->buf_dma + i * BUF_SIZE);
		if (rx) {
			d->control = cpu_to_le32(BUF_SIZE | (i == RING_SIZE - 1 ? RX_END_RING : 0));
			d->status = cpu_to_le32(DESC_OWN);
		}
	}
}

static netdev_tx_t d21x_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	u32 status = DESC_OWN | TX_FIRST | TX_LAST | TX_IRQ;
	unsigned long flags;
	struct d21x_desc *d;
	unsigned int i;

	spin_lock_irqsave(&mac->lock, flags);
	if (unlikely(!mac->active || mac->tx_head - mac->tx_tail == RING_SIZE)) {
		netif_stop_queue(ndev);
		spin_unlock_irqrestore(&mac->lock, flags);
		return NETDEV_TX_BUSY;
	}
	i = mac->tx_head % RING_SIZE;
	if (unlikely(skb->len > BUF_SIZE ||
		     skb_copy_bits(skb, 0, mac->tx.buf + i * BUF_SIZE, skb->len))) {
		spin_unlock_irqrestore(&mac->lock, flags);
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	d = &mac->tx.desc[i];
	if (i == RING_SIZE - 1)
		status |= TX_END_RING;
	d->control = cpu_to_le32(skb->len);
	mac->tx_head++;
	if (mac->tx_head - mac->tx_tail == RING_SIZE)
		netif_stop_queue(ndev);
	/* Publish the copied frame and length before handing it to DMA. */
	dma_wmb();
	WRITE_ONCE(d->status, cpu_to_le32(status));
	writel(DMA_START | DMA_TX_STORE_FORWARD | DMA_TX_POLL, mac->base + DMA_TX);
	spin_unlock_irqrestore(&mac->lock, flags);
	dev_consume_skb_any(skb);
	return NETDEV_TX_OK;
}

static void d21x_clean_tx(struct d21x_mac *mac)
{
	struct net_device *ndev = mac->ndev;
	unsigned long flags;

	spin_lock_irqsave(&mac->lock, flags);
	while (mac->tx_head != mac->tx_tail) {
		struct d21x_desc *d = &mac->tx.desc[mac->tx_tail % RING_SIZE];
		u32 status = le32_to_cpu(READ_ONCE(d->status));

		if (status & DESC_OWN)
			break;
		dma_rmb();
		if (status & DESC_ERROR) {
			ndev->stats.tx_errors++;
		} else {
			ndev->stats.tx_bytes += le32_to_cpu(d->control) & GENMASK(12, 0);
			ndev->stats.tx_packets++;
		}
		mac->tx_tail++;
	}
	if (netif_queue_stopped(ndev) && mac->active && mac->tx_head - mac->tx_tail < RING_SIZE)
		netif_wake_queue(ndev);
	spin_unlock_irqrestore(&mac->lock, flags);
}

static int d21x_poll(struct napi_struct *napi, int budget)
{
	struct d21x_mac *mac = container_of(napi, struct d21x_mac, napi);
	struct net_device *ndev = mac->ndev;
	unsigned long flags;
	int done = 0;

	d21x_clean_tx(mac);
	while (done < budget) {
		unsigned int i = mac->rx_next;
		struct d21x_desc *d = &mac->rx.desc[i];
		u32 status = le32_to_cpu(READ_ONCE(d->status));
		unsigned int len = FIELD_GET(RX_LENGTH, status);
		struct sk_buff *skb;

		if (status & DESC_OWN)
			break;
		dma_rmb();
		if ((status & (DESC_ERROR | RX_FIRST | RX_LAST)) != (RX_FIRST | RX_LAST) ||
		    len < ETH_HLEN || len > BUF_SIZE) {
			ndev->stats.rx_errors++;
			goto recycle;
		}
		skb = napi_alloc_skb(napi, len);
		if (!skb) {
			ndev->stats.rx_dropped++;
			goto recycle;
		}
		skb_put_data(skb, mac->rx.buf + i * BUF_SIZE, len);
		skb->protocol = eth_type_trans(skb, ndev);
		napi_gro_receive(napi, skb);
		ndev->stats.rx_bytes += len;
		ndev->stats.rx_packets++;
recycle:
		/* Finish reading the coherent buffer before it can be recycled. */
		dma_mb();
		WRITE_ONCE(d->status, cpu_to_le32(DESC_OWN));
		mac->rx_next = (i + 1) % RING_SIZE;
		done++;
	}
	/* Completing NAPI may flush GRO and re-enter the transmit path. */
	if (done < budget && napi_complete_done(napi, done)) {
		spin_lock_irqsave(&mac->lock, flags);
		if (mac->active)
			writel(IRQ_ALL, mac->base + DMA_IRQ_EN);
		spin_unlock_irqrestore(&mac->lock, flags);
	}
	return done;
}

static irqreturn_t d21x_irq(int irq, void *arg)
{
	struct d21x_mac *mac = arg;
	u32 status = readl(mac->base + DMA_STATUS) & IRQ_ALL;

	if (!(status & IRQ_EVENTS))
		return IRQ_NONE;

	spin_lock(&mac->lock);
	writel(0, mac->base + DMA_IRQ_EN);
	writel(status, mac->base + DMA_STATUS);
	if (status & IRQ_RX_EMPTY)
		mac->ndev->stats.rx_missed_errors++;
	if (mac->active && !mac->closing) {
		if (status & IRQ_BUS_ERROR)
			schedule_work(&mac->restart);
		else
			napi_schedule_irqoff(&mac->napi);
	}
	spin_unlock(&mac->lock);
	return IRQ_HANDLED;
}

static int d21x_reset(struct d21x_mac *mac)
{
	u32 val;
	int ret;

	/* A MAC reset also resets the embedded MDIO controller. */
	mutex_lock(&mac->bus->mdio_lock);
	writel(MAC_RESET, mac->base + MAC_CONFIG);
	ret = readl_poll_timeout(mac->base + MAC_CONFIG, val, !(val & MAC_RESET),
				 10, 100000);
	mutex_unlock(&mac->bus->mdio_lock);
	return ret;
}

static void d21x_start(struct d21x_mac *mac)
{
	const u8 *addr = mac->ndev->dev_addr;
	unsigned long flags;

	mac->rx_next = 0;
	mac->tx_head = 0;
	mac->tx_tail = 0;
	d21x_init_ring(&mac->rx, true);
	d21x_init_ring(&mac->tx, false);
	writel(get_unaligned_le16(addr + 4), mac->base + MAC_ADDR_HIGH);
	writel(get_unaligned_le32(addr), mac->base + MAC_ADDR_LOW);
	writel(DMA_EXT_DESC | FIELD_PREP(DMA_PBL, 8), mac->base + DMA_CONFIG);
	writel(mac->tx.dma, mac->base + TX_BASE);
	writel(mac->rx.dma, mac->base + RX_BASE);
	napi_enable(&mac->napi);
	spin_lock_irqsave(&mac->lock, flags);
	mac->active = true;
	writel(mac->filter, mac->base + MAC_FILTER);
	writel(mac->config, mac->base + MAC_CONFIG);
	writel(MAC_ENABLE, mac->base + MAC_TX);
	writel(MAC_ENABLE | MAC_STRIP_FCS, mac->base + MAC_RX);
	writel(DMA_START | DMA_TX_STORE_FORWARD, mac->base + DMA_TX);
	writel(DMA_START | DMA_RX_STORE_FORWARD, mac->base + DMA_RX);
	writel(IRQ_ALL, mac->base + DMA_IRQ_EN);
	spin_unlock_irqrestore(&mac->lock, flags);
}

static void d21x_quiesce(struct d21x_mac *mac)
{
	unsigned long flags;

	spin_lock_irqsave(&mac->lock, flags);
	mac->active = false;
	writel(0, mac->base + DMA_IRQ_EN);
	readl(mac->base + DMA_IRQ_EN);
	spin_unlock_irqrestore(&mac->lock, flags);
	netif_tx_disable(mac->ndev);
	synchronize_irq(mac->ndev->irq);
	napi_disable(&mac->napi);
	/* Wait for any IRQ rearm section following napi_complete_done(). */
	synchronize_net();
	writel(0, mac->base + DMA_TX);
	writel(0, mac->base + DMA_RX);
	writel(0, mac->base + MAC_RX);
	writel(0, mac->base + MAC_TX);
	mac->ndev->stats.tx_dropped += mac->tx_head - mac->tx_tail;
}

static void d21x_restart(struct work_struct *work)
{
	struct d21x_mac *mac = container_of(work, struct d21x_mac, restart);

	if (!mac->active)
		return;
	netdev_warn(mac->ndev, "Restarting stalled DMA queues\n");
	d21x_quiesce(mac);
	if (d21x_reset(mac)) {
		netdev_err(mac->ndev, "MAC recovery failed, cycle the interface\n");
		return;
	}
	d21x_start(mac);
	netif_wake_queue(mac->ndev);
}

static void d21x_tx_timeout(struct net_device *ndev, unsigned int queue)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	unsigned long flags;

	spin_lock_irqsave(&mac->lock, flags);
	if (mac->active && !mac->closing)
		schedule_work(&mac->restart);
	spin_unlock_irqrestore(&mac->lock, flags);
}

static int d21x_open(struct net_device *ndev)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	struct device_node *np = ndev->dev.parent->of_node;
	struct phy_device *phy;
	int ret;

	ret = d21x_reset(mac);
	if (ret)
		return ret;

	struct device_node *phy_np __free(device_node) = of_parse_phandle(np, "phy-handle", 0);

	if (!phy_np)
		return -ENODEV;
	phy = of_phy_connect(ndev, phy_np, d21x_adjust_link, 0, PHY_INTERFACE_MODE_RMII);
	if (!phy)
		return -ENODEV;
	phy_set_max_speed(phy, SPEED_100);
	mac->closing = false;
	netif_carrier_off(ndev);
	d21x_start(mac);
	phy_start(phy);
	netif_start_queue(ndev);
	return 0;
}

static int d21x_stop(struct net_device *ndev)
{
	struct d21x_mac *mac = netdev_priv(ndev);
	unsigned long flags;

	spin_lock_irqsave(&mac->lock, flags);
	mac->closing = true;
	spin_unlock_irqrestore(&mac->lock, flags);
	cancel_work_sync(&mac->restart);
	phy_stop(ndev->phydev);
	if (mac->active)
		d21x_quiesce(mac);
	phy_disconnect(ndev->phydev);
	if (d21x_reset(mac))
		netdev_warn(ndev, "MAC failed to reset on close\n");
	return 0;
}

static const struct net_device_ops d21x_ops = {
	.ndo_open = d21x_open,
	.ndo_stop = d21x_stop,
	.ndo_start_xmit = d21x_xmit,
	.ndo_tx_timeout = d21x_tx_timeout,
	.ndo_set_rx_mode = d21x_rx_mode,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_eth_ioctl = phy_do_ioctl_running,
};

static int d21x_mdio_register(struct device *dev, struct d21x_mac *mac)
{
	struct device_node *mdio __free(device_node) = of_get_child_by_name(dev->of_node, "mdio");
	struct mii_bus *bus;

	if (!mdio)
		return -ENODEV;
	bus = devm_mdiobus_alloc(dev);
	if (!bus)
		return -ENOMEM;
	bus->name = "ArtInChip D21x MDIO";
	bus->parent = dev;
	bus->read = d21x_mdio_read;
	bus->write = d21x_mdio_write;
	bus->priv = mac;
	snprintf(bus->id, MII_BUS_ID_SIZE, "%s", dev_name(dev));
	mac->bus = bus;
	return devm_of_mdiobus_register(dev, bus, mdio);
}

static int d21x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct reset_control *rst;
	struct net_device *ndev;
	struct regmap *syscfg;
	phy_interface_t mode;
	struct d21x_mac *mac;
	struct clk *clk;
	u8 addr[ETH_ALEN];
	u32 offset;
	int ret;

	ret = of_get_phy_mode(np, &mode);
	if (ret || mode != PHY_INTERFACE_MODE_RMII)
		return dev_err_probe(dev, -EINVAL, "Expected an RMII PHY\n");
	syscfg = syscon_regmap_lookup_by_phandle_args(np, "artinchip,syscfg", 1, &offset);
	if (IS_ERR(syscfg))
		return dev_err_probe(dev, PTR_ERR(syscfg), "Cannot get system configuration\n");
	if (offset != 0x410 && offset != 0x414)
		return dev_err_probe(dev, -EINVAL, "Invalid GMAC configuration offset\n");
	ret = regmap_update_bits(syscfg, offset, SYSCFG_RGMII | SYSCFG_RMII_EXTCLK,
				 SYSCFG_RMII_EXTCLK);
	if (ret)
		return ret;

	ndev = devm_alloc_etherdev(dev, sizeof(*mac));
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, dev);
	mac = netdev_priv(ndev);
	mac->ndev = ndev;
	mac->config = MAC_SPEED_100 | MAC_FULL_DUPLEX;
	spin_lock_init(&mac->lock);
	INIT_WORK(&mac->restart, d21x_restart);
	mac->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mac->base))
		return PTR_ERR(mac->base);
	ndev->irq = platform_get_irq(pdev, 0);
	if (ndev->irq < 0)
		return ndev->irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = d21x_alloc_ring(dev, &mac->rx);
	if (ret)
		return ret;
	ret = d21x_alloc_ring(dev, &mac->tx);
	if (ret)
		return ret;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "Cannot enable MAC clock\n");
	ret = clk_set_rate(clk, 50000000);
	if (ret)
		return ret;
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "Cannot release MAC reset\n");

	writel(0, mac->base + DMA_IRQ_EN);
	ret = of_get_ethdev_address(np, ndev);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret) {
		put_unaligned_le32(readl(mac->base + MAC_ADDR_LOW), addr);
		put_unaligned_le16(readl(mac->base + MAC_ADDR_HIGH), addr + 4);
		if (is_valid_ether_addr(addr))
			eth_hw_addr_set(ndev, addr);
		else
			eth_hw_addr_random(ndev);
	}
	ret = d21x_mdio_register(dev, mac);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot register MDIO bus\n");

	ndev->netdev_ops = &d21x_ops;
	ndev->max_mtu = ETH_DATA_LEN;
	netif_carrier_off(ndev);
	netif_napi_add(ndev, &mac->napi, d21x_poll);
	ret = devm_request_irq(dev, ndev->irq, d21x_irq, 0, dev_name(dev), mac);
	if (ret)
		return ret;
	return devm_register_netdev(dev, ndev);
}

static const struct of_device_id d21x_match[] = {
	{ .compatible = "artinchip,d213-gmac" },
	{ }
};
MODULE_DEVICE_TABLE(of, d21x_match);

static struct platform_driver d21x_driver = {
	.driver = {
		.name = "artinchip-d21x-gmac",
		.of_match_table = d21x_match,
	},
	.probe = d21x_probe,
};
module_platform_driver(d21x_driver);

MODULE_DESCRIPTION("ArtInChip D21x Ethernet MAC");
MODULE_LICENSE("GPL");
