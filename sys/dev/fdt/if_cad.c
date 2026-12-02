// SPDX-License-Identifier: BSD-2-Clause
/*
 * Driver for the Cadence 10/100/Gigabit Ethernet MAC (GEM).
 * checked against the PIC64GX register map (GEM_GXIMICROCHIP):
 * modified from OpenBSD's sys/dev/fdt/if_cad.c
 */

/*	$OpenBSD: if_cad.c,v 1.17 2026/06/21 14:10:10 bluhm Exp $	*/
/*
 * Copyright (c) 2021-2022 Visa Hankala
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

#include <sys/cdefs.h>

#ifdef _KERNEL_OPT
#include "opt_cad.h"
#endif

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/callout.h>
#include <sys/device.h>
#include <sys/kmem.h>
#include <sys/mbuf.h>
#include <sys/rndsource.h>
#include <sys/sockio.h>
#include <sys/systm.h>

#include <net/bpf.h>
#include <net/if.h>
#include <net/if_dl.h>
#include <net/if_ether.h>
#include <net/if_media.h>

#include <dev/mii/mii.h>
#include <dev/mii/miivar.h>

#include <dev/fdt/fdtvar.h>

#ifdef __riscv
#include <riscv/sysreg.h>
#endif

#define GEM_NETCTL			0x0000
#define  GEM_NETCTL_DPRAM			__BIT(18)
#define  GEM_NETCTL_STARTTX			__BIT(9)
#define  GEM_NETCTL_STATCLR			__BIT(5)
#define  GEM_NETCTL_MDEN			__BIT(4)
#define  GEM_NETCTL_TXEN			__BIT(3)
#define  GEM_NETCTL_RXEN			__BIT(2)
#define GEM_NETCFG			0x0004
#define  GEM_NETCFG_SGMIIEN			__BIT(27)
#define  GEM_NETCFG_RXCSUMEN			__BIT(24)
#define  GEM_NETCFG_DBW				__BITS(22,21)
#define   GEM_NETCFG_DBW_32			0
#define   GEM_NETCFG_DBW_64			1
#define   GEM_NETCFG_DBW_128			2
#define  GEM_NETCFG_MDCCLKDIV			__BITS(20,18)
#define  GEM_NETCFG_FCSREM			__BIT(17)
#define  GEM_NETCFG_RXOFFS			__BITS(15,14)
#define  GEM_NETCFG_PCSSEL			__BIT(11)
#define  GEM_NETCFG_1000			__BIT(10)
#define  GEM_NETCFG_1536RXEN			__BIT(8)
#define  GEM_NETCFG_UCASTHASHEN			__BIT(7)
#define  GEM_NETCFG_MCASTHASHEN			__BIT(6)
#define  GEM_NETCFG_BCASTDI			__BIT(5)
#define  GEM_NETCFG_COPYALL			__BIT(4)
#define  GEM_NETCFG_FDEN			__BIT(1)
#define  GEM_NETCFG_100				__BIT(0)
#define GEM_NETSR			0x0008
#define  GEM_NETSR_PHY_MGMT_IDLE		__BIT(2)
#define GEM_DMACR			0x0010
#define  GEM_DMACR_DMA64			__BIT(30)
#define  GEM_DMACR_AHBDISC			__BIT(24)
#define  GEM_DMACR_RXBUF			__BITS(23,16)
#define  GEM_DMACR_TXCSUMEN			__BIT(11)
#define  GEM_DMACR_TXSIZE			__BIT(10)
#define  GEM_DMACR_RXSIZE			__BITS(9,8)
#define   GEM_DMACR_RXSIZE_8K			3
#define  GEM_DMACR_ES_PDATA			__BIT(7)
#define  GEM_DMACR_ES_DESCR			__BIT(6)
#define  GEM_DMACR_BLEN				__BITS(4,0)
#define   GEM_DMACR_BLEN_16			0x10
#define GEM_TXSR			0x0014
#define  GEM_TXSR_TXGO				__BIT(3)
#define GEM_RXQBASE			0x0018
#define GEM_TXQBASE			0x001c
#define GEM_RXSR			0x0020
#define GEM_ISR				0x0024
#define GEM_IER				0x0028
#define GEM_IDR				0x002c
#define  GEM_IXR_HRESP				__BIT(11)
#define  GEM_IXR_RXOVR				__BIT(10)
#define  GEM_IXR_TXDONE				__BIT(7)
#define  GEM_IXR_RXDONE				__BIT(1)
#define GEM_PHYMNTNC			0x0034
#define  GEM_PHYMNTNC_CLAUSE_22			__BIT(30)
#define  GEM_PHYMNTNC_OP_READ			__SHIFTIN(2, __BITS(29,28))
#define  GEM_PHYMNTNC_OP_WRITE			__SHIFTIN(1, __BITS(29,28))
#define  GEM_PHYMNTNC_ADDR			__BITS(27,23)
#define  GEM_PHYMNTNC_REG			__BITS(22,18)
#define  GEM_PHYMNTNC_MUST_10			__SHIFTIN(2, __BITS(17,16))
#define  GEM_PHYMNTNC_DATA			__BITS(15,0)
#define GEM_HASHL			0x0080
#define GEM_HASHH			0x0084
#define GEM_LADDRL(i)			(0x0088 + (i) * 8)
#define GEM_LADDRH(i)			(0x008c + (i) * 8)
#define GEM_LADDRNUM			4
#define GEM_MID				0x00fc
#define  GEM_MID_VERSION			__BITS(27,16)
#define GEM_CFG1			0x0280
#define  GEM_CFG1_DBW				__BITS(27,25)
#define GEM_CFG6			0x0294
#define  GEM_CFG6_DMA64				__BIT(23)
#define  GEM_CFG6_PRIQ_MASK			__BITS(15,0)
#define GEM_CFG8			0x029c
#define  GEM_CFG8_NUM_TYPE1_SCR			__BITS(31,24)
#define  GEM_CFG8_NUM_TYPE2_SCR			__BITS(23,16)
#define GEM_TXQ1BASE(i)			(0x0440 + (i) * 4)
#define  GEM_TXQ1BASE_DISABLE			__BIT(0)
#define GEM_RXQ1BASE(i)			(0x0480 + (i) * 4)
#define  GEM_RXQ1BASE_DISABLE			__BIT(0)
#define GEM_TXQBASEHI			0x04c8
#define GEM_RXQBASEHI			0x04d4
#define GEM_SCR_TYPE1(i)		(0x0500 + (i) * 4)
#define GEM_SCR_TYPE2(i)		(0x0540 + (i) * 4)
#define GEM_RXQ8BASE(i)			(0x05c0 + (i) * 4)
#define  GEM_RXQ8BASE_DISABLE			__BIT(0)

#define GEM_MAX_PRIQ		16

struct cad_desc32 {
	volatile uint32_t	d_addr;
	volatile uint32_t	d_status;
};

struct cad_desc64 {
	volatile uint32_t	d_addrlo;
	volatile uint32_t	d_status;
	volatile uint32_t	d_addrhi;
	volatile uint32_t	d_unused;
};

#define GEM_RXD_ADDR_WRAP	__BIT(1)
#define GEM_RXD_ADDR_USED	__BIT(0)

#define GEM_RXD_EOF		__BIT(15)
#define GEM_RXD_SOF		__BIT(14)
#define GEM_RXD_LEN_MASK	__BITS(12,0)

#define GEM_TXD_USED		__BIT(31)
#define GEM_TXD_WRAP		__BIT(30)
#define GEM_TXD_RLIMIT		__BIT(29)
#define GEM_TXD_CORRUPT		__BIT(27)
#define GEM_TXD_LCOLL		__BIT(26)
#define GEM_TXD_CSUMERR_MASK	__BITS(22,20)
#define GEM_TXD_LAST		__BIT(15)
#define GEM_TXD_LEN_MASK	__BITS(13,0)

#define CAD_NRXDESC		256
#define CAD_NTXDESC		256
#define CAD_NTXSEGS		16

enum cad_phy_mode {
	CAD_PHY_MODE_GMII,
	CAD_PHY_MODE_RGMII,
	CAD_PHY_MODE_RGMII_ID,
	CAD_PHY_MODE_RGMII_RXID,
	CAD_PHY_MODE_RGMII_TXID,
	CAD_PHY_MODE_SGMII,
};

struct cad_buf {
	bus_dmamap_t		bf_map;
	struct mbuf		*bf_m;
};

struct cad_dmamem {
	bus_dmamap_t		cdm_map;
	bus_dma_segment_t	cdm_seg;
	size_t			cdm_size;
	void			*cdm_kva;
};

struct cad_softc {
	device_t		sc_dev;
	struct ethercom		sc_ec;

	bus_dma_tag_t		sc_dmat;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	void			*sc_ih;
	int			sc_phandle;
	int			sc_phy_loc;
	enum cad_phy_mode	sc_phy_mode;
	struct clk		*sc_pclk;
	struct clk		*sc_txclk;
	bool			sc_dma64;
	size_t			sc_descsize;
	uint32_t		sc_qmask;
	uint8_t			sc_ntype1scr;
	uint8_t			sc_ntype2scr;
	uint8_t			sc_enaddr[ETHER_ADDR_LEN];

	struct mii_data		sc_mii;
	callout_t		sc_tick;
#ifdef CAD_DEBUG
	uint16_t		sc_dbg_bmsr;
#endif

	struct cad_dmamem	*sc_txring;
	struct cad_buf		*sc_txbuf;
	void			*sc_txdesc;
	u_int			sc_tx_prod;
	u_int			sc_tx_cons;
	u_int			sc_tx_free;

	struct cad_dmamem	*sc_rxring;
	struct cad_buf		*sc_rxbuf;
	void			*sc_rxdesc;
	u_int			sc_rx_cons;

	uint32_t		sc_netctl;
	krndsource_t		sc_rnd_source;
};

#define HREAD4(sc, reg) \
	bus_space_read_4((sc)->sc_bst, (sc)->sc_bsh, (reg))
#define HWRITE4(sc, reg, val) \
	bus_space_write_4((sc)->sc_bst, (sc)->sc_bsh, (reg), (val))

static int	cad_match(device_t, cfdata_t, void *);
static void	cad_attach(device_t, device_t, void *);

static int	cad_ioctl(struct ifnet *, u_long, void *);
static void	cad_start(struct ifnet *);
static void	cad_watchdog(struct ifnet *);
static int	cad_init(struct ifnet *);
static void	cad_stop(struct ifnet *, int);

static void	cad_reset(struct cad_softc *);
static void	cad_iff(struct cad_softc *);
static int	cad_intr(void *);
static void	cad_tick(void *);
#ifdef CAD_DEBUG
static void	cad_debug_dump(struct cad_softc *, const char *);
#endif

static int	cad_mii_readreg(device_t, int, int, uint16_t *);
static int	cad_mii_writereg(device_t, int, int, uint16_t);
static void	cad_mii_statchg(struct ifnet *);

static struct cad_dmamem *cad_dmamem_alloc(struct cad_softc *, bus_size_t,
		    bus_size_t);
static void	cad_dmamem_free(struct cad_softc *, struct cad_dmamem *);
static int	cad_rxbuf_fill(struct cad_softc *, u_int);
static void	cad_rxeof(struct cad_softc *);
static void	cad_txeof(struct cad_softc *);
static int	cad_encap(struct cad_softc *, struct mbuf *);

CFATTACH_DECL_NEW(cad, sizeof(struct cad_softc),
    cad_match, cad_attach, NULL, NULL);

static const struct device_compatible_entry compat_data[] = {
	{ .compat = "cdns,gem" },
	{ .compat = "cdns,macb" },
	{ .compat = "sifive,fu540-c000-gem" },
	{ .compat = "sifive,fu740-c000-gem" },
	DEVICE_COMPAT_EOL
};

static const struct {
	const char		*name;
	enum cad_phy_mode	mode;
} cad_phy_modes[] = {
	{ "gmii",	CAD_PHY_MODE_GMII },
	{ "rgmii",	CAD_PHY_MODE_RGMII },
	{ "rgmii-id",	CAD_PHY_MODE_RGMII_ID },
	{ "rgmii-rxid",	CAD_PHY_MODE_RGMII_RXID },
	{ "rgmii-txid",	CAD_PHY_MODE_RGMII_TXID },
	{ "sgmii",	CAD_PHY_MODE_SGMII },
};

#define CAD_TXDESC32(sc)	((struct cad_desc32 *)(sc)->sc_txdesc)
#define CAD_TXDESC64(sc)	((struct cad_desc64 *)(sc)->sc_txdesc)
#define CAD_RXDESC32(sc)	((struct cad_desc32 *)(sc)->sc_rxdesc)
#define CAD_RXDESC64(sc)	((struct cad_desc64 *)(sc)->sc_rxdesc)

static void
cad_ring_sync(struct cad_softc *sc, struct cad_dmamem *ring, u_int idx,
    int ops)
{
	bus_dmamap_sync(sc->sc_dmat, ring->cdm_map, idx * sc->sc_descsize,
	    sc->sc_descsize, ops);
}

static bool
cad_valid_enaddr(const uint8_t *ea)
{
	static const uint8_t zero[ETHER_ADDR_LEN];

	return memcmp(ea, zero, ETHER_ADDR_LEN) != 0 &&
	    !ETHER_IS_MULTICAST(ea);
}

static void
cad_get_enaddr(struct cad_softc *sc)
{
	const uint8_t *prop;
	uint32_t lo, hi;
	int len;
	u_int i;

	prop = fdtbus_get_prop(sc->sc_phandle, "local-mac-address", &len);
	if (prop != NULL && len == ETHER_ADDR_LEN && cad_valid_enaddr(prop)) {
		memcpy(sc->sc_enaddr, prop, ETHER_ADDR_LEN);
		return;
	}

	for (i = 0; i < GEM_LADDRNUM; i++) {
		lo = HREAD4(sc, GEM_LADDRL(i));
		hi = HREAD4(sc, GEM_LADDRH(i));
		sc->sc_enaddr[0] = lo;
		sc->sc_enaddr[1] = lo >> 8;
		sc->sc_enaddr[2] = lo >> 16;
		sc->sc_enaddr[3] = lo >> 24;
		sc->sc_enaddr[4] = hi;
		sc->sc_enaddr[5] = hi >> 8;
		if (cad_valid_enaddr(sc->sc_enaddr))
			return;
	}

#ifdef __riscv
	const uint64_t c = csr_cycle_read();
#else
	const uint64_t c = cpu_counter();
#endif
	sc->sc_enaddr[0] = 0x02;
	sc->sc_enaddr[1] = 0x00;
	sc->sc_enaddr[2] = c >> 24;
	sc->sc_enaddr[3] = c >> 16;
	sc->sc_enaddr[4] = c >> 8;
	sc->sc_enaddr[5] = c;
	aprint_normal_dev(sc->sc_dev,
	    "no MAC address found, using a generated one\n");
}

static int
cad_match(device_t parent, cfdata_t cf, void *aux)
{
	struct fdt_attach_args * const faa = aux;

	return of_compatible_match(faa->faa_phandle, compat_data);
}

static void
cad_attach(device_t parent, device_t self, void *aux)
{
	struct cad_softc * const sc = device_private(self);
	struct fdt_attach_args * const faa = aux;
	const int phandle = faa->faa_phandle;
	struct ifnet * const ifp = &sc->sc_ec.ec_if;
	struct mii_data * const mii = &sc->sc_mii;
	char intrstr[128];
	const char *phy_mode;
	struct clk *clk;
	bus_addr_t addr;
	bus_size_t size;
	uint32_t rev, ver, val;
	u_int i;
	int phy;

	if (fdtbus_get_reg(phandle, 0, &addr, &size) != 0) {
		aprint_error(": couldn't get registers\n");
		return;
	}
	if (!fdtbus_intr_str(phandle, 0, intrstr, sizeof(intrstr))) {
		aprint_error(": couldn't decode interrupt\n");
		return;
	}

	sc->sc_dev = self;
	sc->sc_phandle = phandle;
	sc->sc_bst = faa->faa_bst;
	sc->sc_dmat = faa->faa_dmat;
	if (bus_space_map(sc->sc_bst, addr, size, 0, &sc->sc_bsh) != 0) {
		aprint_error(": couldn't map registers\n");
		return;
	}

	for (i = 0; (clk = fdtbus_clock_get_index(phandle, i)) != NULL; i++) {
		if (clk_enable(clk) != 0) {
			aprint_error(": couldn't enable clock #%u\n", i);
			return;
		}
	}
	sc->sc_pclk = fdtbus_clock_get(phandle, "pclk");
	sc->sc_txclk = fdtbus_clock_get(phandle, "tx_clk");

	phy = fdtbus_get_phandle(phandle, "phy-handle");
	if (phy > 0 && of_getprop_uint32(phy, "reg", &val) == 0)
		sc->sc_phy_loc = val;
	else
		sc->sc_phy_loc = MII_PHY_ANY;

	sc->sc_phy_mode = CAD_PHY_MODE_RGMII_ID;
	phy_mode = fdtbus_get_string(phandle, "phy-mode");
	if (phy_mode == NULL)
		phy_mode = fdtbus_get_string(phandle, "phy-connection-type");
	for (i = 0; phy_mode != NULL && i < __arraycount(cad_phy_modes); i++) {
		if (strcmp(phy_mode, cad_phy_modes[i].name) == 0) {
			sc->sc_phy_mode = cad_phy_modes[i].mode;
			break;
		}
	}

	rev = HREAD4(sc, GEM_MID);
	ver = __SHIFTOUT(rev, GEM_MID_VERSION);

	sc->sc_descsize = sizeof(struct cad_desc32);
	sc->sc_qmask = 0x1;
	if (ver >= 0x7) {
		val = HREAD4(sc, GEM_CFG6);
		if (val & GEM_CFG6_DMA64) {
			sc->sc_descsize = sizeof(struct cad_desc64);
			sc->sc_dma64 = true;
		}
		sc->sc_qmask |= __SHIFTOUT(val, GEM_CFG6_PRIQ_MASK);

		val = HREAD4(sc, GEM_CFG8);
		sc->sc_ntype1scr = __SHIFTOUT(val, GEM_CFG8_NUM_TYPE1_SCR);
		sc->sc_ntype2scr = __SHIFTOUT(val, GEM_CFG8_NUM_TYPE2_SCR);
	}

	cad_get_enaddr(sc);

	callout_init(&sc->sc_tick, 0);
	callout_setfunc(&sc->sc_tick, cad_tick, sc);

	cad_reset(sc);

	aprint_naive("\n");
	aprint_normal(": Cadence GEM rev 0x%x, %s DMA, queues 0x%x\n", rev,
	    sc->sc_dma64 ? "64-bit" : "32-bit", sc->sc_qmask);

	sc->sc_ih = fdtbus_intr_establish_xname(phandle, 0, IPL_NET, 0,
	    cad_intr, sc, device_xname(self));
	if (sc->sc_ih == NULL) {
		aprint_error_dev(self, "couldn't establish interrupt on %s\n",
		    intrstr);
		return;
	}
	aprint_normal_dev(self, "interrupting on %s\n", intrstr);

	ifp->if_softc = sc;
	strlcpy(ifp->if_xname, device_xname(self), IFNAMSIZ);
	ifp->if_flags = IFF_BROADCAST | IFF_SIMPLEX | IFF_MULTICAST;
	ifp->if_ioctl = cad_ioctl;
	ifp->if_start = cad_start;
	ifp->if_watchdog = cad_watchdog;
	ifp->if_init = cad_init;
	ifp->if_stop = cad_stop;
	IFQ_SET_MAXLEN(&ifp->if_snd, IFQ_MAXLEN);
	IFQ_SET_READY(&ifp->if_snd);
	sc->sc_ec.ec_capabilities |= ETHERCAP_VLAN_MTU;

	sc->sc_ec.ec_mii = mii;
	mii->mii_ifp = ifp;
	mii->mii_readreg = cad_mii_readreg;
	mii->mii_writereg = cad_mii_writereg;
	mii->mii_statchg = cad_mii_statchg;
	ifmedia_init(&mii->mii_media, 0, ether_mediachange, ether_mediastatus);
	mii_attach(self, mii, 0xffffffff, sc->sc_phy_loc, MII_OFFSET_ANY,
	    MIIF_NOISOLATE);
	if (LIST_EMPTY(&mii->mii_phys)) {
		aprint_error_dev(self, "no PHY found\n");
		ifmedia_add(&mii->mii_media, IFM_ETHER | IFM_MANUAL, 0, NULL);
		ifmedia_set(&mii->mii_media, IFM_ETHER | IFM_MANUAL);
	} else {
		ifmedia_set(&mii->mii_media, IFM_ETHER | IFM_AUTO);
	}

#ifdef CAD_DEBUG
	cad_debug_dump(sc, "attach");
#endif

	if_attach(ifp);
	if_deferred_start_init(ifp, NULL);
	ether_ifattach(ifp, sc->sc_enaddr);
	rnd_attach_source(&sc->sc_rnd_source, device_xname(self),
	    RND_TYPE_NET, RND_FLAG_DEFAULT);
}

static int
cad_ioctl(struct ifnet *ifp, u_long cmd, void *data)
{
	struct cad_softc * const sc = ifp->if_softc;
	int error, s;

	s = splnet();
	error = ether_ioctl(ifp, cmd, data);
	if (error == ENETRESET) {
		error = 0;
		if (cmd == SIOCADDMULTI || cmd == SIOCDELMULTI) {
			if (ifp->if_flags & IFF_RUNNING)
				cad_iff(sc);
		}
	}
	splx(s);

	return error;
}

static void
cad_reset(struct cad_softc *sc)
{
	static const u_int mdcclk_divs[] = {
		8, 16, 32, 48, 64, 96, 128, 224
	};
	u_int freq, i;
	uint32_t div, netcfg;

	HWRITE4(sc, GEM_NETCTL, 0);
	HWRITE4(sc, GEM_IDR, ~0U);
	HWRITE4(sc, GEM_RXSR, 0);
	HWRITE4(sc, GEM_TXSR, 0);
	if (sc->sc_dma64) {
		HWRITE4(sc, GEM_RXQBASEHI, 0);
		HWRITE4(sc, GEM_TXQBASEHI, 0);
	}
	HWRITE4(sc, GEM_RXQBASE, 0);
	HWRITE4(sc, GEM_TXQBASE, 0);

	for (i = 1; i < GEM_MAX_PRIQ; i++) {
		if (sc->sc_qmask & (1U << i)) {
			if (i < 8)
				HWRITE4(sc, GEM_RXQ1BASE(i - 1), 0);
			else
				HWRITE4(sc, GEM_RXQ8BASE(i - 8), 0);
			HWRITE4(sc, GEM_TXQ1BASE(i - 1), 0);
		}
	}

	for (i = 0; i < sc->sc_ntype1scr; i++)
		HWRITE4(sc, GEM_SCR_TYPE1(i), 0);
	for (i = 0; i < sc->sc_ntype2scr; i++)
		HWRITE4(sc, GEM_SCR_TYPE2(i), 0);

	freq = sc->sc_pclk != NULL ? clk_get_rate(sc->sc_pclk) : 0;
	if (freq == 0)
		div = __arraycount(mdcclk_divs) - 1;
	else {
		for (div = 0; div < __arraycount(mdcclk_divs) - 1; div++) {
			if (freq / mdcclk_divs[div] <= 2500000)
				break;
		}
	}

	netcfg = HREAD4(sc, GEM_NETCFG);
	netcfg &= ~GEM_NETCFG_MDCCLKDIV;
	netcfg |= __SHIFTIN(div, GEM_NETCFG_MDCCLKDIV);
	if (__SHIFTOUT(HREAD4(sc, GEM_MID), GEM_MID_VERSION) >= 0x7) {
		const uint32_t dbw = __SHIFTOUT(HREAD4(sc, GEM_CFG1),
		    GEM_CFG1_DBW);

		netcfg &= ~GEM_NETCFG_DBW;
		if (dbw & 4)
			netcfg |= __SHIFTIN(GEM_NETCFG_DBW_128, GEM_NETCFG_DBW);
		else if (dbw & 2)
			netcfg |= __SHIFTIN(GEM_NETCFG_DBW_64, GEM_NETCFG_DBW);
	}
	HWRITE4(sc, GEM_NETCFG, netcfg);

	sc->sc_netctl = GEM_NETCTL_MDEN;
	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl);
}

static int
cad_init(struct ifnet *ifp)
{
	struct cad_softc * const sc = ifp->if_softc;
	struct cad_buf *rxb, *txb;
	uint64_t addr;
	u_int i, nrxd, ntxd;
	uint32_t val;
	int error;

	if (ifp->if_flags & IFF_RUNNING)
		cad_stop(ifp, 0);

	ntxd = CAD_NTXDESC;
	nrxd = CAD_NRXDESC;

	if (sc->sc_qmask & ~1U) {
		ntxd++;
		nrxd++;
	}

	sc->sc_txring = cad_dmamem_alloc(sc, ntxd * sc->sc_descsize,
	    sc->sc_descsize);
	if (sc->sc_txring == NULL)
		return ENOMEM;
	sc->sc_txdesc = sc->sc_txring->cdm_kva;

	sc->sc_txbuf = kmem_zalloc(sizeof(*sc->sc_txbuf) * CAD_NTXDESC,
	    KM_SLEEP);
	for (i = 0; i < ntxd; i++) {
		uint32_t status = GEM_TXD_USED;

		if (i < CAD_NTXDESC) {
			txb = &sc->sc_txbuf[i];
			error = bus_dmamap_create(sc->sc_dmat, MCLBYTES,
			    CAD_NTXSEGS, MCLBYTES, 0, BUS_DMA_WAITOK,
			    &txb->bf_map);
			if (error != 0)
				goto fail;
			if (i == CAD_NTXDESC - 1)
				status |= GEM_TXD_WRAP;
		} else {
			status |= GEM_TXD_WRAP;
		}
		if (sc->sc_dma64) {
			CAD_TXDESC64(sc)[i].d_addrhi = 0;
			CAD_TXDESC64(sc)[i].d_addrlo = 0;
			CAD_TXDESC64(sc)[i].d_status = status;
		} else {
			CAD_TXDESC32(sc)[i].d_addr = 0;
			CAD_TXDESC32(sc)[i].d_status = status;
		}
	}
	sc->sc_tx_prod = 0;
	sc->sc_tx_cons = 0;
	sc->sc_tx_free = CAD_NTXDESC;

	bus_dmamap_sync(sc->sc_dmat, sc->sc_txring->cdm_map, 0,
	    sc->sc_txring->cdm_size,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	addr = sc->sc_txring->cdm_map->dm_segs[0].ds_addr;
	if (sc->sc_dma64)
		HWRITE4(sc, GEM_TXQBASEHI, addr >> 32);
	HWRITE4(sc, GEM_TXQBASE, addr);

	addr += CAD_NTXDESC * sc->sc_descsize;
	for (i = 1; i < GEM_MAX_PRIQ; i++) {
		if (sc->sc_qmask & (1U << i))
			HWRITE4(sc, GEM_TXQ1BASE(i - 1),
			    addr | GEM_TXQ1BASE_DISABLE);
	}

	sc->sc_rxring = cad_dmamem_alloc(sc, nrxd * sc->sc_descsize,
	    sc->sc_descsize);
	if (sc->sc_rxring == NULL) {
		error = ENOMEM;
		goto fail;
	}
	sc->sc_rxdesc = sc->sc_rxring->cdm_kva;

	sc->sc_rxbuf = kmem_zalloc(sizeof(*sc->sc_rxbuf) * CAD_NRXDESC,
	    KM_SLEEP);
	for (i = 0; i < CAD_NRXDESC; i++) {
		rxb = &sc->sc_rxbuf[i];
		error = bus_dmamap_create(sc->sc_dmat, MCLBYTES, 1, MCLBYTES,
		    0, BUS_DMA_WAITOK, &rxb->bf_map);
		if (error != 0)
			goto fail;
		error = cad_rxbuf_fill(sc, i);
		if (error != 0)
			goto fail;
	}
	for (; i < nrxd; i++) {
		if (sc->sc_dma64) {
			CAD_RXDESC64(sc)[i].d_addrhi = 0;
			CAD_RXDESC64(sc)[i].d_addrlo =
			    GEM_RXD_ADDR_USED | GEM_RXD_ADDR_WRAP;
		} else {
			CAD_RXDESC32(sc)[i].d_addr =
			    GEM_RXD_ADDR_USED | GEM_RXD_ADDR_WRAP;
		}
	}
	sc->sc_rx_cons = 0;

	bus_dmamap_sync(sc->sc_dmat, sc->sc_rxring->cdm_map, 0,
	    sc->sc_rxring->cdm_size,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	addr = sc->sc_rxring->cdm_map->dm_segs[0].ds_addr;
	if (sc->sc_dma64)
		HWRITE4(sc, GEM_RXQBASEHI, addr >> 32);
	HWRITE4(sc, GEM_RXQBASE, addr);

	addr += sc->sc_descsize * CAD_NRXDESC;
	for (i = 1; i < GEM_MAX_PRIQ; i++) {
		if (sc->sc_qmask & (1U << i)) {
			if (i < 8)
				HWRITE4(sc, GEM_RXQ1BASE(i - 1),
				    addr | GEM_RXQ1BASE_DISABLE);
			else
				HWRITE4(sc, GEM_RXQ8BASE(i - 8),
				    addr | GEM_RXQ8BASE_DISABLE);
		}
	}

	memcpy(sc->sc_enaddr, CLLADDR(ifp->if_sadl), ETHER_ADDR_LEN);
	HWRITE4(sc, GEM_LADDRL(0), sc->sc_enaddr[0] |
	    ((uint32_t)sc->sc_enaddr[1] << 8) |
	    ((uint32_t)sc->sc_enaddr[2] << 16) |
	    ((uint32_t)sc->sc_enaddr[3] << 24));
	HWRITE4(sc, GEM_LADDRH(0), sc->sc_enaddr[4] |
	    ((uint32_t)sc->sc_enaddr[5] << 8));
	for (i = 1; i < GEM_LADDRNUM; i++) {
		HWRITE4(sc, GEM_LADDRL(i), 0);
		HWRITE4(sc, GEM_LADDRH(i), 0);
	}

	cad_iff(sc);

	if (sc->sc_txclk != NULL) {
		clk_set_rate(sc->sc_txclk, 2500000);
		clk_enable(sc->sc_txclk);
		delay(1000);
	}

	val = HREAD4(sc, GEM_NETCFG);
	val |= GEM_NETCFG_FCSREM | GEM_NETCFG_1000 | GEM_NETCFG_100 |
	    GEM_NETCFG_FDEN | GEM_NETCFG_1536RXEN;
	val &= ~(GEM_NETCFG_RXCSUMEN | GEM_NETCFG_BCASTDI);
	val &= ~GEM_NETCFG_RXOFFS;
	val |= __SHIFTIN(ETHER_ALIGN, GEM_NETCFG_RXOFFS);
	if (sc->sc_phy_mode == CAD_PHY_MODE_SGMII)
		val |= GEM_NETCFG_SGMIIEN | GEM_NETCFG_PCSSEL;
	else
		val &= ~(GEM_NETCFG_SGMIIEN | GEM_NETCFG_PCSSEL);
	HWRITE4(sc, GEM_NETCFG, val);

	val = HREAD4(sc, GEM_DMACR);
	if (sc->sc_dma64)
		val |= GEM_DMACR_DMA64;
	else
		val &= ~GEM_DMACR_DMA64;
#if BYTE_ORDER == BIG_ENDIAN
	val |= GEM_DMACR_ES_DESCR;
#else
	val &= ~GEM_DMACR_ES_DESCR;
#endif
	val &= ~(GEM_DMACR_ES_PDATA | GEM_DMACR_TXCSUMEN);
	val |= GEM_DMACR_AHBDISC | GEM_DMACR_TXSIZE;
	val &= ~GEM_DMACR_RXSIZE;
	val |= __SHIFTIN(GEM_DMACR_RXSIZE_8K, GEM_DMACR_RXSIZE);
	val &= ~GEM_DMACR_RXBUF;
	val |= __SHIFTIN(MCLBYTES / 64, GEM_DMACR_RXBUF);
	val &= ~GEM_DMACR_BLEN;
	val |= __SHIFTIN(GEM_DMACR_BLEN_16, GEM_DMACR_BLEN);
	HWRITE4(sc, GEM_DMACR, val);

	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl | GEM_NETCTL_STATCLR);

	sc->sc_netctl |= GEM_NETCTL_RXEN | GEM_NETCTL_TXEN;
	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl);

	HWRITE4(sc, GEM_IER, GEM_IXR_HRESP | GEM_IXR_RXOVR | GEM_IXR_RXDONE |
	    GEM_IXR_TXDONE);

	if (!LIST_EMPTY(&sc->sc_mii.mii_phys))
		mii_mediachg(&sc->sc_mii);

	ifp->if_flags |= IFF_RUNNING;
	callout_schedule(&sc->sc_tick, hz);
#ifdef CAD_DEBUG
	cad_debug_dump(sc, "init");
#endif

	return 0;

fail:
	cad_stop(ifp, 0);
	return error;
}

static void
cad_stop(struct ifnet *ifp, int disable)
{
	struct cad_softc * const sc = ifp->if_softc;
	struct cad_buf *rxb, *txb;
	u_int i, timeout;

	ifp->if_flags &= ~IFF_RUNNING;
	ifp->if_timer = 0;

	callout_stop(&sc->sc_tick);

	sc->sc_netctl &= ~(GEM_NETCTL_TXEN | GEM_NETCTL_RXEN);
	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl);

	HWRITE4(sc, GEM_IDR, ~0U);

	for (timeout = 1000; timeout > 0; timeout--) {
		if ((HREAD4(sc, GEM_TXSR) & GEM_TXSR_TXGO) == 0)
			break;
		delay(10);
	}
	if (timeout == 0)
		device_printf(sc->sc_dev, "transmitter not idle\n");

	mii_down(&sc->sc_mii);

	if (sc->sc_txclk != NULL)
		clk_disable(sc->sc_txclk);

	cad_reset(sc);

	if (sc->sc_txbuf != NULL) {
		for (i = 0; i < CAD_NTXDESC; i++) {
			txb = &sc->sc_txbuf[i];
			if (txb->bf_map == NULL)
				continue;
			if (txb->bf_m != NULL) {
				bus_dmamap_sync(sc->sc_dmat, txb->bf_map, 0,
				    txb->bf_map->dm_mapsize,
				    BUS_DMASYNC_POSTWRITE);
				bus_dmamap_unload(sc->sc_dmat, txb->bf_map);
				m_freem(txb->bf_m);
			}
			bus_dmamap_destroy(sc->sc_dmat, txb->bf_map);
		}
		kmem_free(sc->sc_txbuf, sizeof(*sc->sc_txbuf) * CAD_NTXDESC);
		sc->sc_txbuf = NULL;
	}
	if (sc->sc_txring != NULL) {
		cad_dmamem_free(sc, sc->sc_txring);
		sc->sc_txring = NULL;
		sc->sc_txdesc = NULL;
	}

	if (sc->sc_rxbuf != NULL) {
		for (i = 0; i < CAD_NRXDESC; i++) {
			rxb = &sc->sc_rxbuf[i];
			if (rxb->bf_map == NULL)
				continue;
			if (rxb->bf_m != NULL) {
				bus_dmamap_sync(sc->sc_dmat, rxb->bf_map, 0,
				    rxb->bf_map->dm_mapsize,
				    BUS_DMASYNC_POSTREAD);
				bus_dmamap_unload(sc->sc_dmat, rxb->bf_map);
				m_freem(rxb->bf_m);
			}
			bus_dmamap_destroy(sc->sc_dmat, rxb->bf_map);
		}
		kmem_free(sc->sc_rxbuf, sizeof(*sc->sc_rxbuf) * CAD_NRXDESC);
		sc->sc_rxbuf = NULL;
	}
	if (sc->sc_rxring != NULL) {
		cad_dmamem_free(sc, sc->sc_rxring);
		sc->sc_rxring = NULL;
		sc->sc_rxdesc = NULL;
	}
}

static uint8_t
cad_hash_mac(const uint8_t *eaddr)
{
	uint64_t val = 0;
	uint8_t hash = 0;
	int i;

	for (i = ETHER_ADDR_LEN - 1; i >= 0; i--)
		val = (val << 8) | eaddr[i];

	for (i = 0; i < 8; i++) {
		hash ^= val;
		val >>= 6;
	}

	return hash & 0x3f;
}

static void
cad_iff(struct cad_softc *sc)
{
	struct ethercom * const ec = &sc->sc_ec;
	struct ifnet * const ifp = &ec->ec_if;
	struct ether_multi *enm;
	struct ether_multistep step;
	uint64_t hash;
	uint32_t netcfg;

	netcfg = HREAD4(sc, GEM_NETCFG);
	netcfg &= ~GEM_NETCFG_UCASTHASHEN;

	ifp->if_flags &= ~IFF_ALLMULTI;

	if (ifp->if_flags & IFF_PROMISC) {
		netcfg |= GEM_NETCFG_COPYALL;
		netcfg &= ~GEM_NETCFG_MCASTHASHEN;
	} else {
		netcfg &= ~GEM_NETCFG_COPYALL;
		netcfg |= GEM_NETCFG_MCASTHASHEN;

		hash = 0;
		ETHER_LOCK(ec);
		ETHER_FIRST_MULTI(step, ec, enm);
		while (enm != NULL) {
			if (memcmp(enm->enm_addrlo, enm->enm_addrhi,
			    ETHER_ADDR_LEN) != 0) {
				ifp->if_flags |= IFF_ALLMULTI;
				hash = ~0ULL;
				break;
			}
			hash |= 1ULL << cad_hash_mac(enm->enm_addrlo);
			ETHER_NEXT_MULTI(step, enm);
		}
		ETHER_UNLOCK(ec);

		HWRITE4(sc, GEM_HASHL, hash);
		HWRITE4(sc, GEM_HASHH, hash >> 32);
	}

	HWRITE4(sc, GEM_NETCFG, netcfg);
}

static void
cad_start(struct ifnet *ifp)
{
	struct cad_softc * const sc = ifp->if_softc;
	struct mbuf *m;
	int used;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;

	for (;;) {
		if (sc->sc_tx_free <= CAD_NTXSEGS)
			break;

		IFQ_DEQUEUE(&ifp->if_snd, m);
		if (m == NULL)
			break;

		used = cad_encap(sc, m);
		if (used == 0) {
			if_statinc(ifp, if_oerrors);
			m_freem(m);
			continue;
		}
		sc->sc_tx_free -= used;

		bpf_mtap(ifp, m, BPF_D_OUT);
		ifp->if_timer = 5;
	}

	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl | GEM_NETCTL_STARTTX);
}

static void
cad_watchdog(struct ifnet *ifp)
{
	struct cad_softc * const sc = ifp->if_softc;

	ifp->if_timer = 0;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;

	if (sc->sc_tx_cons == sc->sc_tx_prod)
		return;

	HWRITE4(sc, GEM_NETCTL, sc->sc_netctl | GEM_NETCTL_STARTTX);
}

static int
cad_encap(struct cad_softc *sc, struct mbuf *m)
{
	struct cad_buf *txb;
	bus_dmamap_t map;
	u_int head, idx, nsegs;
	uint32_t status;
	int i;

	head = sc->sc_tx_prod;

	txb = &sc->sc_txbuf[head];
	map = txb->bf_map;

	if (bus_dmamap_load_mbuf(sc->sc_dmat, map, m, BUS_DMA_NOWAIT) != 0) {
		struct mbuf *mn = m_defrag(m, M_NOWAIT);

		if (mn == NULL || bus_dmamap_load_mbuf(sc->sc_dmat, map, m,
		    BUS_DMA_NOWAIT) != 0)
			return 0;
	}

	bus_dmamap_sync(sc->sc_dmat, map, 0, map->dm_mapsize,
	    BUS_DMASYNC_PREWRITE);

	nsegs = map->dm_nsegs;
	KASSERT(nsegs > 0);

	txb->bf_m = m;

	for (i = nsegs - 1; i >= 0; i--) {
		idx = (head + i) % CAD_NTXDESC;

		status = map->dm_segs[i].ds_len & GEM_TXD_LEN_MASK;
		if (i == (int)nsegs - 1)
			status |= GEM_TXD_LAST;
		if (idx == CAD_NTXDESC - 1)
			status |= GEM_TXD_WRAP;

		if (sc->sc_dma64) {
			const uint64_t addr = map->dm_segs[i].ds_addr;

			CAD_TXDESC64(sc)[idx].d_addrlo = addr;
			CAD_TXDESC64(sc)[idx].d_addrhi = addr >> 32;
		} else {
			CAD_TXDESC32(sc)[idx].d_addr =
			    map->dm_segs[i].ds_addr;
		}

		cad_ring_sync(sc, sc->sc_txring, idx,
		    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

		if (sc->sc_dma64)
			CAD_TXDESC64(sc)[idx].d_status = status;
		else
			CAD_TXDESC32(sc)[idx].d_status = status;

		cad_ring_sync(sc, sc->sc_txring, idx,
		    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	}

	sc->sc_tx_prod = (head + nsegs) % CAD_NTXDESC;

	return nsegs;
}

static int
cad_intr(void *arg)
{
	struct cad_softc * const sc = arg;
	struct ifnet * const ifp = &sc->sc_ec.ec_if;
	uint32_t isr;

	isr = HREAD4(sc, GEM_ISR);
	if (isr == 0)
		return 0;
	HWRITE4(sc, GEM_ISR, isr);

	if (isr & GEM_IXR_RXDONE)
		cad_rxeof(sc);
	if (isr & GEM_IXR_TXDONE)
		cad_txeof(sc);

	if (isr & GEM_IXR_RXOVR)
		if_statinc(ifp, if_ierrors);

	if (isr & GEM_IXR_HRESP) {
		sc->sc_netctl &= ~(GEM_NETCTL_TXEN | GEM_NETCTL_RXEN);
		HWRITE4(sc, GEM_NETCTL, sc->sc_netctl);
		HWRITE4(sc, GEM_IDR, ~0U);
		device_printf(sc->sc_dev, "hresp error, interface stopped\n");
	}

	rnd_add_uint32(&sc->sc_rnd_source, isr);

	return 1;
}

static int
cad_rxbuf_fill(struct cad_softc *sc, u_int idx)
{
	struct cad_buf * const rxb = &sc->sc_rxbuf[idx];
	struct mbuf *m;
	uint64_t addr;

	m = m_getcl(M_DONTWAIT, MT_DATA, M_PKTHDR);
	if (m == NULL)
		return ENOBUFS;
	m->m_len = m->m_pkthdr.len = MCLBYTES;

	if (bus_dmamap_load_mbuf(sc->sc_dmat, rxb->bf_map, m,
	    BUS_DMA_READ | BUS_DMA_NOWAIT) != 0) {
		m_freem(m);
		return ENOBUFS;
	}
	bus_dmamap_sync(sc->sc_dmat, rxb->bf_map, 0,
	    rxb->bf_map->dm_mapsize, BUS_DMASYNC_PREREAD);
	rxb->bf_m = m;

	addr = rxb->bf_map->dm_segs[0].ds_addr;
	KASSERT((addr & (GEM_RXD_ADDR_WRAP | GEM_RXD_ADDR_USED)) == 0);
	if (idx == CAD_NRXDESC - 1)
		addr |= GEM_RXD_ADDR_WRAP;

	if (sc->sc_dma64) {
		CAD_RXDESC64(sc)[idx].d_addrhi = addr >> 32;
		CAD_RXDESC64(sc)[idx].d_status = 0;
	} else {
		CAD_RXDESC32(sc)[idx].d_status = 0;
	}

	cad_ring_sync(sc, sc->sc_rxring, idx,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	if (sc->sc_dma64)
		CAD_RXDESC64(sc)[idx].d_addrlo = addr;
	else
		CAD_RXDESC32(sc)[idx].d_addr = addr;

	cad_ring_sync(sc, sc->sc_rxring, idx,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);

	return 0;
}

static void
cad_rxbuf_reuse(struct cad_softc *sc, u_int idx)
{
	struct cad_buf * const rxb = &sc->sc_rxbuf[idx];
	uint64_t addr;

	bus_dmamap_sync(sc->sc_dmat, rxb->bf_map, 0,
	    rxb->bf_map->dm_mapsize, BUS_DMASYNC_PREREAD);

	addr = rxb->bf_map->dm_segs[0].ds_addr;
	if (idx == CAD_NRXDESC - 1)
		addr |= GEM_RXD_ADDR_WRAP;

	if (sc->sc_dma64)
		CAD_RXDESC64(sc)[idx].d_status = 0;
	else
		CAD_RXDESC32(sc)[idx].d_status = 0;
	cad_ring_sync(sc, sc->sc_rxring, idx,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
	if (sc->sc_dma64)
		CAD_RXDESC64(sc)[idx].d_addrlo = addr;
	else
		CAD_RXDESC32(sc)[idx].d_addr = addr;
	cad_ring_sync(sc, sc->sc_rxring, idx,
	    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
}

static void
cad_rxeof(struct cad_softc *sc)
{
	struct ifnet * const ifp = &sc->sc_ec.ec_if;
	struct cad_buf *rxb;
	struct mbuf *m;
	uint32_t addr, status;
	u_int idx, len;

	for (idx = sc->sc_rx_cons;; idx = (idx + 1) % CAD_NRXDESC) {
		cad_ring_sync(sc, sc->sc_rxring, idx,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);

		if (sc->sc_dma64)
			addr = CAD_RXDESC64(sc)[idx].d_addrlo;
		else
			addr = CAD_RXDESC32(sc)[idx].d_addr;
		if ((addr & GEM_RXD_ADDR_USED) == 0)
			break;

		if (sc->sc_dma64)
			status = CAD_RXDESC64(sc)[idx].d_status;
		else
			status = CAD_RXDESC32(sc)[idx].d_status;
		len = status & GEM_RXD_LEN_MASK;

		rxb = &sc->sc_rxbuf[idx];

		if ((status & (GEM_RXD_SOF | GEM_RXD_EOF)) !=
		    (GEM_RXD_SOF | GEM_RXD_EOF) ||
		    len + ETHER_ALIGN > MCLBYTES) {
			if_statinc(ifp, if_ierrors);
			cad_rxbuf_reuse(sc, idx);
			continue;
		}

		bus_dmamap_sync(sc->sc_dmat, rxb->bf_map, 0,
		    rxb->bf_map->dm_mapsize, BUS_DMASYNC_POSTREAD);
		bus_dmamap_unload(sc->sc_dmat, rxb->bf_map);
		m = rxb->bf_m;
		rxb->bf_m = NULL;

		if (cad_rxbuf_fill(sc, idx) != 0) {
			if_statinc(ifp, if_ierrors);
			if (bus_dmamap_load_mbuf(sc->sc_dmat, rxb->bf_map, m,
			    BUS_DMA_READ | BUS_DMA_NOWAIT) != 0)
				panic("%s: can't reload rx mbuf",
				    device_xname(sc->sc_dev));
			rxb->bf_m = m;
			cad_rxbuf_reuse(sc, idx);
			continue;
		}

		m_adj(m, ETHER_ALIGN);
		m->m_len = m->m_pkthdr.len = len;
		m_set_rcvif(m, ifp);

		if_percpuq_enqueue(ifp->if_percpuq, m);
	}

	sc->sc_rx_cons = idx;
}

static void
cad_txeof(struct cad_softc *sc)
{
	struct ifnet * const ifp = &sc->sc_ec.ec_if;
	struct cad_buf *txb;
	u_int idx, nsegs;
	uint32_t status;

	idx = sc->sc_tx_cons;

	while (idx != sc->sc_tx_prod) {
		cad_ring_sync(sc, sc->sc_txring, idx,
		    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);

		if (sc->sc_dma64)
			status = CAD_TXDESC64(sc)[idx].d_status;
		else
			status = CAD_TXDESC32(sc)[idx].d_status;
		if ((status & GEM_TXD_USED) == 0)
			break;

		if (status & (GEM_TXD_RLIMIT | GEM_TXD_CORRUPT |
		    GEM_TXD_LCOLL | GEM_TXD_CSUMERR_MASK))
			if_statinc(ifp, if_oerrors);
		else
			if_statinc(ifp, if_opackets);

		txb = &sc->sc_txbuf[idx];
		nsegs = txb->bf_map->dm_nsegs;
		KASSERT(nsegs > 0);

		bus_dmamap_sync(sc->sc_dmat, txb->bf_map, 0,
		    txb->bf_map->dm_mapsize, BUS_DMASYNC_POSTWRITE);
		bus_dmamap_unload(sc->sc_dmat, txb->bf_map);

		m_freem(txb->bf_m);
		txb->bf_m = NULL;

		sc->sc_tx_free += nsegs;
		for (;;) {
			idx = (idx + 1) % CAD_NTXDESC;

			nsegs--;
			if (nsegs == 0)
				break;

			cad_ring_sync(sc, sc->sc_txring, idx,
			    BUS_DMASYNC_POSTREAD | BUS_DMASYNC_POSTWRITE);
			if (sc->sc_dma64)
				CAD_TXDESC64(sc)[idx].d_status |= GEM_TXD_USED;
			else
				CAD_TXDESC32(sc)[idx].d_status |= GEM_TXD_USED;
			cad_ring_sync(sc, sc->sc_txring, idx,
			    BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
		}
	}

	sc->sc_tx_cons = idx;
	if (sc->sc_tx_cons == sc->sc_tx_prod)
		ifp->if_timer = 0;

	if_schedule_deferred_start(ifp);
}

static void
cad_tick(void *arg)
{
	struct cad_softc * const sc = arg;
	struct ifnet * const ifp = &sc->sc_ec.ec_if;
	int s;

	if ((ifp->if_flags & IFF_RUNNING) == 0)
		return;

	s = splnet();
	mii_tick(&sc->sc_mii);
#ifdef CAD_DEBUG
	{
		struct mii_softc *child = LIST_FIRST(&sc->sc_mii.mii_phys);
		uint16_t bmsr;

		if (child != NULL &&
		    cad_mii_readreg(sc->sc_dev, child->mii_phy, MII_BMSR,
		    &bmsr) == 0 &&
		    ((bmsr ^ sc->sc_dbg_bmsr) & BMSR_LINK) != 0)
			cad_debug_dump(sc, "link change");
	}
#endif
	splx(s);

	callout_schedule(&sc->sc_tick, hz);
}

#ifdef CAD_DEBUG
#define GEM_PCSCTL			0x0200
#define GEM_PCSSR			0x0204
#define GEM_PCSANADV			0x0210
#define GEM_PCSANLPA			0x0214

static void
cad_debug_dump(struct cad_softc *sc, const char *why)
{
	static const int regs[] = { MII_BMCR, MII_BMSR, MII_ANAR, MII_ANLPAR,
	    MII_GTCR, MII_GTSR, 0x17, 0x1b, 0x1c };
	struct mii_softc *child = LIST_FIRST(&sc->sc_mii.mii_phys);
	uint16_t val;
	u_int i;

	device_printf(sc->sc_dev, "%s: netctl %08x netcfg %08x netsr %08x "
	    "pcsctl %08x pcssr %08x pcsadv %08x pcslpa %08x\n", why,
	    HREAD4(sc, GEM_NETCTL), HREAD4(sc, GEM_NETCFG),
	    HREAD4(sc, GEM_NETSR), HREAD4(sc, GEM_PCSCTL),
	    HREAD4(sc, GEM_PCSSR), HREAD4(sc, GEM_PCSANADV),
	    HREAD4(sc, GEM_PCSANLPA));
	if (child == NULL)
		return;
	device_printf(sc->sc_dev, "%s: phy %d", why, child->mii_phy);
	for (i = 0; i < __arraycount(regs); i++) {
		if (cad_mii_readreg(sc->sc_dev, child->mii_phy, regs[i],
		    &val) != 0) {
			printf(" r%02x ?", regs[i]);
			continue;
		}
		printf(" r%02x %04x", regs[i], val);
		if (regs[i] == MII_BMSR) {
			cad_mii_readreg(sc->sc_dev, child->mii_phy, MII_BMSR,
			    &val);
			sc->sc_dbg_bmsr = val;
			printf("/%04x", val);
		}
	}
	printf("\n");
}
#endif

static int
cad_mii_wait(struct cad_softc *sc)
{
	int timeout;

	for (timeout = 10000; timeout > 0; timeout--) {
		if (HREAD4(sc, GEM_NETSR) & GEM_NETSR_PHY_MGMT_IDLE)
			return 0;
		delay(10);
	}
	return ETIMEDOUT;
}

static int
cad_mii_oper(struct cad_softc *sc, int phy_no, int reg, uint32_t oper)
{
	oper |= __SHIFTIN(phy_no, GEM_PHYMNTNC_ADDR);
	oper |= __SHIFTIN(reg, GEM_PHYMNTNC_REG);
	oper |= GEM_PHYMNTNC_CLAUSE_22 | GEM_PHYMNTNC_MUST_10;

	if (cad_mii_wait(sc) != 0) {
		device_printf(sc->sc_dev, "MII bus idle timeout\n");
		return ETIMEDOUT;
	}

	HWRITE4(sc, GEM_PHYMNTNC, oper);

	if (cad_mii_wait(sc) != 0) {
		device_printf(sc->sc_dev, "MII bus operation timeout\n");
		return ETIMEDOUT;
	}
	return 0;
}

static int
cad_mii_readreg(device_t self, int phy_no, int reg, uint16_t *val)
{
	struct cad_softc * const sc = device_private(self);
	int error;

	error = cad_mii_oper(sc, phy_no, reg, GEM_PHYMNTNC_OP_READ);
	if (error != 0)
		return error;

	*val = HREAD4(sc, GEM_PHYMNTNC) & GEM_PHYMNTNC_DATA;

	if (reg == MII_EXTSR)
		*val &= ~EXTSR_1000THDX;

	return 0;
}

static int
cad_mii_writereg(device_t self, int phy_no, int reg, uint16_t val)
{
	struct cad_softc * const sc = device_private(self);

	return cad_mii_oper(sc, phy_no, reg, GEM_PHYMNTNC_OP_WRITE |
	    __SHIFTIN(val, GEM_PHYMNTNC_DATA));
}

static void
cad_mii_statchg(struct ifnet *ifp)
{
	struct cad_softc * const sc = ifp->if_softc;
	struct mii_data * const mii = &sc->sc_mii;
	uint32_t netcfg;
	u_int tx_freq;

	netcfg = HREAD4(sc, GEM_NETCFG);
	if (mii->mii_media_active & IFM_FDX)
		netcfg |= GEM_NETCFG_FDEN;
	else
		netcfg &= ~GEM_NETCFG_FDEN;

	netcfg &= ~(GEM_NETCFG_100 | GEM_NETCFG_1000);
	switch (IFM_SUBTYPE(mii->mii_media_active)) {
	default:
		tx_freq = 2500000;
		break;
	case IFM_100_TX:
		netcfg |= GEM_NETCFG_100;
		tx_freq = 25000000;
		break;
	case IFM_1000_T:
		netcfg |= GEM_NETCFG_100 | GEM_NETCFG_1000;
		tx_freq = 125000000;
		break;
	}

	HWRITE4(sc, GEM_NETCFG, netcfg);

	if (sc->sc_txclk != NULL)
		clk_set_rate(sc->sc_txclk, tx_freq);
}

static struct cad_dmamem *
cad_dmamem_alloc(struct cad_softc *sc, bus_size_t size, bus_size_t align)
{
	struct cad_dmamem *cdm;
	const bus_size_t boundary = sc->sc_dma64 ? (1ULL << 32) : 0;
	int nsegs;

	cdm = kmem_zalloc(sizeof(*cdm), KM_SLEEP);
	cdm->cdm_size = size;

	if (bus_dmamap_create(sc->sc_dmat, size, 1, size, boundary,
	    BUS_DMA_WAITOK, &cdm->cdm_map) != 0)
		goto cdmfree;
	if (bus_dmamem_alloc(sc->sc_dmat, size, align, boundary,
	    &cdm->cdm_seg, 1, &nsegs, BUS_DMA_WAITOK) != 0)
		goto destroy;
	if (bus_dmamem_map(sc->sc_dmat, &cdm->cdm_seg, nsegs, size,
	    &cdm->cdm_kva, BUS_DMA_WAITOK | BUS_DMA_COHERENT) != 0)
		goto free;
	if (bus_dmamap_load(sc->sc_dmat, cdm->cdm_map, cdm->cdm_kva, size,
	    NULL, BUS_DMA_WAITOK) != 0)
		goto unmap;
	memset(cdm->cdm_kva, 0, size);
	return cdm;

unmap:
	bus_dmamem_unmap(sc->sc_dmat, cdm->cdm_kva, size);
free:
	bus_dmamem_free(sc->sc_dmat, &cdm->cdm_seg, 1);
destroy:
	bus_dmamap_destroy(sc->sc_dmat, cdm->cdm_map);
cdmfree:
	kmem_free(cdm, sizeof(*cdm));
	return NULL;
}

static void
cad_dmamem_free(struct cad_softc *sc, struct cad_dmamem *cdm)
{
	bus_dmamap_unload(sc->sc_dmat, cdm->cdm_map);
	bus_dmamem_unmap(sc->sc_dmat, cdm->cdm_kva, cdm->cdm_size);
	bus_dmamem_free(sc->sc_dmat, &cdm->cdm_seg, 1);
	bus_dmamap_destroy(sc->sc_dmat, cdm->cdm_map);
	kmem_free(cdm, sizeof(*cdm));
}
