// SPDX-License-Identifier: BSD-2-Clause
/*
 * Microchip PolarFire SoC / PIC64GX MSS clock configuration ("clkcfg").
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/kmem.h>
#include <sys/mutex.h>
#include <sys/systm.h>

#include <dev/clk/clk_backend.h>
#include <dev/fdt/fdtvar.h>

#define	SYSREG_CLOCK_CONFIG_CR	0x008
#define	 CLOCK_CONFIG_CR_CPU_DIV	__BITS(1,0)
#define	 CLOCK_CONFIG_CR_AXI_DIV	__BITS(3,2)
#define	 CLOCK_CONFIG_CR_AHB_DIV	__BITS(5,4)
#define	SYSREG_SUBBLK_CLOCK_CR	0x084
#define	SYSREG_SOFT_RESET_CR	0x088

#define	PLL_REF_FB		0x008
#define	 PLL_REF_FB_RFDIV	__BITS(13,8)
#define	PLL_FRACN		0x00c
#define	 PLL_FRACN_EN		__BIT(0)
#define	PLL_DIV_0_1		0x010
#define	 PLL_DIV_POST0DIV	__BITS(14,8)
#define	 PLL_DIV_POST1DIV	__BITS(30,24)
#define	PLL_DIV_2_3		0x014
#define	PLL_INTIN		0x02c
#define	 PLL_INTIN_INTIN	__BITS(11,0)

#define	PLL_VCO_DIV		4

/* Clock indices: <dt-bindings/clock/microchip,mpfs-clock.h> */
#define	CLK_CPU			0
#define	CLK_AXI			1
#define	CLK_AHB			2
#define	CLK_ENVM		3
#define	CLK_FIC0		27
#define	CLK_FIC3		30
#define	CLK_ATHENA		31
#define	CLK_CFM			32
#define	CLK_MSSPLL0		34
#define	CLK_MSSPLL3		37
#define	NCLKS			38

struct mpfs_clkcfg_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_sysreg;
	bus_space_handle_t	sc_pll;
	bool			sc_have_pll;
	u_int			sc_refclk;
	kmutex_t		sc_lock;

	struct clk_domain	sc_clkdom;
	struct clk		sc_clk[NCLKS];
};

static int	mpfs_clkcfg_match(device_t, cfdata_t, void *);
static void	mpfs_clkcfg_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(mpfs_clkcfg, sizeof(struct mpfs_clkcfg_softc),
    mpfs_clkcfg_match, mpfs_clkcfg_attach, NULL, NULL);

static const struct device_compatible_entry compat_data[] = {
	{ .compat = "microchip,pic64gx-clkcfg" },
	{ .compat = "microchip,mpfs-clkcfg" },
	DEVICE_COMPAT_EOL
};

static const struct device_compatible_entry sysreg_compat[] = {
	{ .compat = "microchip,pic64gx-mss-top-sysreg" },
	{ .compat = "microchip,mpfs-mss-top-sysreg" },
	DEVICE_COMPAT_EOL
};

static const char * const mpfs_clkcfg_names[NCLKS] = {
	"cpu", "axi", "ahb", "envm", "mac0", "mac1", "mmc", "timer",
	"mmuart0", "mmuart1", "mmuart2", "mmuart3", "mmuart4",
	"spi0", "spi1", "i2c0", "i2c1", "can0", "can1", "usb", "fpga",
	"rtc", "qspi", "gpio0", "gpio1", "gpio2", "ddrc",
	"fic0", "fic1", "fic2", "fic3", "athena", "cfm",
	"rtcref", "msspll0", "msspll1", "msspll2", "msspll3",
};

#define	SYSREG_RD4(sc, reg)	\
	bus_space_read_4((sc)->sc_bst, (sc)->sc_sysreg, (reg))
#define	SYSREG_WR4(sc, reg, val)	\
	bus_space_write_4((sc)->sc_bst, (sc)->sc_sysreg, (reg), (val))
#define	PLL_RD4(sc, reg)	\
	bus_space_read_4((sc)->sc_bst, (sc)->sc_pll, (reg))

static u_int
mpfs_clkcfg_index(struct mpfs_clkcfg_softc *sc, struct clk *clk)
{
	return clk - &sc->sc_clk[0];
}

static u_int
mpfs_clkcfg_pll_rate(struct mpfs_clkcfg_softc *sc, u_int out)
{
	uint32_t reffb, div;
	u_int rfdiv, intin, postdiv;

	if (!sc->sc_have_pll)
		return 0;

	reffb = PLL_RD4(sc, PLL_REF_FB);
	rfdiv = __SHIFTOUT(reffb, PLL_REF_FB_RFDIV);
	intin = __SHIFTOUT(PLL_RD4(sc, PLL_INTIN), PLL_INTIN_INTIN);
	div = PLL_RD4(sc, out < 2 ? PLL_DIV_0_1 : PLL_DIV_2_3);
	postdiv = (out & 1) ? __SHIFTOUT(div, PLL_DIV_POST1DIV) :
	    __SHIFTOUT(div, PLL_DIV_POST0DIV);
	if (rfdiv == 0 || postdiv == 0)
		return 0;

	return (uint64_t)sc->sc_refclk * intin /
	    ((uint64_t)rfdiv * PLL_VCO_DIV * postdiv);
}

static u_int
mpfs_clkcfg_get_rate(void *priv, struct clk *clk)
{
	struct mpfs_clkcfg_softc * const sc = priv;
	const u_int idx = mpfs_clkcfg_index(sc, clk);
	const uint32_t cfg = SYSREG_RD4(sc, SYSREG_CLOCK_CONFIG_CR);
	const u_int mss = mpfs_clkcfg_pll_rate(sc, 0);

	switch (idx) {
	case CLK_CPU:
		return mss >> __SHIFTOUT(cfg, CLOCK_CONFIG_CR_CPU_DIV);
	case CLK_AXI:
		return mss >> __SHIFTOUT(cfg, CLOCK_CONFIG_CR_AXI_DIV);
	case CLK_AHB:
		return mss >> __SHIFTOUT(cfg, CLOCK_CONFIG_CR_AHB_DIV);
	case CLK_FIC0 ... CLK_FIC3:
	case CLK_ATHENA:
		return mss >> __SHIFTOUT(cfg, CLOCK_CONFIG_CR_AXI_DIV);
	case CLK_MSSPLL0 ... CLK_MSSPLL3:
		return mpfs_clkcfg_pll_rate(sc, idx - CLK_MSSPLL0);
	default:
		if (idx >= CLK_ENVM && idx <= CLK_CFM)
			return mss >> __SHIFTOUT(cfg, CLOCK_CONFIG_CR_AHB_DIV);
		return 0;
	}
}

static int
mpfs_clkcfg_gate(struct mpfs_clkcfg_softc *sc, struct clk *clk, bool on)
{
	const u_int idx = mpfs_clkcfg_index(sc, clk);
	uint32_t bit, val;

	if (idx < CLK_ENVM || idx > CLK_CFM)
		return 0;
	bit = __BIT(idx - CLK_ENVM);

	mutex_enter(&sc->sc_lock);
	if (on) {
		val = SYSREG_RD4(sc, SYSREG_SUBBLK_CLOCK_CR);
		SYSREG_WR4(sc, SYSREG_SUBBLK_CLOCK_CR, val | bit);
		val = SYSREG_RD4(sc, SYSREG_SOFT_RESET_CR);
		SYSREG_WR4(sc, SYSREG_SOFT_RESET_CR, val & ~bit);
	} else {
		val = SYSREG_RD4(sc, SYSREG_SOFT_RESET_CR);
		SYSREG_WR4(sc, SYSREG_SOFT_RESET_CR, val | bit);
		val = SYSREG_RD4(sc, SYSREG_SUBBLK_CLOCK_CR);
		SYSREG_WR4(sc, SYSREG_SUBBLK_CLOCK_CR, val & ~bit);
	}
	mutex_exit(&sc->sc_lock);

	return 0;
}

static int
mpfs_clkcfg_enable(void *priv, struct clk *clk)
{
	return mpfs_clkcfg_gate(priv, clk, true);
}

static int
mpfs_clkcfg_disable(void *priv, struct clk *clk)
{
	return mpfs_clkcfg_gate(priv, clk, false);
}

static struct clk *
mpfs_clkcfg_get(void *priv, const char *name)
{
	struct mpfs_clkcfg_softc * const sc = priv;

	for (u_int i = 0; i < NCLKS; i++) {
		if (strcmp(name, sc->sc_clk[i].name) == 0)
			return &sc->sc_clk[i];
	}
	return NULL;
}

static void
mpfs_clkcfg_put(void *priv, struct clk *clk)
{
}

static const struct clk_funcs mpfs_clkcfg_funcs = {
	.get = mpfs_clkcfg_get,
	.put = mpfs_clkcfg_put,
	.get_rate = mpfs_clkcfg_get_rate,
	.enable = mpfs_clkcfg_enable,
	.disable = mpfs_clkcfg_disable,
};

static struct clk *
mpfs_clkcfg_decode(device_t dev, int cc_phandle, const void *data,
    size_t len)
{
	struct mpfs_clkcfg_softc * const sc = device_private(dev);
	u_int idx;

	if (len != 4)
		return NULL;
	idx = be32dec(data);
	if (idx >= NCLKS)
		return NULL;
	return &sc->sc_clk[idx];
}

static const struct fdtbus_clock_controller_func mpfs_clkcfg_fdt_funcs = {
	.decode = mpfs_clkcfg_decode,
};

static int
mpfs_clkcfg_map(struct mpfs_clkcfg_softc *sc, int phandle, u_int index,
    bus_space_handle_t *bshp)
{
	bus_addr_t addr;
	bus_size_t size;

	if (fdtbus_get_reg(phandle, index, &addr, &size) != 0)
		return ENXIO;
	return bus_space_map(sc->sc_bst, addr, size, 0, bshp);
}

static int
mpfs_clkcfg_match(device_t parent, cfdata_t cf, void *aux)
{
	struct fdt_attach_args * const faa = aux;

	return of_compatible_match(faa->faa_phandle, compat_data);
}

static void
mpfs_clkcfg_attach(device_t parent, device_t self, void *aux)
{
	struct mpfs_clkcfg_softc * const sc = device_private(self);
	struct fdt_attach_args * const faa = aux;
	const int phandle = faa->faa_phandle;
	struct clk *clk;
	int sysreg;

	sc->sc_dev = self;
	sc->sc_bst = faa->faa_bst;
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_HIGH);

	if (fdtbus_get_reg(phandle, 1, NULL, NULL) == 0) {
		if (mpfs_clkcfg_map(sc, phandle, 0, &sc->sc_sysreg) != 0 ||
		    mpfs_clkcfg_map(sc, phandle, 1, &sc->sc_pll) != 0) {
			aprint_error(": couldn't map registers\n");
			return;
		}
	} else {
		sysreg = of_find_bycompat(OF_finddevice("/"),
		    "microchip,mpfs-mss-top-sysreg");
		if (sysreg <= 0 ||
		    !of_compatible_match(sysreg, sysreg_compat) ||
		    mpfs_clkcfg_map(sc, sysreg, 0, &sc->sc_sysreg) != 0 ||
		    mpfs_clkcfg_map(sc, phandle, 0, &sc->sc_pll) != 0) {
			aprint_error(": couldn't map registers\n");
			return;
		}
	}
	sc->sc_have_pll = true;

	clk = fdtbus_clock_get_index(phandle, 0);
	if (clk == NULL || (sc->sc_refclk = clk_get_rate(clk)) == 0) {
		aprint_error(": couldn't get the reference clock\n");
		return;
	}

	sc->sc_clkdom.name = device_xname(self);
	sc->sc_clkdom.funcs = &mpfs_clkcfg_funcs;
	sc->sc_clkdom.priv = sc;
	for (u_int i = 0; i < NCLKS; i++) {
		sc->sc_clk[i].domain = &sc->sc_clkdom;
		sc->sc_clk[i].name = mpfs_clkcfg_names[i];
		clk_attach(&sc->sc_clk[i]);
	}

	aprint_naive("\n");
	aprint_normal(": MSS clocks (ref %u Hz, MSS PLL %u Hz)\n",
	    sc->sc_refclk, mpfs_clkcfg_pll_rate(sc, 0));
	if ((PLL_RD4(sc, PLL_FRACN) & PLL_FRACN_EN) != 0)
		aprint_normal_dev(self,
		    "MSS PLL in fractional mode; rates are approximate\n");
	aprint_verbose_dev(self, "CPU %u Hz, AXI %u Hz, AHB %u Hz\n",
	    clk_get_rate(&sc->sc_clk[CLK_CPU]),
	    clk_get_rate(&sc->sc_clk[CLK_AXI]),
	    clk_get_rate(&sc->sc_clk[CLK_AHB]));

	fdtbus_register_clock_controller(self, phandle,
	    &mpfs_clkcfg_fdt_funcs);
}
