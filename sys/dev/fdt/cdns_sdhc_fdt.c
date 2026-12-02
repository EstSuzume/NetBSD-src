// SPDX-License-Identifier: BSD-2-Clause
/*
 * Cadence SD4HC SD/eMMC host controller.
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/systm.h>

#include <dev/sdmmc/sdhcreg.h>
#include <dev/sdmmc/sdhcvar.h>
#include <dev/sdmmc/sdmmcvar.h>

#include <dev/fdt/fdtvar.h>

#define	HRS06			0x018
#define	 HRS06_EMM		__BITS(2,0)
#define	 HRS06_EMM_SD		0
#define	 HRS06_EMM_MMC_SDR	2
#define	 HRS06_EMM_MMC_DDR	3
#define	 HRS06_EMM_MMC_HS200	4
#define	HRS31			0x07c
#define	 HRS31_HOSTCTRLVER	__BITS(27,16)
#define	 HRS31_HOSTFIXVER	__BITS(7,0)

#define	SRS_OFFSET		0x200
#define	SRS_SIZE		0x100

struct cdns_sdhc_softc {
	struct sdhc_softc	sc_base;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	bus_space_handle_t	sc_srs_bsh;
	struct sdhc_host	*sc_host;
	void			*sc_ih;
};

static int	cdns_sdhc_match(device_t, cfdata_t, void *);
static void	cdns_sdhc_attach(device_t, device_t, void *);

CFATTACH_DECL_NEW(cdns_sdhc_fdt, sizeof(struct cdns_sdhc_softc),
    cdns_sdhc_match, cdns_sdhc_attach, NULL, NULL);

static const struct device_compatible_entry compat_data[] = {
	{ .compat = "cdns,sd4hc" },
	DEVICE_COMPAT_EOL
};

#define	HRS_RD4(sc, reg)	\
	bus_space_read_4((sc)->sc_bst, (sc)->sc_bsh, (reg))
#define	HRS_WR4(sc, reg, val)	\
	bus_space_write_4((sc)->sc_bst, (sc)->sc_bsh, (reg), (val))

static int
cdns_sdhc_bus_clock(struct sdhc_softc *ssc, int freq)
{
	struct cdns_sdhc_softc * const sc = (struct cdns_sdhc_softc *)ssc;
	uint32_t mode, val;

	mode = HRS06_EMM_SD;

	val = HRS_RD4(sc, HRS06);
	if (__SHIFTOUT(val, HRS06_EMM) != mode) {
		val &= ~HRS06_EMM;
		val |= __SHIFTIN(mode, HRS06_EMM);
		HRS_WR4(sc, HRS06, val);
	}

	return 0;
}

static int
cdns_sdhc_match(device_t parent, cfdata_t cf, void *aux)
{
	struct fdt_attach_args * const faa = aux;

	return of_compatible_match(faa->faa_phandle, compat_data);
}

static void
cdns_sdhc_attach(device_t parent, device_t self, void *aux)
{
	struct cdns_sdhc_softc * const sc = device_private(self);
	struct fdt_attach_args * const faa = aux;
	const int phandle = faa->faa_phandle;
	char intrstr[128];
	struct clk *clk;
	bus_addr_t addr;
	bus_size_t size;
	uint32_t ver, bus_width, capmask[2];
	int error;

	if (fdtbus_get_reg(phandle, 0, &addr, &size) != 0 ||
	    size < SRS_OFFSET + SRS_SIZE) {
		aprint_error(": couldn't get registers\n");
		return;
	}
	if (!fdtbus_intr_str(phandle, 0, intrstr, sizeof(intrstr))) {
		aprint_error(": couldn't decode interrupt\n");
		return;
	}

	for (u_int i = 0; (clk = fdtbus_clock_get_index(phandle, i)) != NULL;
	     i++) {
		if (clk_enable(clk) != 0) {
			aprint_error(": couldn't enable clock #%u\n", i);
			return;
		}
	}

	sc->sc_bst = faa->faa_bst;
	if (bus_space_map(sc->sc_bst, addr, size, 0, &sc->sc_bsh) != 0 ||
	    bus_space_subregion(sc->sc_bst, sc->sc_bsh, SRS_OFFSET, SRS_SIZE,
	    &sc->sc_srs_bsh) != 0) {
		aprint_error(": couldn't map registers\n");
		return;
	}

	ver = HRS_RD4(sc, HRS31);
	aprint_naive("\n");
	aprint_normal(": Cadence SD4HC (rev 0x%x/0x%x)\n",
	    (u_int)__SHIFTOUT(ver, HRS31_HOSTCTRLVER),
	    (u_int)__SHIFTOUT(ver, HRS31_HOSTFIXVER));

	if (of_getprop_uint32(phandle, "bus-width", &bus_width) != 0)
		bus_width = 4;

	sc->sc_base.sc_dev = self;
	sc->sc_base.sc_host = &sc->sc_host;
	sc->sc_base.sc_dmat = faa->faa_dmat;
	sc->sc_base.sc_flags = SDHC_FLAG_32BIT_ACCESS | SDHC_FLAG_USE_DMA;
	if (bus_width == 8)
		sc->sc_base.sc_flags |= SDHC_FLAG_8BIT_MODE;
	sc->sc_base.sc_vendor_bus_clock = cdns_sdhc_bus_clock;

	/* Mask the UHS-I modes because the card slot is wired for 3.3V only.  */
	if (of_getprop_uint32_array(phandle, "sdhci-caps-mask", capmask,
	    2) == 0) {
		uint32_t caps, caps2;

		caps = bus_space_read_4(sc->sc_bst, sc->sc_srs_bsh,
		    SDHC_CAPABILITIES);
		caps2 = bus_space_read_4(sc->sc_bst, sc->sc_srs_bsh,
		    SDHC_CAPABILITIES2);
		sc->sc_base.sc_caps = caps & ~capmask[1];
		sc->sc_base.sc_caps2 = caps2 & ~capmask[0];
		sc->sc_base.sc_flags |= SDHC_FLAG_HOSTCAPS;
		if ((capmask[0] & (SDHC_SDR50_SUPP | SDHC_SDR104_SUPP |
		    SDHC_DDR50_SUPP)) != 0)
			sc->sc_base.sc_flags |= SDHC_FLAG_NO_1_8_V;
	}

	sc->sc_ih = fdtbus_intr_establish_xname(phandle, 0, IPL_SDMMC, 0,
	    sdhc_intr, &sc->sc_base, device_xname(self));
	if (sc->sc_ih == NULL) {
		aprint_error_dev(self, "couldn't establish interrupt on %s\n",
		    intrstr);
		return;
	}
	aprint_normal_dev(self, "interrupting on %s\n", intrstr);

	error = sdhc_host_found(&sc->sc_base, sc->sc_bst, sc->sc_srs_bsh,
	    SRS_SIZE);
	if (error != 0)
		aprint_error_dev(self, "couldn't initialize slot: %d\n",
		    error);
}
