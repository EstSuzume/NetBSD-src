// SPDX-License-Identifier: BSD-2-Clause
/*
 * PCI attachment of the Synopsys DesignWare GMAC (dwc_gmac, "awge") for
 * the Intel Quark X1000 10/100 Ethernet MAC.
 *
 * The Quark has two MACs, PCI 00:14.6 and 00:14.7.
 * On the Intel Galileo Gen 1 (and Gen 2 ?) only the first one is wired.
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/cprng.h>
#include <sys/device.h>
#include <sys/rndsource.h>

#include <net/if.h>
#include <net/if_ether.h>
#include <net/if_media.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/pci/pcidevs.h>

#include <dev/mii/miivar.h>
#include <dev/ic/dwc_gmac_reg.h>
#include <dev/ic/dwc_gmac_var.h>

#define	DWC_GMAC_PCI_QUARK_FUNCTION	6
#define	DWC_GMAC_PCI_QUARK_PHY		1
#define	DWC_GMAC_PCI_QUARK_PBL		16

struct dwc_gmac_pci_softc {
	struct dwc_gmac_softc	sc_core;
	pci_chipset_tag_t	sc_pc;
	pcitag_t		sc_tag;
	pci_intr_handle_t	*sc_intrs;
	void			*sc_ih;
};

static int	dwc_gmac_pci_match(device_t, cfdata_t, void *);
static void	dwc_gmac_pci_attach(device_t, device_t, void *);
static int	dwc_gmac_pci_intr(void *);

CFATTACH_DECL_NEW(dwc_gmac_pci, sizeof(struct dwc_gmac_pci_softc),
    dwc_gmac_pci_match, dwc_gmac_pci_attach, NULL, NULL);

static int
dwc_gmac_pci_match(device_t parent, cfdata_t cf, void *aux)
{
	const struct pci_attach_args * const pa = aux;

	if (PCI_VENDOR(pa->pa_id) != PCI_VENDOR_INTEL ||
	    PCI_PRODUCT(pa->pa_id) != PCI_PRODUCT_INTEL_X1000_MAC)
		return 0;
	if (pa->pa_function != DWC_GMAC_PCI_QUARK_FUNCTION)
		return 0;
	return 1;
}

static void
dwc_gmac_pci_attach(device_t parent, device_t self, void *aux)
{
	struct dwc_gmac_pci_softc * const psc = device_private(self);
	struct dwc_gmac_softc * const sc = &psc->sc_core;
	struct pci_attach_args * const pa = aux;
	const pci_chipset_tag_t pc = pa->pa_pc;
	const pcitag_t tag = pa->pa_tag;
	int counts[PCI_INTR_TYPE_SIZE];
	char intrbuf[PCI_INTRSTR_LEN];
	const char *intrstr;
	pcireg_t csr, memtype;
	uint32_t maclo, machi;
	uint8_t enaddr[ETHER_ADDR_LEN];

	psc->sc_pc = pc;
	psc->sc_tag = tag;
	sc->sc_dev = self;

	pci_aprint_devinfo(pa, NULL);

	csr = pci_conf_read(pc, tag, PCI_COMMAND_STATUS_REG);
	pci_conf_write(pc, tag, PCI_COMMAND_STATUS_REG,
	    csr | PCI_COMMAND_MEM_ENABLE | PCI_COMMAND_MASTER_ENABLE);

	memtype = pci_mapreg_type(pc, tag, PCI_BAR0);
	if (pci_mapreg_map(pa, PCI_BAR0, memtype, 0, &sc->sc_bst, &sc->sc_bsh,
	    NULL, NULL) != 0) {
		aprint_error_dev(self, "couldn't map registers\n");
		return;
	}
	sc->sc_dmat = pa->pa_dmat;

	/* MAC address */
	maclo = bus_space_read_4(sc->sc_bst, sc->sc_bsh, AWIN_GMAC_MAC_ADDR0LO);
	machi = bus_space_read_4(sc->sc_bst, sc->sc_bsh, AWIN_GMAC_MAC_ADDR0HI);
	enaddr[0] = maclo & 0xff;
	enaddr[1] = (maclo >> 8) & 0xff;
	enaddr[2] = (maclo >> 16) & 0xff;
	enaddr[3] = (maclo >> 24) & 0xff;
	enaddr[4] = machi & 0xff;
	enaddr[5] = (machi >> 8) & 0xff;
	if ((maclo == 0 && (machi & 0xffff) == 0) || ETHER_IS_MULTICAST(enaddr)) {
		cprng_fast(enaddr, sizeof(enaddr));
		enaddr[0] = (enaddr[0] & ~0x01) | 0x02;
		aprint_normal_dev(self,
		    "no MAC address from the firmware, using a random one\n");
	}
	prop_dictionary_set_data(device_properties(self), "mac-address",
	    enaddr, sizeof(enaddr));

	sc->sc_flags = DWC_GMAC_FIXED_BURST;
	sc->sc_txpbl = sc->sc_rxpbl = DWC_GMAC_PCI_QUARK_PBL;
	sc->sc_set_speed = NULL;

	if (dwc_gmac_attach(sc, DWC_GMAC_PCI_QUARK_PHY,
	    GMAC_MII_CLK_25_35M_DIV16) != 0)
		return;

	counts[PCI_INTR_TYPE_MSI] = 1;
	counts[PCI_INTR_TYPE_INTX] = 1;
	if (pci_intr_alloc(pa, &psc->sc_intrs, counts, PCI_INTR_TYPE_MSI)
	    != 0) {
		aprint_error_dev(self, "couldn't allocate interrupt\n");
		return;
	}
	intrstr = pci_intr_string(pc, psc->sc_intrs[0], intrbuf,
	    sizeof(intrbuf));
	pci_intr_setattr(pc, &psc->sc_intrs[0], PCI_INTR_MPSAFE, true);
	psc->sc_ih = pci_intr_establish_xname(pc, psc->sc_intrs[0], IPL_NET,
	    dwc_gmac_pci_intr, sc, device_xname(self));
	if (psc->sc_ih == NULL) {
		aprint_error_dev(self, "couldn't establish interrupt%s%s\n",
		    intrstr ? " at " : "", intrstr ? intrstr : "");
		return;
	}
	aprint_normal_dev(self, "interrupting at %s\n", intrstr);

	if (pmf_device_register(self, NULL, NULL))
		pmf_class_network_register(self, &sc->sc_ec.ec_if);
	else
		aprint_error_dev(self, "couldn't establish power handler\n");
}

static int
dwc_gmac_pci_intr(void *arg)
{

	return dwc_gmac_intr(arg);
}
