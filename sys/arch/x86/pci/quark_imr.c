// SPDX-License-Identifier: BSD-2-Clause
/*
 * Intel Quark X1000 Isolated Memory Regions (IMR).
 */

#include <sys/cdefs.h>

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>

#include <dev/pci/pcivar.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pcidevs.h>

#include <arch/x86/pci/pchbvar.h>

#define	QUARK_MCR		0xd0
#define	 QUARK_MCR_OP(op)	((uint32_t)(op) << 24)
#define	 QUARK_MCR_PORT(p)	((uint32_t)(p) << 16)
#define	 QUARK_MCR_REG(r)	(((uint32_t)(r) & 0xff) << 8)
#define	 QUARK_MCR_BE_ALL	0xf0
#define	QUARK_MDR		0xd4
#define	QUARK_MEA		0xd8

#define	QUARK_MSG_OP_READ	0x10
#define	QUARK_MSG_OP_WRITE	0x11

#define	QUARK_MSG_PORT_MM	0x05

#define	QUARK_IMR_NUM		8
#define	QUARK_IMR_LO(i)		(0x40 + (i) * 4)
#define	QUARK_IMR_HI(i)		(0x41 + (i) * 4)
#define	QUARK_IMR_RMASK(i)	(0x42 + (i) * 4)
#define	QUARK_IMR_WMASK(i)	(0x43 + (i) * 4)
#define	QUARK_IMR_LOCK		__BIT(31)
#define	QUARK_IMR_ADDR_MASK	0x00fffffc
#define	QUARK_IMR_ADDR_SHIFT	8
#define	QUARK_IMR_RMASK_ALL	0xbfffffff
#define	QUARK_IMR_WMASK_ALL	0xffffffff

static uint32_t
quark_msg_read(pci_chipset_tag_t pc, pcitag_t tag, int port, int reg)
{

	pci_conf_write(pc, tag, QUARK_MEA, (uint32_t)reg & 0xffffff00);
	pci_conf_write(pc, tag, QUARK_MCR, QUARK_MCR_OP(QUARK_MSG_OP_READ) |
	    QUARK_MCR_PORT(port) | QUARK_MCR_REG(reg) | QUARK_MCR_BE_ALL);
	return pci_conf_read(pc, tag, QUARK_MDR);
}

static void
quark_msg_write(pci_chipset_tag_t pc, pcitag_t tag, int port, int reg,
    uint32_t val)
{

	pci_conf_write(pc, tag, QUARK_MDR, val);
	pci_conf_write(pc, tag, QUARK_MEA, (uint32_t)reg & 0xffffff00);
	pci_conf_write(pc, tag, QUARK_MCR, QUARK_MCR_OP(QUARK_MSG_OP_WRITE) |
	    QUARK_MCR_PORT(port) | QUARK_MCR_REG(reg) | QUARK_MCR_BE_ALL);
}

static paddr_t
quark_imr_to_pa(uint32_t v)
{

	return (paddr_t)(v & QUARK_IMR_ADDR_MASK) << QUARK_IMR_ADDR_SHIFT;
}

void quark_imr_init(device_t, const struct pci_attach_args *);

void
quark_imr_init(device_t self, const struct pci_attach_args *pa)
{
	pci_chipset_tag_t pc = pa->pa_pc;
	pcitag_t tag = pa->pa_tag;
	uint32_t lo, hi, rmask, wmask;
	int i, active = 0, cleared = 0;

	for (i = 0; i < QUARK_IMR_NUM; i++) {
		lo = quark_msg_read(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_LO(i));
		hi = quark_msg_read(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_HI(i));
		rmask = quark_msg_read(pc, tag, QUARK_MSG_PORT_MM,
		    QUARK_IMR_RMASK(i));
		wmask = quark_msg_read(pc, tag, QUARK_MSG_PORT_MM,
		    QUARK_IMR_WMASK(i));

		if ((lo & QUARK_IMR_ADDR_MASK) == 0 &&
		    (hi & QUARK_IMR_ADDR_MASK) == 0 &&
		    rmask == QUARK_IMR_RMASK_ALL && wmask == QUARK_IMR_WMASK_ALL)
			continue;
		active++;

		aprint_normal_dev(self, "IMR%d: 0x%08" PRIxPADDR "-0x%08"
		    PRIxPADDR " rmask 0x%08x wmask 0x%08x%s\n", i,
		    quark_imr_to_pa(lo),
		    quark_imr_to_pa(hi) + (1 << (QUARK_IMR_ADDR_SHIFT + 2)) - 1,
		    rmask, wmask,
		    (lo & QUARK_IMR_LOCK) ? " (locked)" : "");
		if (lo & QUARK_IMR_LOCK)
			continue;

		quark_msg_write(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_RMASK(i),
		    QUARK_IMR_RMASK_ALL);
		quark_msg_write(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_WMASK(i),
		    QUARK_IMR_WMASK_ALL);
		quark_msg_write(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_HI(i), 0);
		quark_msg_write(pc, tag, QUARK_MSG_PORT_MM, QUARK_IMR_LO(i), 0);
		cleared++;
	}
	aprint_normal_dev(self, "%d IMR%s active, %d cleared\n", active,
	    active == 1 ? "" : "s", cleared);
}
