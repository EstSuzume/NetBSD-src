// SPDX-License-Identifier: BSD-2-Clause
/*
 * Microchip CoreI2C ("microchip,corei2c-rtl-v7", "microchip,mpfs-i2c"):
 * the MSS I2C0/I2C1 of PolarFire SoC and PIC64GX.
 * modified from OpenBSD's sys/arch/riscv64/dev/mpfiic.c
 */
/*	$OpenBSD: mpfiic.c,v 1.1 2022/02/16 13:07:36 visa Exp $	*/
/*
 * Copyright (c) 2022 Visa Hankala
 *
 * Permission to use, copy, modify, and distribute this software for any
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

#include <sys/param.h>
#include <sys/bus.h>
#include <sys/device.h>
#include <sys/kernel.h>
#include <sys/proc.h>
#include <sys/systm.h>

#include <dev/i2c/i2cvar.h>

#include <dev/fdt/fdtvar.h>

#define	I2C_CTRL		0x00
#define	 I2C_CTRL_CR2		__BIT(7)
#define	 I2C_CTRL_ENS1		__BIT(6)
#define	 I2C_CTRL_STA		__BIT(5)
#define	 I2C_CTRL_STO		__BIT(4)
#define	 I2C_CTRL_SI		__BIT(3)
#define	 I2C_CTRL_AA		__BIT(2)
#define	 I2C_CTRL_CR1		__BIT(1)
#define	 I2C_CTRL_CR0		__BIT(0)
#define	I2C_STATUS		0x04
#define	 I2C_STATUS_START	0x08
#define	 I2C_STATUS_RESTART	0x10
#define	 I2C_STATUS_SLAW_ACK	0x18
#define	 I2C_STATUS_DATAW_ACK	0x28
#define	 I2C_STATUS_SLAR_ACK	0x40
#define	 I2C_STATUS_DATAR_ACK	0x50
#define	 I2C_STATUS_DATAR_NACK	0x58
#define	I2C_DATA		0x08
#define	I2C_SLAVE0ADR		0x0c
#define	I2C_SMBUS		0x10
#define	I2C_SLAVE1ADR		0x1c

static const struct {
	u_int		div;
	uint8_t		cr;
} mpfs_i2c_divs[] = {
	{  60, I2C_CTRL_CR2 | I2C_CTRL_CR1 },
	{ 120, I2C_CTRL_CR2 | I2C_CTRL_CR0 },
	{ 160, I2C_CTRL_CR1 | I2C_CTRL_CR0 },
	{ 192, I2C_CTRL_CR1 },
	{ 224, I2C_CTRL_CR0 },
	{ 256, 0 },
	{ 960, I2C_CTRL_CR2 },
};

#define	MPFS_I2C_SPIN_US	200
#define	MPFS_I2C_TIMEOUT_MS	100

struct mpfs_i2c_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	struct i2c_controller	sc_ic;
	u_int			sc_bus_freq;
	uint8_t			sc_ctrl;
	bool			sc_start_sent;
};

#define	RD4(sc, reg)		\
	bus_space_read_4((sc)->sc_bst, (sc)->sc_bsh, (reg))
#define	WR4(sc, reg, val)	\
	bus_space_write_4((sc)->sc_bst, (sc)->sc_bsh, (reg), (val))

static const struct device_compatible_entry compat_data[] = {
	{ .compat = "microchip,corei2c-rtl-v7" },
	{ .compat = "microchip,mpfs-i2c" },
	DEVICE_COMPAT_EOL
};

static int
mpfs_i2c_wait(struct mpfs_i2c_softc *sc, uint8_t want, int flags)
{
	const bool poll = cold || (flags & I2C_F_POLL) != 0;
	u_int us, ms;

	for (us = 0; us < MPFS_I2C_SPIN_US; us++) {
		if (RD4(sc, I2C_CTRL) & I2C_CTRL_SI)
			goto done;
		delay(1);
	}
	for (ms = 0; ms < MPFS_I2C_TIMEOUT_MS; ms++) {
		if (RD4(sc, I2C_CTRL) & I2C_CTRL_SI)
			goto done;
		if (poll)
			delay(1000);
		else
			kpause("mpfsi2c", false, MAX(1, mstohz(1)), NULL);
	}
	return ETIMEDOUT;
done:
	return (RD4(sc, I2C_STATUS) & 0xff) == want ? 0 : EIO;
}

static int
mpfs_i2c_send_start(void *cookie, int flags)
{
	struct mpfs_i2c_softc * const sc = cookie;
	int error;

	WR4(sc, I2C_CTRL, sc->sc_ctrl | I2C_CTRL_STA);
	error = mpfs_i2c_wait(sc, sc->sc_start_sent ?
	    I2C_STATUS_RESTART : I2C_STATUS_START, flags);
	if (error == 0)
		sc->sc_start_sent = true;
	return error;
}

static int
mpfs_i2c_send_stop(void *cookie, int flags)
{
	struct mpfs_i2c_softc * const sc = cookie;

	sc->sc_start_sent = false;
	WR4(sc, I2C_CTRL, sc->sc_ctrl | I2C_CTRL_STO);
	delay(howmany(4 * 1000000, sc->sc_bus_freq));
	WR4(sc, I2C_CTRL, 0);
	return 0;
}

static int
mpfs_i2c_read_byte(void *cookie, uint8_t *datap, int flags)
{
	struct mpfs_i2c_softc * const sc = cookie;
	const bool last = (flags & I2C_F_LAST) != 0;
	int error;

	WR4(sc, I2C_CTRL, sc->sc_ctrl | (last ? 0 : I2C_CTRL_AA));
	error = mpfs_i2c_wait(sc, last ?
	    I2C_STATUS_DATAR_NACK : I2C_STATUS_DATAR_ACK, flags);
	if (error != 0)
		return error;
	*datap = RD4(sc, I2C_DATA) & 0xff;

	if (flags & I2C_F_STOP)
		error = mpfs_i2c_send_stop(sc, flags);
	return error;
}

static int
mpfs_i2c_write_byte(void *cookie, uint8_t data, int flags)
{
	struct mpfs_i2c_softc * const sc = cookie;
	int error;

	WR4(sc, I2C_DATA, data);
	WR4(sc, I2C_CTRL, sc->sc_ctrl);
	error = mpfs_i2c_wait(sc, I2C_STATUS_DATAW_ACK, flags);
	if (error != 0)
		return error;

	if (flags & I2C_F_STOP)
		error = mpfs_i2c_send_stop(sc, flags);
	return error;
}

static int
mpfs_i2c_initiate_xfer(void *cookie, i2c_addr_t addr, int flags)
{
	struct mpfs_i2c_softc * const sc = cookie;
	const bool rd = (flags & I2C_F_READ) != 0;
	uint8_t dummy;
	int error;

	if (addr > 0x7f)
		return EINVAL;

	if ((error = mpfs_i2c_send_start(sc, flags)) != 0)
		return error;

	WR4(sc, I2C_DATA, (addr << 1) | (rd ? 1 : 0));
	WR4(sc, I2C_CTRL, sc->sc_ctrl);
	error = mpfs_i2c_wait(sc, rd ?
	    I2C_STATUS_SLAR_ACK : I2C_STATUS_SLAW_ACK, flags);
	if (error != 0)
		return error;

	if (flags & I2C_F_STOP) {
		if (rd)
			return mpfs_i2c_read_byte(sc, &dummy,
			    flags | I2C_F_LAST);
		return mpfs_i2c_send_stop(sc, flags);
	}
	return 0;
}

static int
mpfs_i2c_match(device_t parent, cfdata_t cf, void *aux)
{
	struct fdt_attach_args * const faa = aux;

	return of_compatible_match(faa->faa_phandle, compat_data);
}

static void
mpfs_i2c_attach(device_t parent, device_t self, void *aux)
{
	struct mpfs_i2c_softc * const sc = device_private(self);
	struct fdt_attach_args * const faa = aux;
	const int phandle = faa->faa_phandle;
	struct clk *clk, *pclk = NULL;
	bus_addr_t addr;
	bus_size_t size;
	uint32_t bus = 100000;
	u_int n, rate;

	sc->sc_dev = self;
	sc->sc_bst = faa->faa_bst;

	if (fdtbus_get_reg(phandle, 0, &addr, &size) != 0 ||
	    bus_space_map(sc->sc_bst, addr, size, 0, &sc->sc_bsh) != 0) {
		aprint_error(": couldn't map registers\n");
		return;
	}

	for (n = 0; (clk = fdtbus_clock_get_index(phandle, n)) != NULL; n++) {
		if (clk_enable(clk) != 0) {
			aprint_error(": couldn't enable clock\n");
			return;
		}
		if (pclk == NULL)
			pclk = clk;
	}
	rate = pclk != NULL ? clk_get_rate(pclk) : 0;
	if (rate == 0) {
		aprint_error(": unknown PCLK rate\n");
		return;
	}

	of_getprop_uint32(phandle, "clock-frequency", &bus);
	for (n = 0; n < __arraycount(mpfs_i2c_divs) - 1; n++)
		if (rate / mpfs_i2c_divs[n].div <= bus)
			break;
	sc->sc_bus_freq = rate / mpfs_i2c_divs[n].div;
	sc->sc_ctrl = I2C_CTRL_ENS1 | mpfs_i2c_divs[n].cr;
	if (sc->sc_bus_freq == 0) {
		aprint_error(": PCLK too slow (%u Hz)\n", rate);
		return;
	}

	aprint_naive("\n");
	aprint_normal(": I2C, %u Hz (PCLK %u Hz / %u)%s\n", sc->sc_bus_freq,
	    rate, mpfs_i2c_divs[n].div,
	    sc->sc_bus_freq > bus ? ", above clock-frequency" : "");

	WR4(sc, I2C_CTRL, sc->sc_ctrl);
	WR4(sc, I2C_CTRL, 0);
	WR4(sc, I2C_SLAVE0ADR, 0);
	WR4(sc, I2C_SLAVE1ADR, 0);
	WR4(sc, I2C_SMBUS, 0);

	iic_tag_init(&sc->sc_ic);
	sc->sc_ic.ic_cookie = sc;
	sc->sc_ic.ic_send_start = mpfs_i2c_send_start;
	sc->sc_ic.ic_send_stop = mpfs_i2c_send_stop;
	sc->sc_ic.ic_initiate_xfer = mpfs_i2c_initiate_xfer;
	sc->sc_ic.ic_read_byte = mpfs_i2c_read_byte;
	sc->sc_ic.ic_write_byte = mpfs_i2c_write_byte;

	fdtbus_register_i2c_controller(self, &sc->sc_ic);
	iicbus_attach(self, &sc->sc_ic);
}

CFATTACH_DECL_NEW(mpfs_i2c, sizeof(struct mpfs_i2c_softc),
    mpfs_i2c_match, mpfs_i2c_attach, NULL, NULL);
