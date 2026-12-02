// SPDX-License-Identifier: BSD-2-Clause
/*
 * Microchip PolarFire SoC / PIC64GX MSS GPIO
 * modified from OpenBSD's sys/arch/riscv64/dev/mpfgpio.c
 */
/*	$OpenBSD: mpfclock.c,v 1.2 2026/10/17 16:12:45 deraadt Exp $	*/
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
#include <sys/gpio.h>
#include <sys/kmem.h>
#include <sys/mutex.h>
#include <sys/systm.h>

#include <dev/gpio/gpiovar.h>

#include <dev/fdt/fdtvar.h>

#define	MPFS_GPIO_CONFIG(n)		(0x000 + (n) * 4)
#define	 MPFS_GPIO_CONFIG_TYPES_INT	__BITS(7,5)
#define	 MPFS_GPIO_CONFIG_EN_INT	__BIT(3)
#define	 MPFS_GPIO_CONFIG_EN_OE_BUF	__BIT(2)
#define	 MPFS_GPIO_CONFIG_EN_IN		__BIT(1)
#define	 MPFS_GPIO_CONFIG_EN_OUT	__BIT(0)
#define	MPFS_GPIO_INTR			0x080
#define	MPFS_GPIO_GPIN			0x084
#define	MPFS_GPIO_GPOUT			0x088
#define	MPFS_GPIO_CLEAR_BITS		0x0a0
#define	MPFS_GPIO_SET_BITS		0x0a4

#define	MPFS_GPIO_MAXPINS		32

struct mpfs_gpio_softc {
	device_t		sc_dev;
	bus_space_tag_t		sc_bst;
	bus_space_handle_t	sc_bsh;
	kmutex_t		sc_lock;
	u_int			sc_npins;

	struct gpio_chipset_tag	sc_gp;
	gpio_pin_t		sc_pins[MPFS_GPIO_MAXPINS];
	device_t		sc_gpiodev;
};

struct mpfs_gpio_pin {
	struct mpfs_gpio_softc	*pin_sc;
	u_int			pin_nr;
	int			pin_flags;
	bool			pin_actlo;
};

#define	RD4(sc, reg)		\
	bus_space_read_4((sc)->sc_bst, (sc)->sc_bsh, (reg))
#define	WR4(sc, reg, val)	\
	bus_space_write_4((sc)->sc_bst, (sc)->sc_bsh, (reg), (val))

static const struct device_compatible_entry compat_data[] = {
	{ .compat = "microchip,mpfs-gpio" },
	DEVICE_COMPAT_EOL
};

static int
mpfs_gpio_pin_read(void *priv, int pin)
{
	struct mpfs_gpio_softc * const sc = priv;
	uint32_t reg;

	if ((u_int)pin >= sc->sc_npins)
		return GPIO_PIN_LOW;

	reg = (RD4(sc, MPFS_GPIO_CONFIG(pin)) & MPFS_GPIO_CONFIG_EN_OUT) ?
	    MPFS_GPIO_GPOUT : MPFS_GPIO_GPIN;
	return (RD4(sc, reg) & __BIT(pin)) ? GPIO_PIN_HIGH : GPIO_PIN_LOW;
}

static void
mpfs_gpio_pin_write(void *priv, int pin, int val)
{
	struct mpfs_gpio_softc * const sc = priv;

	if ((u_int)pin >= sc->sc_npins)
		return;
	WR4(sc, val ? MPFS_GPIO_SET_BITS : MPFS_GPIO_CLEAR_BITS, __BIT(pin));
}

static void
mpfs_gpio_pin_ctl(void *priv, int pin, int flags)
{
	struct mpfs_gpio_softc * const sc = priv;
	uint32_t cfg;

	if ((u_int)pin >= sc->sc_npins)
		return;

	mutex_enter(&sc->sc_lock);
	cfg = RD4(sc, MPFS_GPIO_CONFIG(pin));
	cfg &= ~(MPFS_GPIO_CONFIG_EN_INT | MPFS_GPIO_CONFIG_EN_IN |
	    MPFS_GPIO_CONFIG_EN_OUT | MPFS_GPIO_CONFIG_EN_OE_BUF);
	if (flags & GPIO_PIN_INPUT)
		cfg |= MPFS_GPIO_CONFIG_EN_IN;
	if (flags & GPIO_PIN_OUTPUT)
		cfg |= MPFS_GPIO_CONFIG_EN_OUT | MPFS_GPIO_CONFIG_EN_OE_BUF;
	WR4(sc, MPFS_GPIO_CONFIG(pin), cfg);
	mutex_exit(&sc->sc_lock);
}

static void *
mpfs_gpio_acquire(device_t dev, const void *data, size_t len, int flags)
{
	struct mpfs_gpio_softc * const sc = device_private(dev);
	struct mpfs_gpio_pin *gpin;
	const u_int *gpio = data;

	if (len != 12)
		return NULL;

	const u_int pin = be32toh(gpio[1]);
	const bool actlo = be32toh(gpio[2]) & 1;

	if (pin >= sc->sc_npins)
		return NULL;

	mpfs_gpio_pin_ctl(sc, pin, flags);

	gpin = kmem_zalloc(sizeof(*gpin), KM_SLEEP);
	gpin->pin_sc = sc;
	gpin->pin_nr = pin;
	gpin->pin_flags = flags;
	gpin->pin_actlo = actlo;

	return gpin;
}

static void
mpfs_gpio_release(device_t dev, void *priv)
{
	struct mpfs_gpio_softc * const sc = device_private(dev);
	struct mpfs_gpio_pin *pin = priv;

	KASSERT(sc == pin->pin_sc);
	mpfs_gpio_pin_ctl(sc, pin->pin_nr, GPIO_PIN_INPUT);
	kmem_free(pin, sizeof(*pin));
}

static int
mpfs_gpio_read(device_t dev, void *priv, bool raw)
{
	struct mpfs_gpio_softc * const sc = device_private(dev);
	struct mpfs_gpio_pin *pin = priv;
	int val;

	KASSERT(sc == pin->pin_sc);
	val = mpfs_gpio_pin_read(sc, pin->pin_nr) == GPIO_PIN_HIGH;
	if (!raw && pin->pin_actlo)
		val = !val;
	return val;
}

static void
mpfs_gpio_write(device_t dev, void *priv, int val, bool raw)
{
	struct mpfs_gpio_softc * const sc = device_private(dev);
	struct mpfs_gpio_pin *pin = priv;

	KASSERT(sc == pin->pin_sc);
	if (!raw && pin->pin_actlo)
		val = !val;
	mpfs_gpio_pin_write(sc, pin->pin_nr, val);
}

static const struct fdtbus_gpio_controller_func mpfs_gpio_funcs = {
	.acquire = mpfs_gpio_acquire,
	.release = mpfs_gpio_release,
	.read = mpfs_gpio_read,
	.write = mpfs_gpio_write,
};

static int
mpfs_gpio_match(device_t parent, cfdata_t cf, void *aux)
{
	struct fdt_attach_args * const faa = aux;

	return of_compatible_match(faa->faa_phandle, compat_data);
}

static void
mpfs_gpio_attach(device_t parent, device_t self, void *aux)
{
	struct mpfs_gpio_softc * const sc = device_private(self);
	struct fdt_attach_args * const faa = aux;
	const int phandle = faa->faa_phandle;
	struct gpiobus_attach_args gba;
	struct clk *clk;
	bus_addr_t addr;
	bus_size_t size;
	uint32_t cfg, npins;
	u_int pin, n;

	sc->sc_dev = self;
	sc->sc_bst = faa->faa_bst;
	mutex_init(&sc->sc_lock, MUTEX_DEFAULT, IPL_VM);

	if (fdtbus_get_reg(phandle, 0, &addr, &size) != 0 ||
	    bus_space_map(sc->sc_bst, addr, size, 0, &sc->sc_bsh) != 0) {
		aprint_error(": couldn't map registers\n");
		return;
	}

	if (of_getprop_uint32(phandle, "ngpios", &npins) != 0) {
		static const u_int unit_pins[] = { 14, 24, 32, 0 };
		npins = unit_pins[(addr >> 12) & 0x3];
	}
	if (npins == 0 || npins > MPFS_GPIO_MAXPINS) {
		aprint_error(": unexpected number of pins (%u)\n", npins);
		return;
	}
	sc->sc_npins = npins;

	for (n = 0; (clk = fdtbus_clock_get_index(phandle, n)) != NULL; n++) {
		if (clk_enable(clk) != 0) {
			aprint_error(": couldn't enable clock\n");
			return;
		}
	}

	aprint_naive("\n");
	aprint_normal(": GPIO (%u pins)\n", sc->sc_npins);

	fdtbus_register_gpio_controller(self, phandle, &mpfs_gpio_funcs);

	sc->sc_gp.gp_cookie = sc;
	sc->sc_gp.gp_pin_read = mpfs_gpio_pin_read;
	sc->sc_gp.gp_pin_write = mpfs_gpio_pin_write;
	sc->sc_gp.gp_pin_ctl = mpfs_gpio_pin_ctl;

	for (pin = 0; pin < sc->sc_npins; pin++) {
		cfg = RD4(sc, MPFS_GPIO_CONFIG(pin));
		sc->sc_pins[pin].pin_num = pin;
		sc->sc_pins[pin].pin_caps = GPIO_PIN_INPUT | GPIO_PIN_OUTPUT |
		    GPIO_PIN_INOUT;
		sc->sc_pins[pin].pin_flags =
		    ((cfg & MPFS_GPIO_CONFIG_EN_OUT) ? GPIO_PIN_OUTPUT : 0) |
		    ((cfg & MPFS_GPIO_CONFIG_EN_IN) ? GPIO_PIN_INPUT : 0);
		sc->sc_pins[pin].pin_state = mpfs_gpio_pin_read(sc, pin);
	}

	/* The controller's device handle gives gpio(4) gpio-line-names. */
	memset(&gba, 0, sizeof(gba));
	gba.gba_gc = &sc->sc_gp;
	gba.gba_pins = sc->sc_pins;
	gba.gba_npins = sc->sc_npins;
	sc->sc_gpiodev = config_found(self, &gba, gpiobus_print,
	    CFARGS(.devhandle = device_handle(self)));
}

CFATTACH_DECL_NEW(mpfs_gpio, sizeof(struct mpfs_gpio_softc),
    mpfs_gpio_match, mpfs_gpio_attach, NULL, NULL);
