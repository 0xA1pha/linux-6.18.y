// SPDX-License-Identifier: GPL-2.0
/*
 * Keymap for the Gehua RC6 mode 6A, 32-bit remote control.
 *
 * Derived from the factory /etc/key.xml. The factory table stores
 * full 32-bit RC6 scancodes. The 0x80 high byte is part of the
 * scancode, not a protocol prefix to strip.
 */

#include <media/rc-map.h>
#include <linux/module.h>

/* Generic RC6-6A-32 decoding retains the payload's press-toggle bit. */
#define GEHUA_KEY(scancode, keycode) \
	{ (scancode), (keycode) }, \
	{ (scancode) ^ 0x8000, (keycode) }

static struct rc_map_table gehua[] = {
	GEHUA_KEY(0x80102600, KEY_0),
	GEHUA_KEY(0x80102601, KEY_1),
	GEHUA_KEY(0x80102602, KEY_2),
	GEHUA_KEY(0x80102603, KEY_3),
	GEHUA_KEY(0x80102604, KEY_4),
	GEHUA_KEY(0x80102605, KEY_5),
	GEHUA_KEY(0x80102606, KEY_6),
	GEHUA_KEY(0x80102607, KEY_7),
	GEHUA_KEY(0x80102608, KEY_8),
	GEHUA_KEY(0x80102609, KEY_9),

	GEHUA_KEY(0x8010260a, KEY_BACK),
	GEHUA_KEY(0x80102683, KEY_BACK),
	GEHUA_KEY(0x8010260c, KEY_POWER),
	GEHUA_KEY(0x8010260d, KEY_MUTE),
	GEHUA_KEY(0x8010260f, KEY_INFO),
	GEHUA_KEY(0x80102610, KEY_VOLUMEUP),
	GEHUA_KEY(0x80102611, KEY_VOLUMEDOWN),
	GEHUA_KEY(0x80102620, KEY_CHANNELUP),
	GEHUA_KEY(0x80102621, KEY_CHANNELDOWN),
	GEHUA_KEY(0x80102631, KEY_PLAYPAUSE),
	GEHUA_KEY(0x80102654, KEY_MENU),
	GEHUA_KEY(0x80102658, KEY_UP),
	GEHUA_KEY(0x80102659, KEY_DOWN),
	GEHUA_KEY(0x8010265a, KEY_LEFT),
	GEHUA_KEY(0x8010265b, KEY_RIGHT),
	GEHUA_KEY(0x8010265c, KEY_ENTER),
	GEHUA_KEY(0x8010266d, KEY_INFO),
	GEHUA_KEY(0x8010266e, KEY_GREEN),
	GEHUA_KEY(0x8010266f, KEY_YELLOW),
	GEHUA_KEY(0x80102670, KEY_BLUE),
	GEHUA_KEY(0x80102682, KEY_HOME),
	GEHUA_KEY(0x8010269f, KEY_NUMERIC_STAR),
	GEHUA_KEY(0x801026a0, KEY_NUMERIC_POUND),
	GEHUA_KEY(0x801026ad, KEY_F9),
	GEHUA_KEY(0x801026c3, KEY_F10),
	GEHUA_KEY(0x801026cc, KEY_EPG),
	GEHUA_KEY(0x801026f5, KEY_LIST),
};

static struct rc_map_list gehua_map = {
	.map = {
		.scan		= gehua,
		.size		= ARRAY_SIZE(gehua),
		.rc_proto	= RC_PROTO_RC6_6A_32,
		.name		= RC_MAP_GEHUA,
	}
};

static int __init init_rc_map_gehua(void)
{
	return rc_map_register(&gehua_map);
}

static void __exit exit_rc_map_gehua(void)
{
	rc_map_unregister(&gehua_map);
}

module_init(init_rc_map_gehua);
module_exit(exit_rc_map_gehua);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Gehua RC6-6A-32 remote control keymap");
