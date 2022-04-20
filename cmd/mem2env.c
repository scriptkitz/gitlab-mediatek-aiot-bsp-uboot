// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (c) 2020 Baylibre
 * Author: Stephan Julien <jstephan@baylibre.com>
 *
 */

#include <common.h>
#include <command.h>
#include <linux/ctype.h>
#include <fs.h>

#define MAX_SIZE	512

static int do_mem2env(struct cmd_tbl *cmdtp, int flag, int argc, char * const argv[])
{
	char buf[MAX_SIZE+1] = { 0 };
	unsigned long int load_addr = 0;
	char *tmp;
	size_t size = 0;
	int i = 0;

	if (argc != 4)
		return CMD_RET_USAGE;

	load_addr = simple_strtoul(argv[1], NULL, 16);
	size = simple_strtoul(argv[2], NULL, 0);
	if (size > MAX_SIZE) {
		debug("Max size is %i, request size is %zu. Truncating %s.\n",
		      MAX_SIZE, size, argv[3]);
		size = MAX_SIZE;
	}
	tmp = buf;
	for (i = 0; i < size; i++) {
		if (isascii(((char *)load_addr)[i])){
			*tmp = ((char *)load_addr)[i];
			tmp++;
		}
	}
	env_set(argv[3], buf);
	return 0;
}

U_BOOT_CMD(
	mem2env, CONFIG_SYS_MAXARGS, 1, do_mem2env,
	"read DRAM and set env variable",
	"<addr> <count> <var_name>\n"
	"    - set var_name from count (hexadecimal value) bytes from address addr (hexadecimal value)"
);
