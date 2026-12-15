/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file    role.c
 * @brief   The canonical role names and ends, and their inverse.
 *
 * @addtogroup PROBE
 * @{
 */

#include <stddef.h>
#include <string.h>

#include <dw1000/probe/role.h>

/*===========================================================================*/
/* The table                                                                 */
/*===========================================================================*/

/* The one place the spellings are written down; dw1000_probe_role_name(),
 * dw1000_probe_role_end() and dw1000_probe_role_lookup() are all driven
 * off it, so they cannot drift apart from one another the way they could
 * if each held its own switch. `end` is NULL for a role with no end.
 */
struct role_entry {
    const char  *name;
    const char  *end;
    dw1000_probe_role_t role;
};

static const struct role_entry role_table[] = {
    { .name = "twr",         .end = "init",
      .role = DW1000_PROBE_ROLE_TWR_INIT    },
    { .name = "twr",         .end = "resp",
      .role = DW1000_PROBE_ROLE_TWR_RESP    },
    { .name = "tx",          .end = NULL,
      .role = DW1000_PROBE_ROLE_TX          },
    { .name = "rx",          .end = NULL,
      .role = DW1000_PROBE_ROLE_RX          },
    { .name = "temperature", .end = NULL,
      .role = DW1000_PROBE_ROLE_TEMPERATURE },
    { .name = "seq",         .end = "send",
      .role = DW1000_PROBE_ROLE_SEQ_SEND    },
    { .name = "seq",         .end = "receive",
      .role = DW1000_PROBE_ROLE_SEQ_RECEIVE },
    { .name = "spitime",     .end = NULL,
      .role = DW1000_PROBE_ROLE_SPITIME     },
    { .name = "check",       .end = NULL,
      .role = DW1000_PROBE_ROLE_CHECK       },
    { .name = "rxclear",     .end = NULL,
      .role = DW1000_PROBE_ROLE_RXCLEAR     },
    { .name = "dsend",       .end = NULL,
      .role = DW1000_PROBE_ROLE_DSEND       },
};

#define ROLE_TABLE_COUNT (sizeof(role_table) / sizeof(role_table[0]))

/*===========================================================================*/
/* API                                                                       */
/*===========================================================================*/

const char *
dw1000_probe_role_name(dw1000_probe_role_t role)
{
    size_t i;

    for (i = 0; i < ROLE_TABLE_COUNT; i++) {
	if (role_table[i].role == role)
	    return role_table[i].name;
    }
    return "invalid";
}

const char *
dw1000_probe_role_end(dw1000_probe_role_t role)
{
    size_t i;

    for (i = 0; i < ROLE_TABLE_COUNT; i++) {
	if (role_table[i].role == role)
	    return role_table[i].end;
    }
    return NULL;
}

bool
dw1000_probe_role_lookup(const char *name, const char *end,
			 dw1000_probe_role_t *role)
{
    size_t i;

    if (name == NULL || name[0] == '\0')
	return false;

    for (i = 0; i < ROLE_TABLE_COUNT; i++) {
	const struct role_entry *e = &role_table[i];

	if (strcmp(e->name, name) != 0)
	    continue;
	if ((e->end == NULL) != (end == NULL))
	    continue;
	if (e->end != NULL && strcmp(e->end, end) != 0)
	    continue;
	*role = e->role;
	return true;
    }
    return false;
}

/** @} */
