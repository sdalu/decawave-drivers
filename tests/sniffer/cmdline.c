/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sniffer's command line (sniffer/app/unix/cmdline.c), the real
 * cmdline_parse() built against libpopt and the driver's
 * dw1000_validate.c, with the two eth.c functions it calls stubbed.
 * cmdline_parse() ends the process with DIE() on a refusal, so every
 * refusal is run in a child and judged by its exit status and what it
 * wrote to stderr.
 *
 * Covers:
 *  - a good line is parsed, and an option after a -w is still read;
 *  - an option popt does not know ends the run with EXIT_ERROR and names
 *    the option, rather than running with the defaults;
 *  - --raw, which is not an option, is refused and named;
 *  - a value popt cannot read ends it the same way, naming the value;
 *  - an option after a bad one is not what the run goes on with;
 *  - a negative --prototype ends the run, and 0 and 0x0800 do not;
 *  - --dissect-filter takes one non-empty name: bare, empty and given
 *    twice are each refused and named, and one name is kept.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh, which does not run this when libpopt is not
 * installed.
 */

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <unistd.h>

#include "cmdline.h"
#include "config.h"

#include "../common/check.h"


struct config config;

int
eth_validate_interface(char *name, const char **errmsg)
{
    (void)name;
    (void)errmsg;
    return 1;
}

int
eth_parse_addr(const char *text, uint8_t *addr)
{
    (void)text;
    (void)addr;
    return 0;
}

static void
defaults(void)
{
    memset(&config, 0, sizeof config);
    config.ifname_default[0] = 'e';
    config.ifname   = config.ifname_default;
    config.proto    = 9999;
    config.tx_antd  = -1;
    config.rx_antd  = -1;
    config.channel  = 5;
    config.bitrate  = 6800;
    config.prf      = 64;
    config.tx_pcode = 10;
    config.rx_pcode = 10;
    config.tx_plen  = 128;
    config.rx_pac   = 8;
}

/* Runs cmdline_parse() on argv in a child; what the child wrote to
 * stderr lands in err, and its exit status is returned (-1: a signal,
 * or a child that could not be made). A child that parses cleanly
 * exits 0. */
static int
run(const char *argv[], int argc, char *err, size_t errsz)
{
    int fd[2];

    err[0] = '\0';
    if (pipe(fd) == -1)
	return -1;

    fflush(NULL);
    pid_t pid = fork();
    if (pid == -1)
	return -1;
    if (pid == 0) {
	close(fd[0]);
	dup2(fd[1], STDERR_FILENO);
	defaults();
	int rc = cmdline_parse(&config, argc, argv);
	_exit(rc == 0 ? 0 : 100);
    }
    close(fd[1]);

    size_t used = 0;
    ssize_t n;
    while (used + 1 < errsz &&
	   (n = read(fd[0], err + used, errsz - 1 - used)) > 0)
	used += (size_t)n;
    err[used] = '\0';
    close(fd[0]);

    int st;
    if (waitpid(pid, &st, 0) == -1 || !WIFEXITED(st))
	return -1;
    return WEXITSTATUS(st);
}

#define RUN(av, st, err) run((av), (int)(sizeof(av) / sizeof((av)[0])), \
			     (err), sizeof(err))


static const char *
case_good_line(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng",
			 "--channel", "2", "-v" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != 0)
	return REASON("a good line ended with status %d: %s", st, err);

    /* The parse ran in a child; run it again here to read the result. */
    defaults();
    if (cmdline_parse(&config, 6, av) != 0)
	return REASON("a good line was refused");
    if (config.channel != 2)
	return REASON("channel is %d, want 2", config.channel);
    if (!config.verbose)
	return REASON("-v after --channel was dropped");
    return NULL;
}

static const char *
case_unknown_option(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng",
			 "--chanel", "2", "-v" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != EXIT_ERROR)
	return REASON("an unknown option ended with status %d, want %d",
		      st, EXIT_ERROR);
    if (strstr(err, "chanel") == NULL)
	return REASON("the message does not name the option: %s", err);
    return NULL;
}

static const char *
case_raw_is_unknown(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng", "--raw" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != EXIT_ERROR)
	return REASON("--raw ended with status %d, want %d", st, EXIT_ERROR);
    if (strstr(err, "raw") == NULL)
	return REASON("the message does not name --raw: %s", err);
    return NULL;
}

static const char *
case_rxauto_is_unknown(void)
{
    const char *opt[] = { "--rxauto", "--no-rxauto" };

    for (size_t i = 0; i < sizeof opt / sizeof opt[0]; i++) {
	const char *av[] = { "uwb-sniffer", "-w", "out.pcapng", opt[i] };
	char err[512];

	int st = RUN(av, st, err);
	if (st != EXIT_ERROR)
	    return REASON("%s ended with status %d, want %d",
			  opt[i], st, EXIT_ERROR);
	if (strstr(err, opt[i]) == NULL)
	    return REASON("the message does not name %s: %s", opt[i], err);
    }
    return NULL;
}

static const char *
case_bad_value(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng",
			 "--count", "many" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != EXIT_ERROR)
	return REASON("an unreadable value ended with status %d, want %d",
		      st, EXIT_ERROR);
    if (strstr(err, "many") == NULL)
	return REASON("the message does not name the value: %s", err);
    return NULL;
}

static const char *
case_missing_value(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng", "--channel" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != EXIT_ERROR)
	return REASON("an option missing its value ended with status %d, "
		      "want %d", st, EXIT_ERROR);
    if (strstr(err, "channel") == NULL)
	return REASON("the message does not name the option: %s", err);
    return NULL;
}

static const char *
case_negative_prototype(void)
{
    const char *av[] = { "uwb-sniffer", "-w", "out.pcapng", "-P", "-1" };
    char err[512];

    int st = RUN(av, st, err);
    if (st != EXIT_ERROR)
	return REASON("a negative prototype ended with status %d, want %d",
		      st, EXIT_ERROR);

    const char *ok0[] = { "uwb-sniffer", "-w", "out.pcapng", "-P", "0" };
    st = RUN(ok0, st, err);
    if (st != 0)
	return REASON("prototype 0 ended with status %d: %s", st, err);

    const char *ok1[] = { "uwb-sniffer", "-w", "out.pcapng", "-P", "2048" };
    st = RUN(ok1, st, err);
    if (st != 0)
	return REASON("prototype 0x0800 ended with status %d: %s", st, err);
    return NULL;
}

static const char *
case_dissect_filter(void)
{
    char err[512];
    int  st;

    const char *bare[] = { "uwb-sniffer", "-w", "out.pcapng",
			   "--dissect-filter" };
    st = RUN(bare, st, err);
    if (st != EXIT_ERROR)
	return REASON("a bare --dissect-filter ended with status %d, want %d",
		      st, EXIT_ERROR);
    if (strstr(err, "dissect-filter") == NULL)
	return REASON("the message does not name the option: %s", err);

    const char *empty[] = { "uwb-sniffer", "-w", "out.pcapng",
			    "--dissect-filter=" };
    st = RUN(empty, st, err);
    if (st != EXIT_ERROR)
	return REASON("an empty --dissect-filter ended with status %d, "
		      "want %d", st, EXIT_ERROR);
    if (strstr(err, "dissect-filter") == NULL)
	return REASON("the message does not name the option: %s", err);

    const char *twice[] = { "uwb-sniffer", "-w", "out.pcapng",
			    "--dissect-filter=a", "--dissect-filter=b" };
    st = RUN(twice, st, err);
    if (st != EXIT_ERROR)
	return REASON("--dissect-filter twice ended with status %d, want %d",
		      st, EXIT_ERROR);
    if (strstr(err, "twice") == NULL)
	return REASON("the message does not say twice: %s", err);

    const char *one[] = { "uwb-sniffer", "-w", "out.pcapng",
			  "--dissect-filter=ieee802154", "-v" };
    defaults();
    if (cmdline_parse(&config, 5, one) != 0)
	return "one --dissect-filter was refused";
    if ((config.dissect_filter == NULL) ||
	(strcmp(config.dissect_filter, "ieee802154") != 0))
	return "the --dissect-filter name was not kept";
    if (!config.verbose)
	return "-v after --dissect-filter was dropped";
    return NULL;
}


/* The line "uwb-sniffer" followed by the NULL-terminated arguments is
 * refused with EXIT_ERROR and a message naming @p name. */
static const char *
_refused(const char *what, const char *name, ...)
{
    const char *av[16] = { "uwb-sniffer" };
    int         argc = 1;
    char        err[512];
    va_list     ap;
    const char *a;

    va_start(ap, name);
    while ((argc < 16) && ((a = va_arg(ap, const char *)) != NULL))
	av[argc++] = a;
    va_end(ap);

    int st = run(av, argc, err, sizeof(err));

    if (st != EXIT_ERROR)
	return REASON("%s ended with status %d, want %d", what, st,
		      EXIT_ERROR);
    if (strstr(err, name) == NULL)
	return REASON("%s: the message does not name %s: %s", what, name,
		      err);
    return NULL;
}

#define REFUSED(what, name, ...) _refused((what), (name), __VA_ARGS__, NULL)

static const char *
case_value_twice(void)
{
    const char *why;
    char        err[512];
    int         st;

    if ((why = REFUSED("-w twice", "--write", "-w", "a", "-w", "b")))
	return why;
    if ((why = REFUSED("-i twice", "--interface", "-w", "a",
		       "-i", "e0", "-i", "e1")))
	return why;
    if ((why = REFUSED("--count twice", "--count", "-w", "a",
		       "--count=1", "--count=2")))
	return why;
    if ((why = REFUSED("--channel twice", "--channel", "-w", "a",
		       "--channel=2", "--channel=3")))
	return why;
    if ((why = REFUSED("--tx-code twice", "--tx-code", "-w", "a",
		       "--tx-code=9", "--tx-code=10")))
	return why;

    /* Different options that set the same fields are not a repeat. */
    const char *both[] = { "uwb-sniffer", "-w", "a", "--code", "9",
			   "--tx-code", "10" };
    st = RUN(both, st, err);
    if (st != 0)
	return REASON("--code then --tx-code ended with status %d: %s",
		      st, err);
    return NULL;
}

static const char *
case_count_limits(void)
{
    const char *why;
    char        err[512];
    int         st;

    if ((why = REFUSED("--count=0", "--count", "-w", "a", "--count=0")))
	return why;
    if ((why = REFUSED("--count=-1", "--count", "-w", "a", "--count=-1")))
	return why;

    const char *one[] = { "uwb-sniffer", "-w", "a", "--count=1" };
    st = RUN(one, st, err);
    if (st != 0)
	return REASON("--count=1 ended with status %d: %s", st, err);
    defaults();
    if ((cmdline_parse(&config, 4, one) != 0) || (config.count != 1))
	return "--count=1 was not kept";

    const char *none[] = { "uwb-sniffer", "-w", "a" };
    defaults();
    if ((cmdline_parse(&config, 3, none) != 0) || (config.count != 0))
	return "no --count did not leave no limit";
    return NULL;
}


/* popt takes the word after a string option as its value even when that
 * word is an option, so `--dissect-filter -w out` would make "-w" the
 * filter name and "out" a destination address. */
static const char *
case_option_as_value(void)
{
    const char *why;
    char        err[512];
    int         st;

    if ((why = REFUSED("--dissect-filter -w", "--dissect-filter",
		       "--dissect-filter", "-w", "out.pcapng")))
	return why;
    if ((why = REFUSED("--dissector -v", "--dissector", "-w", "a",
		       "--dissector", "-v")))
	return why;
    if ((why = REFUSED("-w --no-metadata", "--write",
		       "-w", "--no-metadata")))
	return why;
    if ((why = REFUSED("-i -w", "--interface", "-i", "-w", "a")))
	return why;
    if ((why = REFUSED("--sfd -w", "--sfd", "--sfd", "-w", "a")))
	return why;

    /* "-" alone is a value: -w - writes to stdout. */
    const char *dash[] = { "uwb-sniffer", "-w", "-" };
    st = RUN(dash, st, err);
    if (st != 0)
	return REASON("-w - ended with status %d: %s", st, err);
    return NULL;
}


int
main(void)
{
    step("a good line is parsed to its end", case_good_line());
    step("an unknown option ends the run and is named",
	 case_unknown_option());
    step("--raw is an unknown option", case_raw_is_unknown());
    step("--rxauto and --no-rxauto are unknown options",
	 case_rxauto_is_unknown());
    step("a value popt cannot read ends the run and is named",
	 case_bad_value());
    step("an option missing its value ends the run and is named",
	 case_missing_value());
    step("a negative prototype ends the run", case_negative_prototype());
    step("--dissect-filter takes one non-empty name",
	 case_dissect_filter());

    step("a value option given twice is refused and named",
	 case_value_twice());
    step("--count must be at least 1", case_count_limits());
    step("an option word is not taken as a string option's value",
	 case_option_as_value());

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
