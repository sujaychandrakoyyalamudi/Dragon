/*
 * The text commands of the USB console that show the state and change settings.
 * Changes go through dl_link_config_write(), so the console obeys the same rules
 * as the app, for example "nothing while the motors are armed".
 */
#ifndef DL_CLI_H
#define DL_CLI_H

#include <stdint.h>
#include <stdio.h>

#include "dl_link.h"

typedef struct dl_cli_command {
    const char *name;
    const char *help; /* one line per variant */
} dl_cli_command_t;

/* All commands, the last one has name NULL. */
extern const dl_cli_command_t dl_cli_commands[];

typedef enum dl_cli_result {
    DL_CLI_OK,      /* done */
    DL_CLI_REFUSED, /* understood but not done, the reason was printed */
    DL_CLI_USAGE,   /* not understood, the help text was printed */
    DL_CLI_UNKNOWN  /* no such command */
} dl_cli_result_t;

/* argv[0] is the command's name. */
dl_cli_result_t dl_cli_run(dl_link_t *l, int argc, char *const argv[], uint32_t now_ms, FILE *out);

#endif /* DL_CLI_H */
