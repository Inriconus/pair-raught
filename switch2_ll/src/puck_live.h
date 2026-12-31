/*
 * The config page's live test: the Steam Controller's input beside the report
 * a chosen type would send for it. See puck_live.c.
 */

#ifndef PUCK_LIVE_H
#define PUCK_LIVE_H

/* Answer "$live <type>", 0 Switch 1 Pro, 2 Pro Controller 2, 3 Joy-Con pair. */
void puck_live_dump(const char *type);

#endif /* PUCK_LIVE_H */
