#include "diag.h"

/* These symbols are overridden by CMake via -D if a git sha is known.
 * Defaults keep the component buildable standalone. */
#ifndef SESAME_FW_VERSION
#define SESAME_FW_VERSION "0.1.0-dev"
#endif
#ifndef SESAME_BUILD_ID
#define SESAME_BUILD_ID   "unknown"
#endif

const char *diag_firmware_version(void) { return SESAME_FW_VERSION; }
const char *diag_build_id(void)         { return SESAME_BUILD_ID;   }
