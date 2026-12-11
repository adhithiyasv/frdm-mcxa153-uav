#ifndef SELF_TEST_H
#define SELF_TEST_H

#include <stdbool.h>

bool SELF_TEST_Run(void);
const char *SELF_TEST_GetFailureReason(void);

#endif
