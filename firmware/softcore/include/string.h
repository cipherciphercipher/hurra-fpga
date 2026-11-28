/* The four libc routines the portable controller sources use, for a build
 * with no C library. Definitions are in src/libc.c. */
#ifndef HURRA_SOFTCORE_STRING_H
#define HURRA_SOFTCORE_STRING_H

#include <stddef.h>

void *memcpy(void *destination, const void *source, size_t count);
void *memmove(void *destination, const void *source, size_t count);
void *memset(void *destination, int value, size_t count);
int memcmp(const void *left, const void *right, size_t count);

#endif /* HURRA_SOFTCORE_STRING_H */
