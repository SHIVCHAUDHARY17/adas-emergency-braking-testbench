/* The chip has no C library. These two functions are all the controller needs. */
#ifndef STRING_H
#define STRING_H
#include <stddef.h>
void *memcpy(void *to, const void *from, size_t n);
void *memset(void *at, int value, size_t n);
#endif
