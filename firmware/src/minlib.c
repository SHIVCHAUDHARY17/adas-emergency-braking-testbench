#include <string.h>

void *memcpy(void *to, const void *from, size_t n)
{
    unsigned char *t = to;
    const unsigned char *f = from;
    while (n--) *t++ = *f++;
    return to;
}

void *memset(void *at, int value, size_t n)
{
    unsigned char *a = at;
    while (n--) *a++ = (unsigned char)value;
    return at;
}
