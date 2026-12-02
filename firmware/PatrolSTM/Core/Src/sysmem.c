#include <errno.h>
#include <stddef.h>

static char *__sbrk_heap_end = NULL;
extern char _end;
extern char _estack;
extern size_t _Min_Stack_Size;

void *_sbrk(ptrdiff_t incr)
{
    char *prev;
    if (__sbrk_heap_end == NULL) { __sbrk_heap_end = &_end; }
    if (__sbrk_heap_end + incr + (size_t)&_Min_Stack_Size > &_estack) {
        errno = ENOMEM;
        return (void *)-1;
    }
    prev = __sbrk_heap_end;
    __sbrk_heap_end += incr;
    return prev;
}
