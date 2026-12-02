/* Minimal newlib syscalls (gaya STM32CubeIDE). printf -> __io_putchar -> ITM (lihat app.cpp) */
#include <sys/stat.h>
#include <errno.h>
#include <stdint.h>

extern int __io_putchar(int ch) __attribute__((weak));
extern int __io_getchar(void) __attribute__((weak));

char *__env[1] = { 0 };
char **environ = __env;

int _getpid(void) { return 1; }
int _kill(int pid, int sig) { (void)pid; (void)sig; errno = EINVAL; return -1; }
void _exit(int status) { (void)status; while (1) {} }

__attribute__((weak)) int _read(int file, char *ptr, int len)
{
  (void)file;
  int i;
  for (i = 0; i < len; i++) {
    if (__io_getchar) { *ptr++ = (char)__io_getchar(); } else { break; }
  }
  return i;
}

__attribute__((weak)) int _write(int file, char *ptr, int len)
{
  (void)file;
  for (int i = 0; i < len; i++) {
    if (__io_putchar) { __io_putchar(*ptr++); }
  }
  return len;
}

int _close(int file) { (void)file; return -1; }
int _fstat(int file, struct stat *st) { (void)file; st->st_mode = S_IFCHR; return 0; }
int _isatty(int file) { (void)file; return 1; }
int _lseek(int file, int ptr, int dir) { (void)file; (void)ptr; (void)dir; return 0; }
