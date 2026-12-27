# Controller

C99 decision logic. No malloc, no files, no operating system calls. The caller passes frames and time in milliseconds.

- `include/aeb.h`: interface and all limits
- `src/aeb.c`: message checks, modes, decision
- `src/diag.c`: fault memory and workshop diagnostics (UDS)

Python builds it as a library on first use (`src/brakeguard/controller.py`). On Windows it uses the compiler from the `ziglang` package. `firmware/` turns it into a program for a microcontroller, `web/` into a web page.
