// what hal.cpp asks of Linux and WASI does not have: several runs in one process, the watchdog timer
#pragma once
#include <sys/types.h>
#include <sys/time.h>
#include <signal.h>
#include <time.h>
#ifdef __cplusplus
#define SA_RESTART 0
#define SIGKILL 9
#define SIG_BLOCK 0
#define SIG_SETMASK 2
#define ITIMER_PROF 2
#define WASI_COMPAT 1
struct sigaction { int sa_flags; void (*sa_handler)(int); };
inline int sigaction(int, struct sigaction*, void*) { return 0; }
struct itimerval { timeval a, b; };
inline int setitimer(int, const itimerval*, void*) { return 0; }
typedef unsigned long sigset_t_;
inline int sigemptyset(void*) { return 0; }
inline int sigaddset(void*, int) { return 0; }
inline int sigprocmask(int, const void*, void*) { return 0; }
inline pid_t fork() { return -1; }
inline int kill(pid_t, int) { return 0; }
inline pid_t waitpid(pid_t, int*, int) { return -1; }
#endif
