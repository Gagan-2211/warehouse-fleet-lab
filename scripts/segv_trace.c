/* Test aid, loaded with LD_PRELOAD: prints the call stack of the thread that crashes, then lets the process die with signal 11 as before. */
#define _GNU_SOURCE
#include <execinfo.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <sys/syscall.h>
#include <unistd.h>
static void on_segv(int s, siginfo_t *i, void *u)
{
  void *b[40]; char m[96]; int n = snprintf(m, sizeof m, "CRASH address %p thread %s\n", i->si_addr, syscall(SYS_gettid) == getpid() ? "main" : "other"); (void)!write(2, m, n);
  backtrace_symbols_fd(b, backtrace(b, 40), 2); signal(s, SIG_DFL); raise(s); (void)u;
}
__attribute__((constructor)) static void set(void) {void *b[1]; backtrace(b, 1); struct sigaction a; memset(&a, 0, sizeof a); a.sa_sigaction = on_segv; a.sa_flags = SA_SIGINFO; sigaction(SIGSEGV, &a, 0);}
