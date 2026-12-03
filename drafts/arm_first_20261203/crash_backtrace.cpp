// Validation-only preload; no actuator or ROS code. Never loaded by default.
// Preload libgcc before installing the fatal handler to avoid lazy unwinder load.
#include <execinfo.h>
#include <signal.h>
#include <unistd.h>
#include <ucontext.h>
#include <cstdint>

namespace {
void hex_address(const char *label, unsigned count, std::uintptr_t value) {
  char text[2+2*sizeof(value)+1];text[0]='0';text[1]='x';
  constexpr char digits[]="0123456789abcdef";
  for(unsigned i=0;i<2*sizeof(value);++i)text[2+i]=digits[(value>>(4*(2*sizeof(value)-1-i)))&15];
  text[sizeof(text)-1]='\n';
  (void)write(STDERR_FILENO,label,count);(void)write(STDERR_FILENO,text,sizeof(text));
}
void fatal(int signal,siginfo_t *info,void *context) {
  constexpr char label[]="\n[risk_mm diagnostic fatal backtrace]\n";
  (void)write(STDERR_FILENO,label,sizeof(label)-1);
  hex_address("signal=",7,static_cast<std::uintptr_t>(signal));
  hex_address("fault_address=",14,reinterpret_cast<std::uintptr_t>(info->si_addr));
#if defined(__x86_64__)
  auto *machine=static_cast<ucontext_t*>(context);
  hex_address("fault_pc=",9,static_cast<std::uintptr_t>(machine->uc_mcontext.gregs[REG_RIP]));
#else
  (void)context;
#endif
  void *frames[64];int count=backtrace(frames,64);backtrace_symbols_fd(frames,count,STDERR_FILENO);
  // SA_RESETHAND has restored the default action. The queued signal terminates
  // after this handler returns; ROS launch then shuts down this isolated world.
  (void)raise(signal);
}
__attribute__((constructor)) void install() {
  void *frames[1];(void)backtrace(frames,1);
  struct sigaction action{};sigemptyset(&action.sa_mask);
  action.sa_sigaction=fatal;action.sa_flags=SA_SIGINFO|SA_RESETHAND;
  (void)sigaction(SIGSEGV,&action,nullptr);(void)sigaction(SIGABRT,&action,nullptr);
}
}
