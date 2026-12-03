#include <signal.h>
#include <sys/prctl.h>
int main(){prctl(PR_SET_DUMPABLE,0);raise(SIGSEGV);return 0;}
