// Offline-only guarded allocator diagnostic. No production dependency.
#include <sys/mman.h>
#include <unistd.h>
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <limits>
#include <errno.h>
#include <signal.h>
extern "C" void *__libc_memalign(std::size_t,std::size_t);
extern "C" void __libc_free(void*);
namespace {
constexpr std::uintptr_t magic=0x72736b5f67756172ULL;
struct Header {std::uintptr_t tag;void *mapping;std::size_t mapped,size;};
void *allocate(std::size_t n,std::size_t alignment){
 if(alignment<16)alignment=16;
 if((alignment&(alignment-1))||n>std::numeric_limits<std::size_t>::max()-alignment-8192){errno=ENOMEM;return nullptr;}
 if(n<128 || n>1048576){
  void *base=__libc_memalign(alignment,n+sizeof(Header)+alignment);if(!base)return nullptr;
  auto address=(reinterpret_cast<std::uintptr_t>(base)+sizeof(Header)+alignment-1)&~(alignment-1);
  auto *p=reinterpret_cast<void*>(address);auto *h=reinterpret_cast<Header*>(p)-1;
  h->tag=magic;h->mapping=base;h->mapped=0;h->size=n;return p;
 }
 std::size_t rounded=(n+alignment-1)&~(alignment-1);if(!rounded)rounded=alignment;
 std::size_t bytes=(rounded+sizeof(Header)+4095)&~std::size_t(4095);std::size_t total=bytes+4096+alignment;
 void *base=mmap(nullptr,total,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS,-1,0);
 if(base==MAP_FAILED){errno=ENOMEM;return nullptr;}
 auto end=(reinterpret_cast<std::uintptr_t>(base)+bytes)&~(alignment-1);
 // Ensure the protected boundary is page aligned, even for aligned allocations.
 end&=~std::uintptr_t(4095);
 auto *p=reinterpret_cast<unsigned char*>(end-rounded);auto *h=reinterpret_cast<Header*>(p)-1;
 h->tag=magic;h->mapping=base;h->mapped=total;h->size=n;
 if(mprotect(reinterpret_cast<void*>(end),4096,PROT_NONE)){munmap(base,total);errno=ENOMEM;return nullptr;}
 for(std::size_t i=n;i<rounded;++i)p[i]=0xa5;
 return p;
}
void bad(){constexpr char m[]="guard allocator padding/metadata corruption\n";auto ignored=write(2,m,sizeof(m)-1);(void)ignored;raise(SIGABRT);_exit(134);}
}
extern "C" void *malloc(std::size_t n){return allocate(n,16);}
extern "C" void free(void *p){if(!p)return;auto *h=reinterpret_cast<Header*>(p)-1;if(h->tag!=magic)bad();
 if(h->mapped==0){h->tag=0;__libc_free(h->mapping);return;}
 std::size_t rounded=(h->size+15)&~std::size_t(15);auto *b=static_cast<unsigned char*>(p);
 for(std::size_t i=h->size;i<rounded;++i)if(b[i]!=0xa5)bad();
 auto *base=h->mapping;auto size=h->mapped;h->tag=0;munmap(base,size);
}
extern "C" void *calloc(std::size_t n,std::size_t size){if(n&&size>std::numeric_limits<std::size_t>::max()/n){errno=ENOMEM;return nullptr;}void *p=malloc(n*size);if(p)std::memset(p,0,n*size);return p;}
extern "C" void *realloc(void *p,std::size_t n){if(!p)return malloc(n);if(!n){free(p);return nullptr;}
 auto *h=reinterpret_cast<Header*>(p)-1;if(h->tag!=magic)bad();void *q=malloc(n);if(!q)return nullptr;std::memcpy(q,p,n<h->size?n:h->size);free(p);return q;}
extern "C" int posix_memalign(void **p,std::size_t alignment,std::size_t size){if(alignment<sizeof(void*)||(alignment&(alignment-1)))return EINVAL;void *q=allocate(size,alignment);if(!q)return ENOMEM;*p=q;return 0;}
extern "C" void *aligned_alloc(std::size_t alignment,std::size_t size){return allocate(size,alignment);}
extern "C" void *memalign(std::size_t alignment,std::size_t size){return allocate(size,alignment);}
extern "C" std::size_t malloc_usable_size(void *p){if(!p)return 0;auto *h=reinterpret_cast<Header*>(p)-1;return h->tag==magic?h->size:0;}
