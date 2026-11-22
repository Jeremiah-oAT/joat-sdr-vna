/* Minimal C library for the NanoVNA-H (Cortex-M0) build: only what the firmware links against. */
#include <stddef.h>
#include <stdint.h>
void *memcpy(void *d, const void *s, size_t n){ uint8_t *a=d; const uint8_t *b=s;
  if(!(((uintptr_t)a|(uintptr_t)b)&3)){ while(n>=4){ *(uint32_t*)a=*(const uint32_t*)b; a+=4; b+=4; n-=4; } }
  while(n--) *a++=*b++; return d; }
void *memmove(void *d, const void *s, size_t n){ uint8_t *a=d; const uint8_t *b=s;
  if(a<b||a>=b+n) return memcpy(d,s,n); a+=n; b+=n; while(n--) *--a=*--b; return d; }
void *memset(void *d, int c, size_t n){ uint8_t *a=d; uint32_t w=(uint8_t)c; w|=w<<8; w|=w<<16;
  while(n&&((uintptr_t)a&3)){ *a++=(uint8_t)c; n--; } while(n>=4){ *(uint32_t*)a=w; a+=4; n-=4; } while(n--) *a++=(uint8_t)c; return d; }
int memcmp(const void *x, const void *y, size_t n){ const uint8_t *a=x,*b=y; for(;n;n--,a++,b++) if(*a!=*b) return *a-*b; return 0; }
size_t strlen(const char *s){ const char *p=s; while(*p) p++; return (size_t)(p-s); }
char *strchr(const char *s, int c){ for(;;s++){ if(*s==(char)c) return (char*)s; if(!*s) return 0; } }
float fabsf(float x){ union{float f; uint32_t u;} v={x}; v.u&=0x7FFFFFFFu; return v.f; }
float logf(float x){                               /* natural log, about 1 ulp over the normal range */
  union{float f; uint32_t u;} v={x};
  if(!(x>0.f)) return x==0.f?-__builtin_inff():__builtin_nanf("");
  if(v.u>=0x7F800000u) return x;
  int e=(int)(v.u>>23)-127; if(e==-127){ v.f=x*8388608.f; e=(int)(v.u>>23)-127-23; }
  v.u=(v.u&0x007FFFFFu)|0x3F800000u; float m=v.f;     /* 1 <= m < 2 */
  if(m>1.41421356f){ m*=0.5f; e++; }
  float s=(m-1.f)/(m+1.f), z=s*s;                     /* log(m) = 2 atanh(s) */
  float p=z*(0.33333334f+z*(0.2f+z*(0.14285715f+z*(0.11111111f+z*0.09090909f))));
  return 2.f*s+2.f*s*p+(float)e*0.6931471806f; }
void __aeabi_idiv0(void){ }
void __aeabi_ldiv0(void){ }
