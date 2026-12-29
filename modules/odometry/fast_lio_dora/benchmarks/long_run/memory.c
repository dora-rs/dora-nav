#include <stdint.h>
#include <sys/resource.h>
#ifdef __APPLE__
#include <mach/mach.h>
#else
#include <stdio.h>
#include <unistd.h>
#endif
uint64_t stress_rss_bytes(void) {
#ifdef __APPLE__
 mach_task_basic_info_data_t info;
 mach_msg_type_number_t count=MACH_TASK_BASIC_INFO_COUNT;
 if(task_info(mach_task_self(),MACH_TASK_BASIC_INFO,(task_info_t)&info,&count)!=KERN_SUCCESS) return 0;
 return (uint64_t)info.resident_size;
#else
 unsigned long size=0,resident=0; FILE *f=fopen("/proc/self/statm","r");
 if(!f) return 0; int n=fscanf(f,"%lu %lu",&size,&resident); fclose(f);
 return n==2 ? (uint64_t)resident*(uint64_t)sysconf(_SC_PAGESIZE) : 0;
#endif
}
uint64_t stress_peak_rss_bytes(void) {
 struct rusage r;
 if(getrusage(RUSAGE_SELF,&r)) return 0;
#ifdef __APPLE__
 return (uint64_t)r.ru_maxrss;
#else
 return (uint64_t)r.ru_maxrss*1024;
#endif
}
