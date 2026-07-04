/*
 * GNU GENERAL PUBLIC LICENSE
 *
 * Copyright (C) 2017-2026
 * Created by Leonardo Parisi (leonardo.parisi[at]gmail.com)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef _H_MPL_CORE_PROFILE_H_
#define _H_MPL_CORE_PROFILE_H_

#include <cstdlib>
#include <cstdio>
#include <cstdint>
#include <cerrno>
#include <cstdarg> // va_list ...
#include <climits>
#include <cstring>
#include <ctime>

#include <sys/time.h>
#include <sys/resource.h>

#include <vector>
#include <chrono>

#ifdef _OPENMP
#include <omp.h>
#endif


//*****************************************************************************/
// namespace
//*****************************************************************************/
namespace mpl {

  //*****************************************************************************/
  // timer_t
  //*****************************************************************************/
  template <class DT = std::chrono::milliseconds, class ClockT = std::chrono::steady_clock>
  class timer_t {

    using timep_t = typename ClockT::time_point;

    timep_t _start = ClockT::now(), _end = { };

  public:

    // [USO] COBBS: main.cpp(9), maat.cpp
    void tick() {
      _end = timep_t{};
      _start = ClockT::now();
    }

    // [USO] COBBS: main.cpp(8), maat.cpp
    void tock() { _end = ClockT::now(); }

    template <class T = DT>
    // [USO] COBBS: main.cpp(2), maat.cpp | LIBS: circle.hpp
    auto duration() const {
      return std::chrono::duration_cast<T>(_end - _start);
    }

  };

  //*****************************************************************************/
  // profile
  //*****************************************************************************/
  class profile {
    
  private:
    
    struct data_t {
      
      timeval tv1;
      
      char str[PATH_MAX];
      
    };
    
#ifdef _OPENMP
    
    static std::vector<bool> onScreenTime;
    
    static std::vector<std::vector<data_t>> timer;
    
    static std::vector<FILE *> logTimeFile;
    static std::vector<FILE *> logMemoryFile;
    
#else
    
    static bool onScreenTime;
    
    static std::vector<data_t> timer;
    
    static FILE * logTimeFile;
    static FILE * logMemoryFile;
    
    
#endif
    
    profile() {  }
    
  public:
    
    enum { ON, OFF };
    
    //***************************************************************************************************/
    // close
    //***************************************************************************************************/
    // [USO] MPL: ssh.hpp(16), loader.hpp(3), utils.hpp(2), configure.hpp, gnuplot.hpp, +6 file | COBBS: clustering.cpp(13), main.cpp(9), cells4xLineage.cpp(8), temi.cpp(8), tofu.cpp(7), +23 file | LIBS: cells.hpp(9), points2d.hpp(8), trajectories2d.hpp(3), trajectory2d.hpp(3), trajectories3d.hpp(2), +6 file  [nome comune: possibili falsi positivi]
    static void close() {
      
#ifdef _OPENMP
      
#pragma omp critical
      {
        int thread = omp_get_thread_num();
        
        if(((int)logTimeFile.size()-1) < thread) return;
        
        if(logTimeFile[thread] != NULL){
          fflush(logTimeFile[thread]);
          fclose(logTimeFile[thread]);
        }
        
        if(logMemoryFile[thread] != NULL){
          fflush(logMemoryFile[thread]);
          fclose(logMemoryFile[thread]);
        }
      }
    }
    
#else
    
    if(logTimeFile != NULL){
      fflush(logTimeFile);
      fclose(logTimeFile);
    }
    
    if(logMemoryFile != NULL){
      fflush(logMemoryFile);
      fclose(logMemoryFile);
    }
    
  }
  
#endif
  
  //***************************************************************************************************/
  // setOutputOnScreen
  //***************************************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  static inline void setOutputOnScreen(bool mode) {
    
#ifdef _OPENMP
    
#pragma omp critical
    {
      
      int thread = omp_get_thread_num();
      
      if(((int)onScreenTime.size()-1) < thread) return;
      
      onScreenTime[thread] = mode;
      
    }
#else
    
    onScreenTime = mode;
    
#endif
    
  }

  
  //***************************************************************************************************/
  // initTime
  //***************************************************************************************************/
  // [USO] MPL: profile.hpp(2)
  static void initTime(const char * format = NULL, ...) {
    
    char str[PATH_MAX];
    
    if(format != NULL) {
      
      va_list ap;
      
      va_start(ap, format);
      
      vsnprintf(str, PATH_MAX, format, ap);
      
      va_end(ap);
      
#ifdef _OPENMP
      
#pragma omp critical
      {
        int thread = omp_get_thread_num();
        
        logTimeFile.resize(thread);
        
        logTimeFile[thread] = fopen(str, "w");
        
        if(logTimeFile[thread] == NULL) {
          fprintf(stderr, "mpl::initTime() error: cannot open '%s': %s\n", str, strerror(errno));
          abort();
        }
      }
#else
      logTimeFile = fopen(str, "w");
      
      if(logTimeFile == NULL) {
        fprintf(stderr, "mpl::initTime() error: cannot open '%s': %s\n", str, strerror(errno));
        abort();
      }
#endif
      
    }
    
    //onScreenTime = mode;
    
  }
  
  //***************************************************************************************************/
  // initMemory
  //***************************************************************************************************/
  // [USO] MPL: profile.hpp(2)
  static void initMemory(const char * format = NULL, ... ) {
    
    char str[PATH_MAX];
    
    if(format != NULL) {
      
      va_list ap;
      
      va_start(ap, format);
      
      vsnprintf(str, PATH_MAX, format, ap);
      
      va_end(ap);
      
#ifdef _OPENMP
      
#pragma omp critical
      {
        int thread = omp_get_thread_num();
        
        
        logMemoryFile.resize(thread);
        
        logMemoryFile[thread] = fopen(str, "w");
        
        if(logMemoryFile[thread] == NULL) {
          fprintf(stderr, "mpl::initMemory() error: cannot open '%s': %s\n", str, strerror(errno));
          abort();
        }
      }
#else
      logMemoryFile = fopen(str, "w");
      
      if(logMemoryFile == NULL) {
        fprintf(stderr, "mpl::initMemory() error: cannot open '%s': %s\n", str, strerror(errno));
        abort();
      }
#endif
      
    }
    
  }
  
  
  //***************************************************************************************************/
  // start
  //***************************************************************************************************/
  // [USO] MPL: configure.hpp, range.hpp | COBBS: cells4xLineage.cpp(6), cells4x.cpp(4), idra.cpp(3), main.cpp(2) | LIBS: worker.hpp
  static void start(const char * format, ... ) {
    
    data_t tmpProfileTime;
    
    va_list ap;
    
    va_start(ap, format);
    
    vsnprintf(tmpProfileTime.str, PATH_MAX, format, ap);
    
    va_end(ap);
    
    gettimeofday(&tmpProfileTime.tv1, NULL);
    
#ifdef _OPENMP
    
    
#pragma omp critical
    {
      int thread = omp_get_thread_num();
      
      timer.resize(thread);
      
      timer[thread].push_back(tmpProfileTime);
    }
#else
    
    timer.push_back(tmpProfileTime);
    
#endif
    
  }
  
  
  //***************************************************************************************************/
  // elapsed
  //***************************************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  static double elapsed() {
    
    timeval tv2;
    
    gettimeofday(&tv2, NULL);
    
#ifdef _OPENMP
    
#pragma omp critical
    {
      
      int thread = omp_get_thread_num();
      
      if(((int)timer.size()-1) < thread) return;
      
      timeval tv1 = timer[thread].back().tv1;
    }
#else
    
    timeval tv1 = timer.back().tv1;
    
#endif
    
    return (((double)(tv2.tv_usec - tv1.tv_usec) / 1000000.0L) + ((double) (tv2.tv_sec - tv1.tv_sec)));
    
  }
  
  
  //***************************************************************************************************/
  // done
  //***************************************************************************************************/
  // [USO] COBBS: idra.cpp(3)
  static double done() {
    
    timeval tv2;
    
    gettimeofday(&tv2, NULL);
    
#ifdef _OPENMP
    
#pragma omp critical
    {
      
      int thread = omp_get_thread_num();
      
      if(((int)timer.size()-1) < thread) return;
      
      timeval tv1 = timer[thread].back().tv1;
      
    }
    
#else
    
    timeval tv1 = timer.back().tv1;
    
#endif
    
    double sec = (((double)(tv2.tv_usec - tv1.tv_usec) / 1000000.0L) + ((double) (tv2.tv_sec - tv1.tv_sec)));
    
#ifdef _OPENMP
    
#pragma omp critical
    {
      
      if(((int)onScreenTime.size()-1) < thread) return;
      
      if(onScreenTime[thread] == ON) {
        fprintf(stdout, "%s done in %.03f sec\n", timer[thread].back().str, sec);
        fflush(stdout);
      }
      
      if(((int)logTimeFile.size()-1) < thread) return;
      
      if(logTimeFile[thread] != NULL) {
        fprintf(logTimeFile[thread], "%s done in %.08f sec\n", timer[thread].back().str, sec);
        fflush(logTimeFile[thread]);
      }
      
      timer[thread].pop_back();
      
    }
    
#else
    
    if(onScreenTime == ON) {
      fprintf(stdout, "%s done in %.03f sec\n", timer.back().str, sec);
      fflush(stdout);
    }
    
    if(logTimeFile != NULL) {
      fprintf(logTimeFile, "%s done in %.08f sec\n", timer.back().str, sec);
      fflush(logTimeFile);
    }
    
    timer.pop_back();
    
#endif
    
    return sec;
    
  }
  
  
  //***************************************************************************************************/
  // memoryPeakGB
  //***************************************************************************************************/
  // [USO] MPL: profile.hpp
  static double memoryPeakGB() {
    
#if defined(__APPLE__)
    
    return -1;
    
#endif
    
    FILE * file = fopen("/proc/self/status", "r");
    
    if(file == NULL) {
      fprintf(stderr, "mpl::memoryPeakGB() error: cannot open '/proc/self/status': %s\n", strerror(errno));
      abort();
    }
    
    char line[PATH_MAX];
    
    size_t memoryKB;
    
    // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp  [conteggio cumulativo degli overload]
    while(fgets(line, 128, file) != NULL){
      
      char * pch = strstr(line, "VmHWM");
      
      if(pch != NULL){
        
        char dummy1[PATH_MAX]; char dummy2[PATH_MAX];
        
        sscanf(line, "%s %zu %s", dummy1, &memoryKB, dummy2);
        
        break;
        
      }
      
    }
    
    fclose(file);
    
    return ( memoryKB / 1000.0 ) / 1000.0;
    
    /*
     struct rusage rusage;
     
     getrusage(RUSAGE_SELF, &rusage);
     
     #if defined(__APPLE__)
     (size_t)rusage.ru_maxrss;
     #else
     (size_t)(rusage.ru_maxrss * 1024L);
     #endif
     */
  }
  
  
  
  //***************************************************************************************************/
  // logMemory
  //***************************************************************************************************/
  // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
  static void logMemory(const char * format, ... ) {
    
    char str[PATH_MAX];
    
    rusage usageData;
    
    getrusage(RUSAGE_SELF, &usageData);
    
    va_list ap;
    
    va_start(ap, format);
    
    vsnprintf(str, PATH_MAX, format, ap);
    
    va_end(ap);
    
    size_t peak, current;
    
    getMemUsage(current, peak);
    
    /*
     if(onScreenMemory) {
     #ifdef __APPLE__
     fprintf(stdout, "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0)/1024.0, peak/1024.0, current/1024.0);
     #else
     fprintf(stdout, "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0), peak/1024.0, current/1024.0);
     #endif
     fflush(stdout);
     }
     */
    
#ifdef _OPENMP
    
#pragma omp critical
    {
      int thread = omp_get_thread_num();
      
      if(((int)logMemoryFile.size()-1) < thread) return;
      
      if(logMemoryFile[thread] != NULL) {
#ifdef __APPLE__
        fprintf(logMemoryFile[thread], "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0)/1024.0, peak/1024.0, current/1024.0);
#else
        fprintf(logMemoryFile[thread], "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0), peak/1024.0, current/1024.0);
#endif
        fflush(logMemoryFile[thread]);
        
      }
      
    }
    
#else
    
    if(logMemoryFile != NULL) {
#ifdef __APPLE__
      fprintf(logMemoryFile, "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0)/1024.0, peak/1024.0, current/1024.0);
#else
      fprintf(logMemoryFile, "%s %.02fMB VmHWM %.02fMB VmRSS %.02fMB\n\n", str, (usageData.ru_maxrss/1024.0), peak/1024.0, current/1024.0);
#endif
      fflush(logMemoryFile);
    }
    
#endif
    
  }
  
  
private:
  
  //***************************************************************************************************/
  // memUsage
  //***************************************************************************************************/
  // [USO] MPL: profile.hpp(2)
  static void getMemUsage(size_t & currentUsage, size_t & peakUsage) {
    
    FILE* file = fopen("/proc/self/status", "r");
    
    if(file == NULL) {
      fprintf(stderr, "mpl::getMemUsage() error: cannot open '/proc/self/status': %s\n", strerror(errno));
      abort();
    }
    
    char line[PATH_MAX];
    
    // [USO] COBBS: cells4xLineage.cpp(3), FromDynamicLinksLabelToDynamicLinksId.cpp, FromPijkLabelToPijkId.cpp, FromPijkToTrajectories.cpp, zero.cpp, +2 file | LIBS: cells.hpp(4), exparams.hpp, points2d.hpp  [conteggio cumulativo degli overload]
    while(fgets(line, 128, file) != NULL){
      
      if(strncmp(line, "VmHWM:", 7) == 0)
        peakUsage = parseLine(line);
      
      if(strncmp(line, "VmRSS:", 6) == 0)
        currentUsage = parseLine(line);
      
    }
    
    fclose(file);
    
  }
  
  
  //***************************************************************************************************/
  // parseLine
  //***************************************************************************************************/
  // [USO] MPL: configure.hpp(2), profile.hpp(2)
  static inline size_t parseLine(char* line) {
    
    size_t i = strlen(line);
    
    while (*line < '0' || *line > '9') line++;
    
    line[i-3] = '\0';
    
    i = strtoul(line, nullptr, 10);
    
    return i;
    
  }
  
};

#ifdef _OPENMP

inline std::vector<FILE *> profile::logTimeFile = std::vector<FILE *>(1, NULL);
inline std::vector<FILE *>  profile::logMemoryFile = std::vector<FILE *>(1, NULL);
inline std::vector<std::vector<profile::data_t>> profile::timer =  std::vector<std::vector<profile::data_t>>();
inline std::vector<bool> profile::onScreenTime = std::vector<bool>(1,true);
#else

inline FILE * profile::logTimeFile = NULL;
inline FILE * profile::logMemoryFile = NULL;
inline std::vector<profile::data_t> profile::timer = std::vector<profile::data_t>();
inline bool profile::onScreenTime = true;
#endif
} // namespace

#endif // _H_MPL_CORE_PROFILE_H_








/*
 #include <sys/resource.h>
 
 struct rusage usage;
 
 getrusage(RUSAGE_SELF, &usage);
 
 double ru_utime = (((double)(usage.ru_utime.tv_usec) / 1000000.0L) + ((double) (usage.ru_utime.tv_sec)));
 double ru_stime = (((double)(usage.ru_stime.tv_usec) / 1000000.0L) + ((double) (usage.ru_stime.tv_sec)));
 
 printf("ru_utime: %f\n", ru_utime);
 printf("ru_stime: %f\n", ru_stime);
 printf("tot: %f\n", ru_utime+ru_stime);
 printf("max RAM used (MB): %ld\n", usage.ru_maxrss/1024);
 */


//***************************************************************************************************/
// profile_memory_c
//***************************************************************************************************/
// process_mem_usage(double &, double &) - takes two doubles by reference,
// attempts to read the system-dependent data for a process' virtual memory
// size and resident set size, and return the results in KB.
//
// On failure, returns 0.0, 0.0
/*
 // [USO] mai chiamata (MPL, COBBS, LIBS; CVL/OGL non usano MPL)
 void process_mem_usage(double& vm_usage, double& resident_set){
 using std::ios_base;
 using std::ifstream;
 using std::string;
 
 vm_usage     = 0.0;
 resident_set = 0.0;
 
 // 'file' stat seems to give the most reliable results
 //
 std::ifstream stat_stream("/proc/self/stat",ios_base::in);
 
 // dummy vars for leading entries in stat that we don't care about
 //
 std::string pid, comm, state, ppid, pgrp, session, tty_nr;
 std::string tpgid, flags, minflt, cminflt, majflt, cmajflt;
 std::string utime, stime, cutime, cstime, priority, nice;
 std::string O, itrealvalue, starttime;
 
 // the two fields we want
 //
 unsigned long vsize;
 long rss;
 
 stat_stream >> pid >> comm >> state >> ppid >> pgrp >> session >> tty_nr
 >> tpgid >> flags >> minflt >> cminflt >> majflt >> cmajflt
 >> utime >> stime >> cutime >> cstime >> priority >> nice
 >> O >> itrealvalue >> starttime >> vsize >> rss; // don't care about the rest
 
 stat_stream.close();
 
 long page_size_kb = sysconf(_SC_PAGE_SIZE) / 1024; // in case x86-64 is configured to use 2MB pages
 vm_usage     = vsize / 1024.0;
 resident_set = rss * page_size_kb;
 }
 */
