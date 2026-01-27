#ifndef TIME_PROFILER_H_
#define TIME_PROFILER_H_

#include <string>
#include <vector>
#include <map>
#include <memory>
#include <algorithm>
#include <cstdio>
#include <cstdint>

namespace profiler {

class TimeProfiler {
 public:
  TimeProfiler();
  virtual ~TimeProfiler();

  // 禁止拷贝和赋值
  TimeProfiler(const TimeProfiler &) = delete;
  TimeProfiler &operator=(const TimeProfiler &) = delete;

  void reset();
  void start(const std::string &key);
  void end(const std::string &key);
  float getCostTime(const std::string &key) const;
  float getAverageTime(const std::string &key) const;
  void print(const std::string &title = "");
  void printIndex(const std::string &title, uint64_t index);
  void printRemoveWarmup(const std::string &title, uint64_t warmup_times);
  float getTotalTime(const std::string &key) const;
  int getCallTimes(const std::string &key) const;

 private:
  enum Type {
    kStart,
    kEnd,
  };
  struct Record {
    Record(const std::string &key, int64_t order, uint64_t start, int max_size)
        : key_(key),
          type_(kStart),
          order_(order),
          call_times_(1),
          cost_time_sum_(0),
          flops_(0.0f),
          start_(start) {
      cost_time_.resize(max_size);
    }
    Record(const std::string &key, int64_t order, uint64_t start, float flops,
           int max_size)
        : key_(key),
          type_(kStart),
          order_(order),
          call_times_(1),
          cost_time_sum_(0),
          flops_(flops),
          start_(start) {
      cost_time_.resize(max_size);
    }
    std::string key_;
    Type type_;
    int order_;
    int call_times_;
    std::vector<uint64_t> cost_time_;
    uint64_t cost_time_sum_;
    float flops_;
    uint64_t start_;
  };

 private:
  int64_t order_ = 0;
  std::map<std::string, std::shared_ptr<Record>> records_;
  int max_size_ = 1024;
};

// 全局函数接口
void timeProfilerReset();
void timePointStart(const std::string &key);
void timePointEnd(const std::string &key);
float timeProfilerGetCostTime(const std::string &key);
float timeProfilerGetAverageTime(const std::string &key);
float timeProfilerGetTotalTime(const std::string &key);
int timeProfilerGetCallTimes(const std::string &key);
void timeProfilerPrint(const std::string &title = "");
void timeProfilerPrintIndex(const std::string &title, uint64_t index);
void timeProfilerPrintRemoveWarmup(const std::string &title, uint64_t warmup_times);

class Timer {
 public:
  Timer();
  ~Timer();
  Timer(const Timer &) = delete;
  Timer(const Timer &&) = delete;
  Timer &operator=(const Timer &) = delete;
  Timer &operator=(const Timer &&) = delete;

  // reset timer
  void reset();
  // get duration (us) from init or latest reset.
  uint64_t durationInUs();

  // Get Current Time
  uint64_t current() const { return mLastResetTime; }

 protected:
  uint64_t mLastResetTime;
};

class AutoTime : public Timer {
 public:
  AutoTime(int line, const char *func);
  ~AutoTime();
  AutoTime(const AutoTime &) = delete;
  AutoTime(const AutoTime &&) = delete;
  AutoTime &operator=(const AutoTime &) = delete;
  AutoTime &operator=(const AutoTime &&) = delete;

 private:
  int mLine;
  char *mName;
  uint64_t mCurrentTime;
};

}  // namespace profiler

// 宏定义接口（可选，需要定义 ENABLE_TIME_PROFILER）
#ifdef ENABLE_TIME_PROFILER
#define TIME_PROFILER_RESET() profiler::timeProfilerReset()
#define TIME_POINT_START(key) profiler::timePointStart(key)
#define TIME_POINT_END(key) profiler::timePointEnd(key)
#define TIME_PROFILER_GET_COST_TIME(key) profiler::timeProfilerGetCostTime(key)
#define TIME_PROFILER_GET_AVERAGE_TIME(key) profiler::timeProfilerGetAverageTime(key)
#define TIME_PROFILER_PRINT(title) profiler::timeProfilerPrint(title)
#define TIME_PROFILER_PRINT_INDEX(title, index) profiler::timeProfilerPrintIndex(title, index)
#define TIME_PROFILER_PRINT_REMOVE_WARMUP(title, warmup_times) \
  profiler::timeProfilerPrintRemoveWarmup(title, warmup_times)
#define AUTO_TIME profiler::AutoTime ___t(__LINE__, __func__)
#else
#define TIME_PROFILER_RESET()
#define TIME_POINT_START(key)
#define TIME_POINT_END(key)
#define TIME_PROFILER_GET_COST_TIME(key) -1.0f
#define TIME_PROFILER_GET_AVERAGE_TIME(key) -1.0f
#define TIME_PROFILER_PRINT(title)
#define TIME_PROFILER_PRINT_INDEX(title, index)
#define TIME_PROFILER_PRINT_REMOVE_WARMUP(title, warmup_times)
#define AUTO_TIME
#endif

#endif  // TIME_PROFILER_H_
