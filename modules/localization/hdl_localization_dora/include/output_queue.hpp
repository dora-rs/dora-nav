#pragma once
#include <dora_nav/source_basis.hpp>
#include <deque>
#include <condition_variable>
#include <hdl_localization/localization_status.hpp>
#include <mutex>
#include <thread>
namespace hdl_execution {
// Externally synchronized single-pending-scan queue used by the real NDT loop.
template<class Work> class LatestWorkQueue {
 public:
  void push(Work value){if(value_){++dropped_;}value_=std::move(value);}
  Work& front(){if(!value_)throw std::logic_error("empty cloud queue");return *value_;}
  void pop(){value_.reset();}
  bool empty()const{return !value_;}
  uint64_t dropped()const{return dropped_;}
 private:std::optional<Work> value_;uint64_t dropped_=0;
};
struct OwnedResult {
  uint64_t generation=0;
  dora_nav::source::Json pose;
  std::string status,port,payload;
  std::optional<dora_nav::source::Basis> basis;
  double algorithm_timestamp=0;
  std::optional<hdl_localization::Frame> frame;
  std::string aligned;
};
class HdlOutputQueue {
 public:
  explicit HdlOutputQueue(size_t capacity=4):capacity_(capacity),owner_(std::this_thread::get_id()) {
    if(!capacity)throw std::invalid_argument("output capacity");
  }
  void push(OwnedResult result) {
    std::lock_guard<std::mutex> lock(mutex_);if(stopped_){++cancelled_;return;}
    if(queue_.size()>=capacity_) {
      queue_.pop_front();++dropped_;
      if(result.basis){result.basis->valid=false;result.basis->reason="output_queue_overflow";}
    }
    queue_.push_back(std::move(result));
  }
  // Worker only. No estimator, input or basis locks may be held.
  bool submit(OwnedResult result) {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock,[&]{return stopped_ || result.generation < generation_ || queue_.size() < capacity_;});
    if (stopped_ || result.generation < generation_) return false;
    queue_.push_back(std::move(result));
    return true;
  }
  size_t fence(uint64_t generation) {
    std::lock_guard<std::mutex> lock(mutex_);
    generation_ = generation;
    size_t removed = queue_.size();
    queue_.clear();
    ready_.notify_all();
    return removed;
  }
  std::vector<OwnedResult> drain() {
    if(std::this_thread::get_id()!=owner_)throw std::logic_error("Dora context is main-thread owned");
    std::lock_guard<std::mutex> lock(mutex_);std::vector<OwnedResult> out;
    while(!queue_.empty()){out.push_back(std::move(queue_.front()));queue_.pop_front();}
    ready_.notify_all();return out;
  }
  void stop(){std::lock_guard<std::mutex> lock(mutex_);stopped_=true;cancelled_+=queue_.size();queue_.clear();ready_.notify_all();}
  uint64_t cancelled() const {std::lock_guard<std::mutex> lock(mutex_);return cancelled_;}
  uint64_t dropped() const {std::lock_guard<std::mutex> lock(mutex_);return dropped_;}
 private:
  std::condition_variable ready_;
  uint64_t generation_=0, cancelled_=0;
  size_t capacity_;std::thread::id owner_;mutable std::mutex mutex_;std::deque<OwnedResult> queue_;
  bool stopped_=false;uint64_t dropped_=0;
};
}
