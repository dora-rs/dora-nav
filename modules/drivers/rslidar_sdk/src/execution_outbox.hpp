#pragma once
#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <stdexcept>
namespace rslidar_dora {
struct OwnedOutput {std::string port;std::vector<char> data;};
class ExecutionOutbox {
 public:
  explicit ExecutionOutbox(size_t capacity=4):capacity_(capacity) {if(!capacity)throw std::invalid_argument("zero outbox capacity");}
  bool push(std::string port,std::vector<char> data) {
    std::lock_guard<std::mutex> lock(mutex_);
    if(stopped_||data.size()>64*1024*1024)return false;
    if(queue_.size()==capacity_)queue_.pop_front(); // stream seq preserves evidence of loss
    queue_.push_back({std::move(port),std::move(data)});return true;
  }
  template<class Send>void flush(Send send) {
    // Called only by the context owner, including shutdown. Producers never call Send.
    std::deque<OwnedOutput> outputs;
    {std::lock_guard<std::mutex> lock(mutex_);if(stopped_)return;outputs.swap(queue_);}
    for(const auto& output:outputs)send(output);
  }
  void stop() {std::lock_guard<std::mutex> lock(mutex_);stopped_=true;queue_.clear();}
 private:
  size_t capacity_;std::mutex mutex_;std::deque<OwnedOutput> queue_;bool stopped_=false;
};
inline ExecutionOutbox& execution_outbox() {static ExecutionOutbox queue;return queue;}
}
