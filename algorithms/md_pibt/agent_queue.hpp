#pragma once

#include <cstdint>
#include <vector>

namespace lamapf {
class AgentQueue {
public:
    static constexpr uint32_t NONE = static_cast<uint32_t>(-1);

    void assign(uint32_t capacity);

    [[nodiscard]] bool empty() const { return size_ == 0; }
    [[nodiscard]] uint32_t size() const { return size_; }
    [[nodiscard]] bool contains(uint32_t agent) const {
        return agent < inside_.size() && inside_[agent] != 0;
    }
    [[nodiscard]] uint32_t front() const { return head_; }

    void push_back(uint32_t agent);
    void push_front(uint32_t agent);
    void erase(uint32_t agent);
    void clear();

private:
    void link_back(uint32_t agent);
    void link_front(uint32_t agent);
    void unlink(uint32_t agent);

    std::vector<uint32_t> next_, prev_;
    std::vector<uint8_t> inside_;
    uint32_t head_ = NONE, tail_ = NONE, size_ = 0;
};
}// namespace lamapf
