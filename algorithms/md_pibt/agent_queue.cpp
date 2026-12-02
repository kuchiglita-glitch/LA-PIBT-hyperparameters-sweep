#include <algorithms/md_pibt/agent_queue.hpp>

namespace lamapf {
void AgentQueue::assign(uint32_t capacity) {
    next_.assign(capacity, NONE);
    prev_.assign(capacity, NONE);
    inside_.assign(capacity, 0);
    head_ = tail_ = NONE;
    size_ = 0;
}

void AgentQueue::link_back(uint32_t agent) {
    prev_[agent] = tail_;
    next_[agent] = NONE;
    if (tail_ != NONE) {
        next_[tail_] = agent;
    } else {
        head_ = agent;
    }
    tail_ = agent;
    inside_[agent] = 1;
    size_++;
}

void AgentQueue::link_front(uint32_t agent) {
    next_[agent] = head_;
    prev_[agent] = NONE;
    if (head_ != NONE) {
        prev_[head_] = agent;
    } else {
        tail_ = agent;
    }
    head_ = agent;
    inside_[agent] = 1;
    size_++;
}

void AgentQueue::unlink(uint32_t agent) {
    uint32_t p = prev_[agent];
    uint32_t n = next_[agent];
    if (p != NONE) {
        next_[p] = n;
    } else {
        head_ = n;
    }
    if (n != NONE) {
        prev_[n] = p;
    } else {
        tail_ = p;
    }
    prev_[agent] = NONE;
    next_[agent] = NONE;
    inside_[agent] = 0;
    size_--;
}

void AgentQueue::push_back(uint32_t agent) {
    if (contains(agent)) return;
    link_back(agent);
}

void AgentQueue::push_front(uint32_t agent) {
    if (contains(agent)) {
        if (head_ == agent) return;
        unlink(agent);
    }
    link_front(agent);
}

void AgentQueue::erase(uint32_t agent) {
    if (!contains(agent)) return;
    unlink(agent);
}

void AgentQueue::clear() {
    uint32_t node = head_;
    while (node != NONE) {
        uint32_t next = next_[node];
        inside_[node] = 0;
        next_[node] = NONE;
        prev_[node] = NONE;
        node = next;
    }
    head_ = tail_ = NONE;
    size_ = 0;
}
}// namespace lamapf
