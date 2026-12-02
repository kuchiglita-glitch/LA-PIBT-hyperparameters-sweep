#include <metrics/base.hpp>

#include <metrics/metrics.hpp>
#include <utils/assert.hpp>

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace lamapf {
void MetricSet::add(std::unique_ptr<Metric> metric) {
    ASSERT(metric != nullptr, "null metric");
    metrics_.push_back(std::move(metric));
}

void MetricSet::keep_applicable(TaskType task) {
    metrics_.erase(std::remove_if(metrics_.begin(), metrics_.end(),
                                  [&](const std::unique_ptr<Metric> &m) {
                                      return !m->applicable(task);
                                  }),
                   metrics_.end());
}

void MetricSet::on_run_start(const Instance &instance, const World &world) {
    for (auto &m: metrics_) {
        m->on_run_start(instance, world);
    }
}

void MetricSet::on_step(const StepRecord &step) {
    for (auto &m: metrics_) {
        m->on_step(step);
    }
}

void MetricSet::on_run_end(const World &world) {
    for (auto &m: metrics_) {
        m->on_run_end(world);
    }
}

std::vector<std::pair<std::string, double>> MetricSet::values() const {
    std::vector<std::pair<std::string, double>> out;
    for (const auto &m: metrics_) {
        for (auto &kv: m->values()) {
            out.push_back(std::move(kv));
        }
    }
    return out;
}

std::string MetricSet::to_string() const {
    std::ostringstream out;
    out << std::fixed << std::setprecision(3);
    bool first = true;
    for (const auto &[key, value]: values()) {
        if (!first) out << ' ';
        first = false;
        out << key << '=' << value;
    }
    return out.str();
}

MetricSet make_default_metrics(uint32_t window) {
    MetricSet set;
    set.add(std::make_unique<SumOfCostsMetric>());
    set.add(std::make_unique<MakespanMetric>());
    set.add(std::make_unique<ThroughputMetric>(window));
    set.add(std::make_unique<RuntimeMetric>());
    set.add(std::make_unique<SuboptimalityMetric>());
    set.add(std::make_unique<CongestionMetric>());
    return set;
}

void add_extra_metrics(MetricSet &set) {
    set.add(std::make_unique<ClassMetric>());
    set.add(std::make_unique<TickTimeMetric>());
}
}// namespace lamapf
