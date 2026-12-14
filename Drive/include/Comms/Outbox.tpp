#pragma once

#include "Outbox.hpp"

#include <cstring>

namespace drive::comms {

template <CommsMessage... Ms>
template <CommsMessage M>
    requires kContains<M, Ms...>
bool Outbox<Ms...>::post(NodeId dst, const M& m) {
    RawMessage r;
    r.dst = dst;
    r.type = M::kType;
    r.len = sizeof(M);
    std::memcpy(r.data.data(), &m, sizeof(M));

    std::lock_guard lk(mtx_);
    if constexpr (M::kPrio == Prio::Critical) {
        if (critCount_ == kCritDepth) { ++counters_.critDropped; return false; }
        crit_[(critHead_ + critCount_) % kCritDepth] = r;
        ++critCount_;
    } else {
        auto& s = slots_[detail::indexOf<M, Ms...>()];
        if (s.full) ++counters_.overwritten;
        s.raw = r;
        s.full = true;
    }
    return true;
}

template <CommsMessage... Ms>
bool Outbox<Ms...>::pop(RawMessage& out) {
    std::lock_guard lk(mtx_);
    if (critCount_ > 0) {
        out = crit_[critHead_];
        critHead_ = (critHead_ + 1) % kCritDepth;
        --critCount_;
        return true;
    }
    for (const Prio p : {Prio::Normal, Prio::BestEffort}) {
        for (std::size_t n = 0; n < kCount; ++n) {
            const std::size_t i = (cursor_ + n) % kCount;
            if (slots_[i].full && kPrio[i] == p) {
                out = slots_[i].raw;
                slots_[i].full = false;
                cursor_ = (i + 1) % kCount;
                return true;
            }
        }
    }
    return false;
}

template <CommsMessage... Ms>
typename Outbox<Ms...>::Counters Outbox<Ms...>::counters() const {
    std::lock_guard lk(mtx_);
    return counters_;
}

}  // namespace drive::comms
