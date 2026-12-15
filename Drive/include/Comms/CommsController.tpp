#pragma once

#include <cstring>
#include "CommsController.hpp"

#include "Packet.hpp"
#include "CommsTypes.hpp"
#include "Concepts.hpp"


namespace drive::comms {

template <CommsTransport T, class Handler, CommsMessage... Ms>
CommsController<T, Handler, MessageSet<Ms...>>::CommsController(T& transport, Handler& handler,
                                                                ControllerConfig cfg)
    : transport_(transport), handler_(handler), cfg_(cfg) {}

template <CommsTransport T, class Handler, CommsMessage... Ms>
void CommsController<T, Handler, MessageSet<Ms...>>::poll() {
    std::array<std::byte, kMaxPacket> buf;
    for (std::size_t i = 0; i < cfg_.maxRxPerPoll; ++i) {
        const std::size_t n = transport_.receive(buf);
        if (n == 0) break;
        handlePacket({buf.data(), n});
    }
    flushTx();
    checkLinkTimeout();
}

template <CommsTransport T, class Handler, CommsMessage... Ms>
void CommsController<T, Handler, MessageSet<Ms...>>::handlePacket(std::span<const std::byte> pkt) {
    Header hdr;
    std::span<const std::byte> payload;
    switch (decodePacket(pkt, hdr, payload)) {
        case PacketStatus::Ok: break;
        case PacketStatus::BadCrc: ++stats_.rxCrcErr; return;
        default: ++stats_.rxBad; return;
    }
    if (hdr.dst != cfg_.self && hdr.dst != kBroadcast) { ++stats_.rxWrongNode; return; }

    ++stats_.rxOk;
    lastRx_ = Clock::now();
    seenRx_ = true;
    if (!linkUp_.exchange(true)) {
        if constexpr (HandlesLinkRestored<Handler>) handler_.onLinkRestored();
    }

    switch (MessageSet<Ms...>::dispatch(handler_, hdr, payload)) {
        case DispatchResult::Handled: break;
        case DispatchResult::Unknown: ++stats_.rxUnknown; break;
        case DispatchResult::BadSize: ++stats_.rxBad; break;
    }
}

template <CommsTransport T, class Handler, CommsMessage... Ms>
void CommsController<T, Handler, MessageSet<Ms...>>::flushTx() {
    RawMessage r;
    std::array<std::byte, kMaxPacket> pkt;
    for (std::size_t i = 0; i < cfg_.maxTxPerPoll && outbox_.pop(r); ++i) {
        const Header hdr{r.dst, cfg_.self, r.type, seq_++, r.len};
        const std::size_t n = encodePacket(hdr, {r.data.data(), r.len}, pkt);
        if (n != 0 && transport_.send({pkt.data(), n})) ++stats_.txOk;
        else ++stats_.txFail;
    }
}

template <CommsTransport T, class Handler, CommsMessage... Ms>
void CommsController<T, Handler, MessageSet<Ms...>>::checkLinkTimeout() {
    // Only armed after the first valid packet, so boot order of the two MCUs doesn't matter.
    if (seenRx_ && linkUp_.load() && Clock::now() - lastRx_ > cfg_.linkTimeout) {
        linkUp_.store(false);
        if constexpr (HandlesLinkLost<Handler>) handler_.onLinkLost();
    }
}

template <CommsTransport T, class Handler, CommsMessage... Ms>
Stats CommsController<T, Handler, MessageSet<Ms...>>::stats() const {
    Stats s = stats_;
    const auto c = outbox_.counters();
    s.txOverwritten = c.overwritten;
    s.critDropped = c.critDropped;
    return s;
}

}  // namespace drive::comms
